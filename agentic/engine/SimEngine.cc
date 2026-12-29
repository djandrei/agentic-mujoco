// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/SimEngine.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/ModelInfo.h"
#include "agentic/protocol/CallContext.h"
#include "agentic/tools/ToolArgs.h"

namespace mcp::engine {

namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}

std::vector<Push> parsePushes(const mjModel* m, const json& pushes) {
  std::vector<Push> list;
  for (const auto& p : pushes) {
    Push push;
    push.body = findId(m, mjOBJ_BODY, p["body"].get<std::string>());
    if (push.body == 0) throw ToolError("The world cannot be pushed");
    if (!p.contains("forceN") && !p.contains("torqueNm")) {
      throw ToolError("A push needs forceN or torqueNm");
    }
    for (int k = 0; k < 3; ++k) {
      if (p.contains("forceN")) push.force[k] = p["forceN"][k].get<double>();
      if (p.contains("torqueNm")) push.torque[k] = p["torqueNm"][k].get<double>();
    }
    push.at = p.value("atS", 0.0);
    push.duration = p["durationS"].get<double>();
    push.frequency = p.value("frequencyHz", 0.0);
    list.push_back(push);
  }
  return list;
}

void applyPushes(const std::vector<Push>& pushes, const mjModel* m, mjData* d) {
  if (pushes.empty()) return;
  mju_zero(d->xfrc_applied, 6 * m->nbody);
  for (const Push& push : pushes) {
    const double t = d->time - push.at;
    if (t < 0 || t >= push.duration) continue;
    const double scale = push.frequency > 0 ? std::sin(2 * mjPI * push.frequency * t) : 1;
    for (int k = 0; k < 3; ++k) {
      d->xfrc_applied[6 * push.body + k] += scale * push.force[k];
      d->xfrc_applied[6 * push.body + 3 + k] += scale * push.torque[k];
    }
  }
}

// What happened over a whole run, taken at every step rather than every sample.
class Peaks {
 public:
  Peaks(const mjModel* m, const mjData* d)
      : m_(m),
        low_(m->njnt),
        high_(m->njnt),
        speed_(m->njnt, 0),
        atLimit_(m->njnt, 0),
        force_(m->nout, 0),
        squared_(m->nout, 0),
        saturated_(m->nactuator, 0) {
    for (int i = 0; i < m->njnt; ++i) low_[i] = high_[i] = d->qpos[m->jnt_qposadr[i]];
  }

  void add(const mjData* d) {
    ++steps_;
    for (int i = 0; i < m_->njnt; ++i) {
      const double q = d->qpos[m_->jnt_qposadr[i]];
      low_[i] = std::min(low_[i], q);
      high_[i] = std::max(high_[i], q);
      speed_[i] = std::max(speed_[i], std::abs(static_cast<double>(d->qvel[m_->jnt_dofadr[i]])));
      if (m_->jnt_limited[i] && (q <= m_->jnt_range[2 * i] || q >= m_->jnt_range[2 * i + 1])) {
        ++atLimit_[i];
      }
    }
    for (int i = 0; i < m_->nout; ++i) {
      const double f = std::abs(static_cast<double>(d->actuator_force[i]));
      force_[i] = std::max(force_[i], f);
      squared_[i] += f * f;
    }
    for (int i = 0; i < m_->nactuator; ++i) {
      const int c = controlOf(m_, i);
      const double f = d->actuator_force[outputOf(m_, i)];
      const mjtNum* control = m_->actuator_ctrlrange + 2 * c;
      const mjtNum* force = m_->actuator_forcerange + 2 * i;
      if ((m_->actuator_ctrllimited[c] && (d->ctrl[c] < control[0] || d->ctrl[c] > control[1])) ||
          (m_->actuator_forcelimited[i] && (f <= force[0] || f >= force[1]))) {
        ++saturated_[i];
      }
    }
    contacts_ = std::max(contacts_, static_cast<int>(d->ncon));
    for (int i = 0; i < d->ncon; ++i) {
      deepest_ = std::max(deepest_, -static_cast<double>(d->contact[i].dist));
      mjtNum f[6];
      mj_contactForce(m_, d, i, f);
      if (f[0] > contactForce_) {
        contactForce_ = f[0];
        contactTime_ = d->time;
      }
    }
  }

  json joints(int limit) const {
    json j = json::object();
    for (int i = 0; i < m_->njnt && static_cast<int>(j.size()) < limit; ++i) {
      if (m_->jnt_type[i] != mjJNT_HINGE && m_->jnt_type[i] != mjJNT_SLIDE) continue;
      const bool hinge = m_->jnt_type[i] == mjJNT_HINGE;
      json entry{{hinge ? "minRad" : "minM", number(low_[i])},
                 {hinge ? "maxRad" : "maxM", number(high_[i])},
                 {hinge ? "maxSpeedRadPerS" : "maxSpeedMPerS", number(speed_[i])}};
      if (atLimit_[i]) entry["atLimitPercent"] = percent(atLimit_[i]);
      j[nameOf(m_, mjOBJ_JOINT, i)] = entry;
    }
    return j;
  }

  json actuators(int limit) const {
    json j = json::object();
    for (int i = 0; i < m_->nactuator && i < limit; ++i) {
      const int out = outputOf(m_, i);
      // through the gear, this is the torque or force on the joint
      const double gear = std::abs(static_cast<double>(m_->actuator_gear[6 * out]));
      const int target = m_->actuator_trnid[2 * i];
      json entry{{"maxForce", number(force_[out])},
                 {"rmsForce", number(std::sqrt(squared_[out] / std::max(1.0, steps_)))}};
      if (m_->actuator_trntype[i] == mjTRN_JOINT) {
        const bool hinge = m_->jnt_type[target] == mjJNT_HINGE;
        entry[hinge ? "maxJointTorqueNm" : "maxJointForceN"] = number(force_[out] * gear);
      }
      if (saturated_[i]) entry["atLimitPercent"] = percent(saturated_[i]);
      j[nameOf(m_, mjOBJ_ACTUATOR, i)] = entry;
    }
    return j;
  }

  json contacts() const {
    json j{{"most", contacts_}};
    if (contacts_) {
      j["maxNormalForceN"] = number(contactForce_);
      j["maxNormalForceAtS"] = number(contactTime_);
      j["deepestM"] = number(std::max(0.0, deepest_));
    }
    return j;
  }

 private:
  json percent(double count) const { return number(std::round(1000 * count / steps_) / 10); }

  const mjModel* m_;
  std::vector<double> low_, high_, speed_, atLimit_, force_, squared_, saturated_;
  double steps_ = 0;
  int contacts_ = 0;
  double contactForce_ = 0, contactTime_ = 0, deepest_ = 0;
};

std::string dofName(const mjModel* m, int dof) {
  if (dof < 0 || dof >= m->nv) return "";
  return describe(m, mjOBJ_JOINT, m->dof_jntid[dof]);
}

// The degree of freedom whose number went bad, or -1 when all is well.
int badDof(const mjModel* m, const mjData* d) {
  for (int i = 0; i < m->nv; ++i) {
    if (mju_isBad(d->qvel[i]) || mju_isBad(d->qacc[i])) return i;
  }
  for (int i = 0; i < m->njnt; ++i) {
    static constexpr int kSizes[] = {7, 4, 1, 1};
    for (int k = 0; k < kSizes[m->jnt_type[i]]; ++k) {
      if (mju_isBad(d->qpos[m->jnt_qposadr[i] + k])) return m->jnt_dofadr[i];
    }
  }
  return -1;
}

// The actuator whose control went bad, or -1. MuJoCo would go on with all
// controls at 0.
int badActuator(const mjModel* m, const mjData* d) {
  for (int i = 0; i < m->nactuator; ++i) {
    for (int k = 0; k < m->actuator_ctrlnum[i]; ++k) {
      if (mju_isBad(d->ctrl[controlOf(m, i) + k])) return i;
    }
  }
  return -1;
}

// The first degree of freedom that an actuator moves.
int dofOf(const mjModel* m, const mjData* d, int actuator) {
  const int out = outputOf(m, actuator);
  return d->moment_rownnz[out] ? d->moment_colind[d->moment_rowadr[out]] : 0;
}

json likelyCauses(const mjModel* m, const mjData* start, int dof,
                  const ControllerSet& controllers) {
  json causes = json::array();
  double deepest = 0;
  for (int i = 0; i < start->ncon; ++i) {
    deepest = std::max(deepest, -static_cast<double>(start->contact[i].dist));
  }
  if (deepest > 1e-3) {
    causes.push_back("Parts overlapped by " + number(1000 * deepest).dump() +
                     " mm at the start; geometry_info lists them.");
  }
  const int body = m->dof_bodyid[dof];
  if (m->body_subtreemass[body] < 1e-4) {
    causes.push_back("Body '" + nameOf(m, mjOBJ_BODY, body) +
                     "' weighs less than 0.1 g; give it a realistic mass.");
  }
  if (!controllers.empty()) {
    causes.push_back("Controller gains that are too high for the time step; lower kp and kd.");
  }
  if (m->dof_damping[dof] == 0) {
    causes.push_back("The joint has no damping; add damping or armature.");
  }
  causes.push_back("A time step that is too long (now " + number(m->opt.timestep).dump() +
                   " s); try half, or integrator=\"implicitfast\".");
  return causes;
}

// Takes over the moving state at the end of an earlier run.
void continueFrom(const Run& run, const mjModel* m, mjData* d) {
  const mjModel* before = run.model();
  if (before->nq != m->nq || before->nv != m->nv || before->na != m->na || before->nu != m->nu) {
    throw ToolError(
        "The model has other joints or actuators than in the last run, so it cannot continue from "
        "there");
  }
  const DataPtr last = makeData(before);
  mj_setState(before, last.get(),
              run.states.data() + run.states.size() - static_cast<size_t>(run.stateSize),
              mjSTATE_INTEGRATION);
  mj_copyState(m, last.get(), d,
               mjSTATE_QPOS | mjSTATE_QVEL | mjSTATE_ACT | mjSTATE_CTRL | mjSTATE_WARMSTART);
}

}  // namespace

size_t Run::nearest(double t) const {
  const auto after = std::lower_bound(times.begin(), times.end(), t);
  if (after == times.begin()) return 0;
  if (after == times.end()) return times.size() - 1;
  const size_t i = static_cast<size_t>(after - times.begin());
  return times[i] - t < t - times[i - 1] ? i : i - 1;
}

void Run::restore(mjData* d, size_t sample) const {
  const mjModel* m = model();
  mj_setState(m, d, states.data() + sample * static_cast<size_t>(stateSize), mjSTATE_INTEGRATION);
  guarded("computing a moment of the run", [&] {
    mj_forward(m, d);
    mj_energyPos(m, d);
    mj_energyVel(m, d);
  });
}

void setVelocity(const mjModel* m, mjData* d, const json& velocity) {
  if (!velocity.is_object()) return;
  for (const auto& [name, value] : velocity.items()) {
    const int joint = findId(m, mjOBJ_JOINT, name);
    static constexpr int kSizes[] = {6, 3, 1, 1};
    const int size = kSizes[m->jnt_type[joint]];
    const json list = value.is_array() ? value : json::array({value});
    if (static_cast<int>(list.size()) != size ||
        !std::all_of(list.begin(), list.end(), [](const json& v) { return v.is_number(); })) {
      throw ToolError("The velocity of joint '" + name + "' takes " + std::to_string(size) +
                      (size == 1 ? " number" : " numbers"));
    }
    for (int i = 0; i < size; ++i) d->qvel[m->jnt_dofadr[joint] + i] = list[i].get<double>();
  }
}

json stateJson(const mjModel* m, const mjData* d, const std::vector<int>& bodies, int maxJoints) {
  json joints = json::object();
  int left = 0;
  for (int i = 0; i < m->njnt; ++i) {
    if (static_cast<int>(joints.size()) >= maxJoints) {
      ++left;
      continue;
    }
    const mjtNum* q = d->qpos + m->jnt_qposadr[i];
    const mjtNum* v = d->qvel + m->jnt_dofadr[i];
    json entry;
    switch (m->jnt_type[i]) {
      case mjJNT_FREE:
        entry = json{{"positionM", numbers(q, 3)},
                     {"quat", numbers(q + 3, 4)},
                     {"velocityMPerS", numbers(v, 3)},
                     {"angularVelocityRadPerS", numbers(v + 3, 3)}};
        break;
      case mjJNT_BALL:
        entry = json{{"quat", numbers(q, 4)}, {"angularVelocityRadPerS", numbers(v, 3)}};
        break;
      case mjJNT_SLIDE:
        entry = json{{"positionM", number(q[0])}, {"velocityMPerS", number(v[0])}};
        break;
      default:
        entry = json{{"angleRad", number(q[0])}, {"velocityRadPerS", number(v[0])}};
    }
    joints[nameOf(m, mjOBJ_JOINT, i)] = entry;
  }
  json j{{"timeS", number(d->time)}, {"joints", joints}};
  if (left) j["jointsLeftOut"] = left;
  json list = json::object();
  for (int body : bodies) {
    mjtNum velocity[6];
    mj_objectVelocity(m, d, mjOBJ_XBODY, body, velocity, 0);
    list[nameOf(m, mjOBJ_BODY, body)] = json{{"positionM", numbers(d->xpos + 3 * body, 3)},
                                             {"quat", numbers(d->xquat + 4 * body, 4)},
                                             {"comM", numbers(d->xipos + 3 * body, 3)},
                                             {"velocityMPerS", numbers(velocity + 3, 3)},
                                             {"angularVelocityRadPerS", numbers(velocity, 3)}};
  }
  if (!bodies.empty()) j["bodies"] = list;
  j["contacts"] = contactList(m, d, 20, false);
  return j;
}

std::shared_ptr<const Run> simulate(std::shared_ptr<const Compiled> compiled,
                                    const RunOptions& options, const RunObserver& observer) {
  const auto started = Clock::now();
  // a copy, because a run needs its own time step and no automatic reset
  mjModel* copy = nullptr;
  guarded("copying the model", [&] { copy = mj_copyModel(nullptr, compiled->model.get()); });
  if (!copy) throw ToolError("Not enough memory to copy the model");
  auto run = std::make_shared<Run>();
  run->own.reset(copy);
  mjModel* m = copy;
  if (options.timestep > 0) m->opt.timestep = options.timestep;
  m->opt.disableflags |= mjDSBL_AUTORESET;
  const double steps = std::ceil(options.duration / m->opt.timestep - 1e-9);
  if (steps > kMostSteps) {
    throw ToolError("This run would take " + number(steps).dump() + " steps; the most is " +
                    std::to_string(kMostSteps) + ". Shorten it");
  }

  const DataPtr data = makeData(m);
  mjData* d = data.get();
  setPose(m, d, options.pose);
  if (options.after) continueFrom(*options.after, m, d);
  d->time = 0;
  setVelocity(m, d, options.velocity);
  const auto pushes = parsePushes(m, options.pushes);
  ControllerSet controllers(m, d, options.controllers);
  guarded("starting the simulation", [&] { mj_forward(m, d); });
  const DataPtr first = makeData(m);
  mj_copyData(first.get(), m, d);

  run->compiled = std::move(compiled);
  run->stateSize = mj_stateSize(m, mjSTATE_INTEGRATION);
  const size_t room = std::max<size_t>(2, kMostStateBytes / (sizeof(mjtNum) * run->stateSize));
  int every = std::max(1, static_cast<int>(std::lround(1 / (options.sampleHz * m->opt.timestep))));
  every = std::max(every, static_cast<int>(std::ceil(steps / static_cast<double>(room - 1))));

  Peaks peaks(m, d);
  const auto sample = [&] {
    run->times.push_back(d->time);
    run->states.resize(run->states.size() + run->stateSize);
    mj_getState(m, d, run->states.data() + run->states.size() - run->stateSize,
                mjSTATE_INTEGRATION);
  };
  mj_energyPos(m, d);
  mj_energyVel(m, d);
  const double energyBefore = d->energy[0] + d->energy[1];

  auto lastLook = Clock::now();
  double done = 0;
  int bad = -1;
  while (true) {
    controllers.apply(m, d);
    if (const int actuator = badActuator(m, d); actuator >= 0) {
      bad = dofOf(m, d, actuator);
      if (run->times.empty()) {
        mju_zero(d->ctrl, m->nu);
        sample();  // so that a run always has its start
      }
      run->end = RunEnd::kUnstable;
      break;
    }
    applyPushes(pushes, m, d);
    if (std::fmod(done, every) == 0 || done >= steps) sample();
    if (done >= steps) break;
    try {
      guarded("simulating", [&] { mj_step(m, d); });
    } catch (const ToolError& e) {
      throw ToolError(std::string(e.what()) + " (at " + number(d->time).dump() + " s)");
    }
    ++done;
    if ((bad = badDof(m, d)) >= 0) {
      run->end = RunEnd::kUnstable;
      break;
    }
    peaks.add(d);
    if (secondsSince(lastLook) > 0.03) {
      lastLook = Clock::now();
      CallContext::reportProgress(done, steps);
      if (observer) observer(*run, d);
      if (CallContext::isCancelled()) {
        run->end = RunEnd::kCancelled;
      } else if (secondsSince(started) > options.wallSeconds) {
        run->end = RunEnd::kTimeout;
      } else {
        continue;
      }
      break;
    }
  }

  const double wall = secondsSince(started);
  json& s = run->summary;
  static const char* const kEnds[] = {"duration", "unstable", "timeout", "cancelled"};
  s["endedBy"] = kEnds[static_cast<int>(run->end)];
  s["stable"] = run->end != RunEnd::kUnstable;
  s["simulatedS"] = number(run->end == RunEnd::kUnstable ? run->times.back() : d->time);
  s["steps"] = done;
  s["timestepS"] = number(m->opt.timestep);
  s["realTimeS"] = number(std::round(1000 * wall) / 1000);
  s["samples"] = run->times.size();
  if (run->end == RunEnd::kUnstable) {
    s["instability"] = json{{"timeS", number(done * m->opt.timestep)},
                            {"where", dofName(m, bad)},
                            {"likelyCauses", likelyCauses(m, first.get(), bad, controllers)}};
  }
  // the last good state
  if (run->end == RunEnd::kUnstable) {
    mj_setState(m, d, run->states.data() + run->states.size() - run->stateSize,
                mjSTATE_INTEGRATION);
    guarded("computing the last good state", [&] { mj_forward(m, d); });
  } else {
    if (run->end != RunEnd::kDuration) sample();
    guarded("computing the final state", [&] { mj_forward(m, d); });
  }
  mj_energyPos(m, d);
  mj_energyVel(m, d);
  s["final"] = stateJson(m, d, {}, 30);
  double fastest = 0;
  for (int i = 0; i < m->nv; ++i) fastest = std::max(fastest, std::abs((double)d->qvel[i]));
  s["atRest"] = fastest < 0.01;
  s["joints"] = peaks.joints(30);
  s["actuators"] = peaks.actuators(30);
  s["contacts"] = peaks.contacts();
  s["energyJ"] =
      json{{"start", number(energyBefore)}, {"end", number(d->energy[0] + d->energy[1])}};

  json notes = controllers.notes();
  static const char* const kWarnings[] = {"The inertia matrix was nearly singular",
                                          "There were more contacts than fit in memory",
                                          "There were more constraints than fit in memory"};
  for (int i = 0; i < 3; ++i) {
    if (d->warning[i].number) {
      notes.push_back(std::string(kWarnings[i]) + " (" + std::to_string(d->warning[i].number) +
                      " times); the result is not reliable.");
    }
  }
  std::set<int> driven;
  for (const auto& c : controllers.describe()) {
    for (const std::string name :
         c.contains("actuators") ? c["actuators"] : json::array({c["actuator"]})) {
      const int id = mj_name2id(m, mjOBJ_ACTUATOR, name.c_str());
      if (id >= 0) driven.insert(id);
    }
  }
  for (int i = 0; i < m->nactuator; ++i) {
    if (driven.contains(i) || !isPositionServo(m, i) || m->actuator_trntype[i] != mjTRN_JOINT) {
      continue;
    }
    const double start = first->actuator_length[outputOf(m, i)];
    if (std::abs(start - first->ctrl[controlOf(m, i)]) > 0.05) {
      notes.push_back("Position servo '" + nameOf(m, mjOBJ_ACTUATOR, i) +
                      "' has no controller, so it pulls its joint to " +
                      number(first->ctrl[controlOf(m, i)]).dump() + ".");
    }
  }
  if (!notes.empty()) s["notes"] = notes;
  if (!controllers.empty()) s["controllers"] = controllers.describe();
  if (observer) observer(*run, d);
  return run;
}

json pushesSchema() {
  return args::list(
      args::object({{"body", args::text("The body to push, at its centre of mass.")},
                    {"forceN", args::numbers("Force along the world axes.", 3)},
                    {"torqueNm", args::numbers("Torque about the world axes.", 3)},
                    {"atS", args::number("When it starts (default 0).", 0)},
                    {"durationS", args::number("How long it lasts.", 0)},
                    {"frequencyHz", args::number("Swing back and forth, to shake the body.", 0)}},
                   {"body", "durationS"}),
      "Disturbances: forces on bodies during part of the run.");
}

}  // namespace mcp::engine
