// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/DesignChecks.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/Controllers.h"
#include "agentic/engine/ModelInfo.h"
#include "agentic/protocol/CallContext.h"

namespace mcp::engine {

namespace {

constexpr double kInfinite = std::numeric_limits<double>::infinity();

void stopIfCancelled() {
  if (CallContext::isCancelled()) throw ToolError("Cancelled");
}

ModelPtr copyOf(const mjModel* m) {
  mjModel* copy = nullptr;
  guarded("copying the model", [&] { copy = mj_copyModel(nullptr, m); });
  if (!copy) throw ToolError("Not enough memory to copy the model");
  return ModelPtr(copy);
}

bool isScalar(const mjModel* m, int joint) {
  return m->jnt_type[joint] == mjJNT_HINGE || m->jnt_type[joint] == mjJNT_SLIDE;
}

int scalarJoint(const mjModel* m, const std::string& name) {
  const int joint = findId(m, mjOBJ_JOINT, name);
  if (!isScalar(m, joint)) {
    throw ToolError("Joint '" + name + "' is a " + jointTypeName(m->jnt_type[joint]) +
                    " joint; this works with hinges and slides only");
  }
  return joint;
}

// Where a joint may go. A hinge without limits turns once around; a slide
// without limits stays where it is.
std::pair<double, double> rangeOf(const mjModel* m, const mjData* d, int joint) {
  if (m->jnt_limited[joint]) return {m->jnt_range[2 * joint], m->jnt_range[2 * joint + 1]};
  if (m->jnt_type[joint] == mjJNT_HINGE) return {-mjPI, mjPI};
  const double q = d->qpos[m->jnt_qposadr[joint]];
  return {q, q};
}

// Searches a box for the largest value of `f`: many samples, always the same
// ones, then steps along each axis from the best of them.
class Search {
 public:
  using Function = std::function<double(const std::vector<double>&)>;

  Search(std::vector<double> low, std::vector<double> high)
      : low_(std::move(low)), high_(std::move(high)) {}

  // A point of the box; the first ones are its middle and corners.
  std::vector<double> sample(int index) {
    std::vector<double> q(low_.size());
    const int corners = low_.size() <= 10 ? 1 << low_.size() : 0;
    for (size_t i = 0; i < q.size(); ++i) {
      double part = static_cast<double>(random_()) / 4294967296.0;
      if (index == 0) part = 0.5;
      if (index > 0 && index <= corners) part = ((index - 1) >> i) & 1;
      q[i] = low_[i] + part * (high_[i] - low_[i]);
    }
    return q;
  }

  // Improves q until steps of a millionth of the range do not help.
  double climb(std::vector<double>* q, const Function& f) const {
    double best = f(*q);
    for (double step = 0.25; step > 1e-6;) {
      bool better = false;
      for (size_t i = 0; i < q->size(); ++i) {
        for (double sign : {1.0, -1.0}) {
          std::vector<double> next = *q;
          next[i] = std::clamp(next[i] + sign * step * (high_[i] - low_[i]), low_[i], high_[i]);
          const double value = f(next);
          if (value > best) {
            best = value;
            *q = next;
            better = true;
          }
        }
      }
      if (!better) step /= 2;
    }
    return best;
  }

 private:
  std::vector<double> low_, high_;
  std::mt19937 random_{1};
};

json jointValues(const mjModel* m, const std::vector<int>& joints, const std::vector<double>& q) {
  json values = json::object();
  for (size_t i = 0; i < joints.size(); ++i) {
    values[nameOf(m, mjOBJ_JOINT, joints[i])] = number(q[i]);
  }
  return values;
}

// ---------------------------------------------------------------- torque

// What the actuators of a joint can deliver in each direction.
struct Capacity {
  double low = 0, high = 0;
  bool driven = false;
};

Capacity capacityOf(const mjModel* m, int joint) {
  Capacity total;
  for (int i = 0; i < m->nactuator; ++i) {
    if (m->actuator_trntype[i] != mjTRN_JOINT || m->actuator_trnid[2 * i] != joint) continue;
    total.driven = true;
    double low = -kInfinite, high = kInfinite;
    if (m->actuator_forcelimited[i]) {
      low = m->actuator_forcerange[2 * i];
      high = m->actuator_forcerange[2 * i + 1];
    }
    const int c = controlOf(m, i);
    if (isDirect(m, i) && m->actuator_biastype[i] == mjBIAS_NONE && m->actuator_ctrllimited[c]) {
      const double gain = m->actuator_gainprm[mjNGAIN * i];
      const double a = gain * m->actuator_ctrlrange[2 * c];
      const double b = gain * m->actuator_ctrlrange[2 * c + 1];
      low = std::max(low, std::min(a, b));
      high = std::min(high, std::max(a, b));
    }
    const double gear = m->actuator_gear[6 * outputOf(m, i)];
    if (gear == 0) continue;
    total.low += std::min(gear * low, gear * high);
    total.high += std::max(gear * low, gear * high);
  }
  if (total.driven && m->jnt_actfrclimited[joint]) {
    total.low = std::max<double>(total.low, m->jnt_actfrcrange[2 * joint]);
    total.high = std::min<double>(total.high, m->jnt_actfrcrange[2 * joint + 1]);
  }
  return total;
}

// Adds a small, heavy thing to a body: its mass, centre of mass and inertia.
void addPayload(mjModel* m, const json& payload) {
  const double extra = payload["massKg"].get<double>();
  int body = 0;
  mjtNum at[3];  // in the frame of the body
  if (payload.contains("site")) {
    const int site = findId(m, mjOBJ_SITE, payload["site"].get<std::string>());
    body = m->site_bodyid[site];
    mju_copy3(at, m->site_pos + 3 * site);
  } else if (payload.contains("body")) {
    body = findId(m, mjOBJ_BODY, payload["body"].get<std::string>());
    mju_copy3(at, m->body_ipos + 3 * body);
  } else {
    throw ToolError("`payload` needs the `site` or `body` that carries it");
  }
  if (body == 0) throw ToolError("The world cannot carry a payload");

  const double before = m->body_mass[body], mass = before + extra;
  mjtNum center[3], rotation[9], total[9] = {0};
  for (int k = 0; k < 3; ++k) {
    center[k] = (before * m->body_ipos[3 * body + k] + extra * at[k]) / mass;
  }
  mju_quat2Mat(rotation, m->body_iquat + 4 * body);
  const auto addPoint = [&](double weight, const mjtNum* point) {
    mjtNum r[3];
    mju_sub3(r, point, center);
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        total[3 * a + b] += weight * ((a == b ? mju_dot3(r, r) : 0) - r[a] * r[b]);
      }
    }
  };
  addPoint(before, m->body_ipos + 3 * body);
  addPoint(extra, at);
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < 3; ++b) {
      for (int k = 0; k < 3; ++k) {
        total[3 * a + b] +=
            rotation[3 * a + k] * m->body_inertia[3 * body + k] * rotation[3 * b + k];
      }
    }
  }
  mjtNum vectors[9];
  mju_eig3(m->body_inertia + 3 * body, vectors, m->body_iquat + 4 * body, total);
  mju_copy3(m->body_ipos + 3 * body, center);
  m->body_mass[body] = mass;
  const DataPtr scratch = makeData(m);
  mjData* s = scratch.get();
  guarded("adding the payload", [&] { mj_setConst(m, s); });
}

// A motion through given points that stops at each of them, as smooth as
// possible in between (minimum jerk).
struct Motion {
  int joint = 0;
  std::vector<double> times, values;

  void at(double t, double* q, double* v, double* a) const {
    *v = *a = 0;
    const size_t i =
        static_cast<size_t>(std::upper_bound(times.begin(), times.end(), t) - times.begin());
    if (i == 0 || i == times.size()) {
      *q = i ? values.back() : values.front();
      return;
    }
    const double length = times[i] - times[i - 1], way = values[i] - values[i - 1];
    const double s = (t - times[i - 1]) / length, s2 = s * s, s3 = s2 * s;
    *q = values[i - 1] + way * (10 * s3 - 15 * s3 * s + 6 * s3 * s2);
    *v = way / length * (30 * s2 - 60 * s3 + 30 * s2 * s2);
    *a = way / (length * length) * (60 * s - 180 * s2 + 120 * s3);
  }
};

std::vector<Motion> parseMotions(const mjModel* m, const json& list) {
  std::vector<Motion> motions;
  for (const auto& item : list) {
    Motion motion;
    motion.joint = scalarJoint(m, item["joint"].get<std::string>());
    motion.times = item["times"].get<std::vector<double>>();
    motion.values = item["values"].get<std::vector<double>>();
    if (motion.times.size() != motion.values.size()) {
      throw ToolError("`times` and `values` of a motion need the same number of entries");
    }
    for (size_t i = 1; i < motion.times.size(); ++i) {
      if (motion.times[i] <= motion.times[i - 1]) throw ToolError("`times` must increase");
    }
    motions.push_back(std::move(motion));
  }
  return motions;
}

struct Load {
  double high = 0, low = 0;  // the largest torque in each direction
  double squared = 0;
  double speed = 0, power = 0;
  json atHigh, atLow;  // when or where
};

}  // namespace

json checkTorque(const mjModel* original, const json& a) {
  const ModelPtr copy = copyOf(original);
  mjModel* m = copy.get();
  const double wanted = a.value("marginFactor", 1.3);
  if (a.contains("payload")) addPayload(m, a["payload"]);
  // only what moves the joints: gravity, inertia, springs and damping
  m->opt.disableflags |= mjDSBL_CONTACT | mjDSBL_LIMIT | mjDSBL_EQUALITY | mjDSBL_FRICTIONLOSS;
  const DataPtr data = makeData(m);
  mjData* d = data.get();
  setPose(m, d, a.value("pose", json()));
  // at rest: setPose() leaves the acceleration of free fall, a keyframe its speeds
  mju_zero(d->qvel, m->nv);
  mju_zero(d->qacc, m->nv);

  std::vector<int> joints;
  if (a.contains("joints")) {
    for (const auto& name : a["joints"]) joints.push_back(scalarJoint(m, name.get<std::string>()));
  } else {
    for (int i = 0; i < m->njnt; ++i) {
      if (isScalar(m, i) && capacityOf(m, i).driven) joints.push_back(i);
    }
    if (joints.empty()) {
      for (int i = 0; i < m->njnt; ++i) {
        if (isScalar(m, i)) joints.push_back(i);
      }
    }
  }
  if (joints.empty()) throw ToolError("The model has no hinge or slide joint to check");

  std::vector<Load> loads(joints.size());
  double samples = 0;
  const auto torque = [&](int joint) {
    const int dof = m->jnt_dofadr[joint];
    const double v = d->qvel[dof];
    return d->qfrc_inverse[dof] + (v > 0 ? 1 : v < 0 ? -1 : 0) * m->dof_frictionloss[dof];
  };
  const auto record = [&](const std::function<json()>& where) {
    ++samples;
    for (size_t i = 0; i < joints.size(); ++i) {
      const double t = torque(joints[i]), v = d->qvel[m->jnt_dofadr[joints[i]]];
      Load& load = loads[i];
      if (t > load.high) {
        load.high = t;
        load.atHigh = where();
      }
      if (t < load.low) {
        load.low = t;
        load.atLow = where();
      }
      load.squared += t * t;
      load.speed = std::max(load.speed, std::abs(v));
      load.power = std::max(load.power, t * v);
    }
  };
  const auto inverse = [&] { guarded("computing torques", [&] { mj_inverse(m, d); }); };

  json assumptions{
      "Contacts, joint limits and <equality> constraints are left out, so closed loops "
      "and things the robot touches carry nothing."};
  const bool follows = a.contains("motion"), anywhere = a.value("anyPose", false);
  if (follows && anywhere) throw ToolError("Give either `motion` or `anyPose`");
  std::string question;
  if (follows) {
    question = "follow the motion";
    const auto motions = parseMotions(m, a["motion"]);
    double begin = kInfinite, end = -kInfinite;
    for (const Motion& motion : motions) {
      begin = std::min(begin, motion.times.front());
      end = std::max(end, motion.times.back());
    }
    constexpr int kSteps = 4000;
    for (int step = 0; step <= kSteps; ++step) {
      const double t = begin + (end - begin) * step / kSteps;
      for (const Motion& motion : motions) {
        double q = 0, v = 0, acceleration = 0;
        motion.at(t, &q, &v, &acceleration);
        d->qpos[m->jnt_qposadr[motion.joint]] = q;
        d->qvel[m->jnt_dofadr[motion.joint]] = v;
        d->qacc[m->jnt_dofadr[motion.joint]] = acceleration;
      }
      inverse();
      record([&] { return json{{"timeS", number(t)}}; });
    }
    assumptions.push_back(
        "The motion stops at every given point and is smooth in between (minimum jerk); joints "
        "without a motion keep their pose.");
  } else if (anywhere) {
    question = "hold any pose within the joint limits";
    std::vector<double> low, high;
    for (int joint : joints) {
      const auto range = rangeOf(m, d, joint);
      low.push_back(range.first);
      high.push_back(range.second);
    }
    Search search(low, high);
    const auto place = [&](const std::vector<double>& q) {
      for (size_t i = 0; i < joints.size(); ++i) d->qpos[m->jnt_qposadr[joints[i]]] = q[i];
      inverse();
    };
    std::vector<std::array<std::vector<double>, 2>> worst(joints.size());
    std::vector<std::array<double, 2>> most(joints.size(), {0, 0});
    constexpr int kSamples = 5000;
    for (int k = 0; k < kSamples; ++k) {
      if (k % 256 == 0) stopIfCancelled();
      const auto q = search.sample(k);
      place(q);
      for (size_t i = 0; i < joints.size(); ++i) {
        for (int side = 0; side < 2; ++side) {
          const double t = (side ? -1 : 1) * torque(joints[i]);
          if (t > most[i][side]) {
            most[i][side] = t;
            worst[i][side] = q;
          }
        }
      }
    }
    for (size_t i = 0; i < joints.size(); ++i) {
      for (int side = 0; side < 2; ++side) {
        auto& q = worst[i][side];
        if (q.empty()) continue;
        search.climb(&q, [&](const std::vector<double>& candidate) {
          place(candidate);
          return (side ? -1 : 1) * torque(joints[i]);
        });
        place(q);
        record([&] { return json{{"joints", jointValues(m, joints, q)}}; });
      }
    }
    assumptions.push_back("The worst pose was searched for with " + std::to_string(kSamples) +
                          " samples and refined; poses in which parts collide are included.");
    assumptions.push_back(
        "A hinge without limits turns all the way round; a slide without limits "
        "stays where it is.");
  } else {
    question = "hold the pose";
    inverse();
    record([] { return json(); });
  }
  for (int i = 0; i < m->njnt; ++i) {
    if (m->jnt_type[i] == mjJNT_FREE || m->jnt_type[i] == mjJNT_BALL) {
      assumptions.push_back("Bodies that move freely are held in place by something else.");
      break;
    }
  }

  bool ok = true;
  json list = json::array();
  for (size_t i = 0; i < joints.size(); ++i) {
    const int joint = joints[i];
    const bool hinge = m->jnt_type[joint] == mjJNT_HINGE;
    const std::string unit = hinge ? "Nm" : "N";
    const Load& load = loads[i];
    const Capacity capacity = capacityOf(m, joint);
    const bool up = load.high >= -load.low;
    json entry{{"joint", nameOf(m, mjOBJ_JOINT, joint)},
               {"needed" + unit, number(up ? load.high : load.low)}};
    const json& where = up ? load.atHigh : load.atLow;
    if (where.is_object()) entry["at"] = where;
    if (follows) {
      entry["rms" + unit] = number(std::sqrt(load.squared / samples));
      entry[hinge ? "maxSpeedRadPerS" : "maxSpeedMPerS"] = number(load.speed);
      entry["maxPowerW"] = number(load.power);
    }
    if (!capacity.driven) {
      entry["note"] = "No actuator drives this joint.";
    } else if (std::isinf(capacity.low) || std::isinf(capacity.high)) {
      entry["note"] = "The actuator has no force limit; set forcerange or ctrlrange to check it.";
    } else {
      const double margin = std::min(load.high > 1e-9 ? capacity.high / load.high : kInfinite,
                                     load.low < -1e-9 ? capacity.low / load.low : kInfinite);
      entry["available" + unit] = {number(capacity.low), number(capacity.high)};
      entry["marginFactor"] = number(margin);  // null: it needs nothing
      entry["ok"] = margin >= wanted;
      ok = ok && margin >= wanted;
    }
    list.push_back(entry);
  }
  assumptions.push_back(
      "Motors deliver their full force at any speed; check maxSpeed against the "
      "data sheet of the motor.");
  return json{{"question", "What does it take to " + question + "?"},
              {"ok", ok},
              {"requiredMarginFactor", number(wanted)},
              {"joints", list},
              {"assumptions", assumptions}};
}

// ----------------------------------------------------------------- reach

json checkReach(const mjModel* m, const json& a) {
  const DataPtr data = makeData(m);
  mjData* d = data.get();
  setPose(m, d, a.value("pose", json()));
  const bool site = a.contains("site");
  if (site == a.contains("body")) throw ToolError("Give either the `site` or the `body` to move");
  const int id =
      findId(m, site ? mjOBJ_SITE : mjOBJ_BODY, a[site ? "site" : "body"].get<std::string>());
  const int body = site ? m->site_bodyid[id] : id;
  const mjtNum* tool = (site ? d->site_xpos : d->xpos) + 3 * id;

  std::vector<int> joints;  // from the base to the tool
  if (a.contains("joints")) {
    for (const auto& name : a["joints"]) joints.push_back(scalarJoint(m, name.get<std::string>()));
  } else {
    for (int b = body; b > 0; b = m->body_parentid[b]) {
      for (int k = m->body_jntnum[b] - 1; k >= 0; --k) {
        if (isScalar(m, m->body_jntadr[b] + k))
          joints.insert(joints.begin(), m->body_jntadr[b] + k);
      }
    }
  }
  if (joints.empty()) throw ToolError("No hinge or slide joint moves it");
  std::vector<double> low, high;
  for (int joint : joints) {
    const auto range = rangeOf(m, d, joint);
    low.push_back(range.first);
    high.push_back(range.second);
  }
  mjtNum base[3];
  mju_copy3(base, d->xanchor + 3 * joints[0]);

  const auto place = [&](const std::vector<double>& q) {
    for (size_t i = 0; i < joints.size(); ++i) d->qpos[m->jnt_qposadr[joints[i]]] = q[i];
    guarded("moving the joints", [&] { mj_kinematics(m, d); });
  };
  Search search(low, high);
  constexpr int kSamples = 20000;
  Bounds bounds;
  std::vector<double> farthest, nearest;
  double most = -1, least = kInfinite;
  std::vector<std::pair<std::vector<double>, std::array<double, 3>>> cloud;
  cloud.reserve(kSamples);
  for (int k = 0; k < kSamples; ++k) {
    if (k % 1024 == 0) stopIfCancelled();
    auto q = search.sample(k);
    place(q);
    const double point[3] = {tool[0], tool[1], tool[2]};
    bounds.add(point);
    const double distance = mju_dist3(tool, base);
    if (distance > most) {
      most = distance;
      farthest = q;
    }
    if (distance < least) {
      least = distance;
      nearest = q;
    }
    cloud.push_back({std::move(q), {point[0], point[1], point[2]}});
  }
  const auto refine = [&](std::vector<double> q, const Search::Function& f) {
    const double best = search.climb(&q, [&](const std::vector<double>& candidate) {
      place(candidate);
      return f(candidate);
    });
    place(q);
    const double point[3] = {tool[0], tool[1], tool[2]};
    bounds.add(point);
    return std::pair(best, q);
  };
  const auto far = refine(farthest, [&](const auto&) { return mju_dist3(tool, base); });
  const auto near = refine(nearest, [&](const auto&) { return -mju_dist3(tool, base); });
  for (int axis = 0; axis < 3; ++axis) {
    for (int sign : {1, -1}) {
      const auto start =
          std::max_element(cloud.begin(), cloud.end(), [&](const auto& x, const auto& y) {
            return sign * x.second[axis] < sign * y.second[axis];
          });
      refine(start->first, [&](const auto&) { return static_cast<double>(sign * tool[axis]); });
    }
  }

  json reply{{"point", describe(m, site ? mjOBJ_SITE : mjOBJ_BODY, id)},
             {"baseM", numbers(base, 3)},
             {"farthestM", number(far.first)},
             {"farthestAt", jointValues(m, joints, far.second)},
             {"nearestM", number(-near.first)},
             {"bounds", bounds.toJson()}};
  json names = json::array();
  for (int joint : joints) names.push_back(nameOf(m, mjOBJ_JOINT, joint));
  reply["joints"] = names;

  if (a.contains("targets")) {
    const double tolerance = a.value("toleranceM", 0.001);
    bool all = true;
    json targets = json::array();
    for (const auto& item : a["targets"]) {
      stopIfCancelled();
      mjtNum target[3];
      for (int k = 0; k < 3; ++k) target[k] = item[k].get<double>();
      const auto distance = [&](const std::array<double, 3>& p) {
        return std::hypot(p[0] - target[0], p[1] - target[1], p[2] - target[2]);
      };
      // from several of the closest samples, since a search can get stuck
      constexpr size_t kStarts = 8;
      std::partial_sort(
          cloud.begin(), cloud.begin() + kStarts, cloud.end(),
          [&](const auto& x, const auto& y) { return distance(x.second) < distance(y.second); });
      double closest = kInfinite;
      std::vector<double> best;
      for (size_t start = 0; start < kStarts && closest > tolerance / 100; ++start) {
        std::vector<double> q = cloud[start].first;
        // damped least squares, within the limits
        double damping = 1e-4;
        place(q);
        double error = mju_dist3(tool, target);
        for (int step = 0; step < 100 && error > tolerance / 100; ++step) {
          std::vector<mjtNum> jacobian(3 * static_cast<size_t>(m->nv));
          guarded("finding joint values", [&] {
            mj_comPos(m, d);
            mj_jac(m, d, jacobian.data(), nullptr, tool, body);
          });
          mjtNum square[9] = {0}, inverse[9], offset[3], force[3];
          for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
              for (int joint : joints) {
                const int dof = m->jnt_dofadr[joint];
                square[3 * r + c] += jacobian[r * m->nv + dof] * jacobian[c * m->nv + dof];
              }
            }
            square[4 * r] += damping;
          }
          // the inverse of a symmetric 3 x 3 matrix
          mju_cross(inverse, square + 3, square + 6);
          mju_cross(inverse + 3, square + 6, square);
          mju_cross(inverse + 6, square, square + 3);
          const double determinant = mju_dot3(square, inverse);
          mju_sub3(offset, target, tool);
          mju_mulMatTVec3(force, inverse, offset);
          std::vector<double> next = q;
          for (size_t i = 0; i < joints.size(); ++i) {
            const int dof = m->jnt_dofadr[joints[i]];
            double move = 0;
            for (int r = 0; r < 3; ++r) move += jacobian[r * m->nv + dof] * force[r] / determinant;
            next[i] = std::clamp(q[i] + move, low[i], high[i]);
          }
          place(next);
          const double after = mju_dist3(tool, target);
          if (after < error) {
            q = next;
            error = after;
            damping = std::max(1e-9, damping / 4);
          } else {
            damping *= 8;
            if (damping > 1e6) break;
            place(q);
          }
        }
        if (error > tolerance / 100) {
          error = -search.climb(&q, [&](const std::vector<double>& candidate) {
            place(candidate);
            return -mju_dist3(tool, target);
          });
        }
        if (error < closest) {
          closest = error;
          best = q;
        }
      }
      place(best);
      guarded("looking for collisions", [&] { mj_forward(m, d); });
      const bool reached = closest <= tolerance;
      all = all && reached;
      json entry{{"targetM", numbers(target, 3)},
                 {"reachable", reached},
                 {"missedByM", number(closest)},
                 {"joints", jointValues(m, joints, best)}};
      const json overlaps = contactList(m, d, 5, true);
      if (!overlaps.empty()) entry["overlaps"] = overlaps;
      targets.push_back(entry);
    }
    reply["ok"] = all;
    reply["targets"] = targets;
  }
  reply["assumptions"] = {
      "Only the position counts, not the direction in which the tool points.",
      "Poses in which parts collide are included; `overlaps` lists the collisions at a target.",
      "A hinge without limits turns all the way round; a slide without limits stays where it is.",
      "<equality> constraints are left out, so a closed loop may reach less.",
      "The extremes were searched for with " + std::to_string(kSamples) + " samples and refined."};
  return reply;
}

// ------------------------------------------------------------- clearance

namespace {

std::vector<int> bodiesOf(const mjModel* m, const json& names) {
  std::vector<int> list;
  for (const auto& name : names) list.push_back(findId(m, mjOBJ_BODY, name.get<std::string>()));
  return list;
}

// Whether MuJoCo would let these bodies collide: not when they are fixed to
// each other, joined by a joint, or excluded.
bool mayTouch(const mjModel* m, int a, int b) {
  const int weldA = m->body_weldid[a], weldB = m->body_weldid[b];
  if (weldA == weldB) return false;
  const int aboveA = m->body_weldid[m->body_parentid[weldA]];
  const int aboveB = m->body_weldid[m->body_parentid[weldB]];
  if (weldA && weldB && (weldA == aboveB || weldB == aboveA)) return false;
  const int signature = (std::min(a, b) << 16) + std::max(a, b);
  return std::find(m->exclude_signature, m->exclude_signature + m->nexclude, signature) ==
         m->exclude_signature + m->nexclude;
}

}  // namespace

json checkClearance(const mjModel* m, mjData* d, const Run* run, const json& a) {
  const auto first = bodiesOf(m, a["a"]);
  const auto second = bodiesOf(m, a.value("b", json::array()));
  // a geom belongs to the group of its closest listed ancestor
  const auto groupOf = [&](int body) {
    for (int b = body;; b = m->body_parentid[b]) {
      if (std::find(first.begin(), first.end(), b) != first.end()) return 1;
      if (std::find(second.begin(), second.end(), b) != second.end()) return 2;
      if (b == 0) return second.empty() ? 2 : 0;
    }
  };
  // shapes that collide; for a body that has none, the ones that are only seen
  std::vector<int> groups[3];
  for (int body = 0; body < m->nbody; ++body) {
    const int from = m->body_geomadr[body], count = m->body_geomnum[body];
    bool collides = false;
    for (int g = from; g < from + count; ++g) {
      collides = collides || m->geom_contype[g] || m->geom_conaffinity[g];
    }
    for (int g = from; g < from + count; ++g) {
      if (!collides || m->geom_contype[g] || m->geom_conaffinity[g]) {
        groups[groupOf(body)].push_back(g);
      }
    }
  }
  std::vector<std::pair<int, int>> pairs;
  for (int x : groups[1]) {
    for (int y : groups[2]) {
      if (mayTouch(m, m->geom_bodyid[x], m->geom_bodyid[y])) pairs.push_back({x, y});
    }
  }
  if (pairs.empty()) {
    throw ToolError(
        "There is nothing to compare: the parts have no shapes, or are fixed or joined "
        "directly to each other");
  }

  constexpr double kFar = 10;  // metres; nothing farther is measured
  double least = kFar;
  std::pair<int, int> closest{-1, -1};
  mjtNum segment[6] = {0};
  json when;
  const auto measure = [&](const std::function<json()>& where) {
    bool closer = false;
    for (const auto& [x, y] : pairs) {
      const double rx = m->geom_rbound[x], ry = m->geom_rbound[y];
      if (rx > 0 && ry > 0 &&
          mju_dist3(d->geom_xpos + 3 * x, d->geom_xpos + 3 * y) - rx - ry > least) {
        continue;
      }
      mjtNum points[6];
      double distance = 0;
      guarded("measuring a distance",
              [&] { distance = mj_geomDistance(m, d, x, y, std::max(least, 0.001), points); });
      if (distance < least) {
        least = distance;
        closest = {x, y};
        mju_copy(segment, points, 6);
        closer = true;
      }
    }
    if (closer) when = where();
  };

  std::string over;
  if (run) {
    over = "the last run";
    for (size_t i = 0; i < run->samples(); ++i) {
      if (i % 32 == 0) stopIfCancelled();
      run->restore(d, i);
      measure([&] { return json{{"timeS", number(run->times[i])}}; });
    }
  } else if (a.contains("ranges")) {
    over = "the ranges";
    std::vector<int> joints;
    std::vector<double> low, high;
    for (const auto& item : a["ranges"]) {
      joints.push_back(scalarJoint(m, item["joint"].get<std::string>()));
      const auto range = rangeOf(m, d, joints.back());
      low.push_back(item.value("from", range.first));
      high.push_back(item.value("to", range.second));
    }
    const int steps = a.value("steps", joints.size() == 1 ? 200 : joints.size() == 2 ? 50 : 20);
    int total = 1;
    for (size_t i = 0; i < joints.size(); ++i) total *= steps + 1;
    for (int k = 0; k < total; ++k) {
      if (k % 32 == 0) stopIfCancelled();
      std::vector<double> q;
      for (size_t i = 0, rest = k; i < joints.size(); ++i, rest /= steps + 1) {
        q.push_back(low[i] + (high[i] - low[i]) * static_cast<double>(rest % (steps + 1)) / steps);
        d->qpos[m->jnt_qposadr[joints[i]]] = q.back();
      }
      guarded("moving the joints", [&] { mj_kinematics(m, d); });
      measure([&] { return json{{"joints", jointValues(m, joints, q)}}; });
    }
  } else {
    over = "this pose";
    measure([] { return json(); });
  }

  const double wanted = a.value("minimumM", 0.0);
  json reply{{"over", over},
             {"ok", least >= wanted},
             {"requiredM", number(wanted)},
             {"pairsCompared", pairs.size()},
             {"assumptions",
              {"Meshes count as their convex hull, as in MuJoCo's collisions.",
               "Parts that are fixed or joined directly to each other, or excluded from collisions "
               "by the model, are not compared."}}};
  if (over != "this pose") {
    reply["assumptions"].push_back(
        "Only the recorded or listed moments were checked; between them "
        "parts may come a little closer.");
  }
  if (closest.first < 0) {
    reply["distanceM"] = nullptr;
    reply["note"] = "Everything stays more than " + number(kFar).dump() + " m apart.";
    return reply;
  }
  reply["distanceM"] = number(least);
  reply["a"] = {{"body", nameOf(m, mjOBJ_BODY, m->geom_bodyid[closest.first])},
                {"geom", describe(m, mjOBJ_GEOM, closest.first)},
                {"pointM", numbers(segment, 3)}};
  reply["b"] = {{"body", nameOf(m, mjOBJ_BODY, m->geom_bodyid[closest.second])},
                {"geom", describe(m, mjOBJ_GEOM, closest.second)},
                {"pointM", numbers(segment + 3, 3)}};
  if (when.is_object()) reply["at"] = when;
  return reply;
}

// ------------------------------------------------------------- stability

json checkStability(const mjModel* original, mjData* pose, const json& a) {
  const ModelPtr copy = copyOf(original);
  mjModel* m = copy.get();
  const DataPtr data = makeData(m);
  mjData* d = data.get();
  mj_copyState(m, pose, d, mjSTATE_FULLPHYSICS | mjSTATE_USER);

  int body = -1;
  if (a.contains("body")) {
    body = findId(m, mjOBJ_BODY, a["body"].get<std::string>());
  } else {
    for (int i = 1; i < m->nbody; ++i) {
      if (m->body_jntnum[i] && m->jnt_type[m->body_jntadr[i]] == mjJNT_FREE &&
          (body < 0 || m->body_subtreemass[i] > m->body_subtreemass[body])) {
        body = i;
      }
    }
    if (body < 0) {
      throw ToolError(
          "Nothing in this model can tip over: no body has a free joint. If the base is "
          "not bolted down in reality, give it a <freejoint/>");
    }
  }
  if (body == 0) throw ToolError("The world cannot tip over");

  // where it stands, counting shapes that are a hair above the ground
  const double tolerance = a.value("toleranceM", 0.002);
  for (int i = 0; i < m->ngeom; ++i) m->geom_margin[i] += tolerance;
  guarded("finding what it stands on", [&] { mj_forward(m, d); });

  mjtNum up[3];
  mju_scl3(up, m->opt.gravity, -1);
  const double gravity = mju_normalize3(up);
  if (gravity < 1e-9) throw ToolError("Without gravity nothing tips over");
  mjtNum sideX[3] = {1, 0, 0}, sideY[3];
  if (std::abs(up[0]) > 0.9) mju_copy3(sideX, std::array<mjtNum, 3>{0, 1, 0}.data());
  mju_addToScl3(sideX, up, -mju_dot3(sideX, up));
  mju_normalize3(sideX);
  mju_cross(sideY, up, sideX);

  struct Point {
    double x, y;
    std::array<mjtNum, 3> at;
  };
  std::vector<Point> points;
  double friction = kInfinite;
  std::set<std::string> ground;
  for (int i = 0; i < d->ncon; ++i) {
    const mjContact& contact = d->contact[i];
    if (contact.geom[0] < 0 || contact.geom[1] < 0) continue;
    const bool in0 = inSubtree(m, m->geom_bodyid[contact.geom[0]], body);
    const bool in1 = inSubtree(m, m->geom_bodyid[contact.geom[1]], body);
    // what is beside it does not carry it
    if (in0 == in1 || std::abs(mju_dot3(contact.frame, up)) < 0.5) continue;
    points.push_back({mju_dot3(contact.pos, sideX),
                      mju_dot3(contact.pos, sideY),
                      {contact.pos[0], contact.pos[1], contact.pos[2]}});
    friction = std::min<double>(friction, contact.friction[0]);
    ground.insert(describe(m, mjOBJ_GEOM, contact.geom[in0 ? 1 : 0]));
  }
  const std::string name = nameOf(m, mjOBJ_BODY, body);
  if (points.empty()) {
    throw ToolError("Body '" + name +
                    "' stands on nothing in this pose. Let it settle with sim_run "
                    "and give pose: {runTimeS: ...}, or lower it onto the ground");
  }

  // the outline of the support, counterclockwise
  std::sort(points.begin(), points.end(), [](const Point& p, const Point& q) {
    return std::pair(p.x, p.y) < std::pair(q.x, q.y);
  });
  const auto turn = [](const Point& o, const Point& p, const Point& q) {
    return (p.x - o.x) * (q.y - o.y) - (p.y - o.y) * (q.x - o.x);
  };
  std::vector<Point> outline;
  for (int pass = 0; pass < 2; ++pass) {
    const size_t start = outline.size();
    for (const Point& p : points) {
      while (outline.size() >= start + 2 &&
             turn(outline[outline.size() - 2], outline.back(), p) <= 1e-12) {
        outline.pop_back();
      }
      outline.push_back(p);
    }
    outline.pop_back();
    std::reverse(points.begin(), points.end());
  }

  const MassProperties mass = massOf(m, d, body);
  const mjtNum center[3] = {mass.com[0], mass.com[1], mass.com[2]};
  json reply{{"body", name},
             {"massKg", number(mass.mass)},
             {"comM", numbers(center, 3)},
             {"standsOn", ground},
             {"contactPoints", points.size()}};
  json corners = json::array();
  for (const Point& p : outline) corners.push_back(numbers(p.at.data(), 3));
  reply["supportOutlineM"] = corners;
  json assumptions{"Everything is rigid and at rest, and the joints are held where they are.",
                   "The ground carries it at the contact points that MuJoCo finds; curved and mesh "
                   "shapes have only a few of them."};

  double area = 0;
  for (size_t i = 0; i < outline.size(); ++i) {
    const Point &p = outline[i], &q = outline[(i + 1) % outline.size()];
    area += (p.x * q.y - q.x * p.y) / 2;
  }
  reply["supportAreaM2"] = number(area);
  if (outline.size() < 3 || area < 1e-9) {
    reply["stable"] = false;
    reply["ok"] = false;
    reply["note"] =
        "It stands on a point or a line, so it tips over unless it is balanced actively.";
    reply["assumptions"] = assumptions;
    return reply;
  }

  // the edge over which it tips first
  double leastAngle = kInfinite, leastDistance = kInfinite, leastPush = kInfinite;
  json edge;
  for (size_t i = 0; i < outline.size(); ++i) {
    const Point &p = outline[i], &q = outline[(i + 1) % outline.size()];
    mjtNum axis[3], arm[3], upright[3], inward[3];
    mju_sub3(axis, q.at.data(), p.at.data());
    if (mju_normalize3(axis) < 1e-9) continue;
    // in the plane across the edge
    mju_sub3(arm, center, p.at.data());
    mju_addToScl3(arm, axis, -mju_dot3(arm, axis));
    mju_addScl3(upright, up, axis, -mju_dot3(up, axis));
    mju_normalize3(upright);
    mju_cross(inward, upright, axis);
    const double distance = mju_dot3(arm, inward), height = mju_dot3(arm, upright);
    const double angle = std::atan2(distance, height);
    leastDistance = std::min(leastDistance, distance);
    if (height > 0) leastPush = std::min(leastPush, mass.mass * gravity * distance / height);
    if (angle < leastAngle) {
      leastAngle = angle;
      edge = {{"fromM", numbers(p.at.data(), 3)}, {"toM", numbers(q.at.data(), 3)}};
    }
  }
  const double degrees = leastAngle * 180 / mjPI, wanted = a.value("minimumTipDeg", 0.0);
  const double slides = std::atan(friction) * 180 / mjPI;
  reply["stable"] = leastDistance > 0;
  reply["ok"] = leastDistance > 0 && degrees >= wanted;
  reply["requiredTipDeg"] = number(wanted);
  reply["tipsAtDeg"] = number(degrees);
  reply["tipsOver"] = edge;
  reply["comInsideByM"] = number(leastDistance);
  if (std::isfinite(leastPush)) reply["pushAtComToTipN"] = number(std::max(0.0, leastPush));
  reply["slidesAtDeg"] = number(slides);
  if (slides < degrees) {
    assumptions.push_back("With this friction it slides on a slope of " + number(slides).dump() +
                          " degrees before it tips.");
  }
  reply["assumptions"] = assumptions;
  return reply;
}

}  // namespace mcp::engine
