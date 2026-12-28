// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/Controllers.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/ModelInfo.h"
#include "agentic/tools/ToolArgs.h"

namespace mcp::engine {

namespace {

// A value over time: a number, or a table that is linear between its points and
// constant before and after them.
class Signal {
 public:
  Signal() = default;
  explicit Signal(double value) : times_{0}, values_{value} {}
  Signal(std::vector<double> times, std::vector<double> values, bool hold, bool repeat)
      : times_(std::move(times)), values_(std::move(values)), hold_(hold), repeat_(repeat) {
    if (times_.empty() || times_.size() != values_.size()) {
      throw ToolError("`times` and `values` need the same number of entries, at least one");
    }
    for (size_t i = 1; i < times_.size(); ++i) {
      if (times_[i] <= times_[i - 1]) throw ToolError("`times` must increase");
    }
    if (repeat_ && times_.size() < 2) throw ToolError("`repeat` needs at least two times");
  }

  double at(double t) const {
    size_t i = 0;
    t = locate(t, &i);
    if (i == 0 || i >= times_.size()) return i ? values_.back() : values_.front();
    if (hold_) return values_[i - 1];
    const double part = (t - times_[i - 1]) / (times_[i] - times_[i - 1]);
    return values_[i - 1] + part * (values_[i] - values_[i - 1]);
  }

  double slope(double t) const {
    size_t i = 0;
    locate(t, &i);
    if (hold_ || i == 0 || i >= times_.size()) return 0;
    return (values_[i] - values_[i - 1]) / (times_[i] - times_[i - 1]);
  }

  double min() const { return *std::min_element(values_.begin(), values_.end()); }
  double max() const { return *std::max_element(values_.begin(), values_.end()); }

 private:
  // The index of the first time after t, which is moved into one repetition.
  double locate(double t, size_t* index) const {
    if (repeat_ && t > times_.front()) {
      t = times_.front() + std::fmod(t - times_.front(), times_.back() - times_.front());
    }
    *index =
        static_cast<size_t>(std::upper_bound(times_.begin(), times_.end(), t) - times_.begin());
    return t;
  }

  std::vector<double> times_, values_;
  bool hold_ = false;
  bool repeat_ = false;
};

void requireOnly(const json& c, const std::set<std::string>& known) {
  for (const auto& [key, value] : c.items()) {
    if (known.contains(key) || key == "type" || key == "fromS" || key == "untilS") continue;
    std::string list;
    for (const auto& name : known) list += (list.empty() ? "" : ", ") + name;
    throw ToolError("unknown field '" + key + "'. This type takes: " + list);
  }
}

double numberField(const json& c, const char* key, std::optional<double> fallback = std::nullopt) {
  if (!c.contains(key)) {
    if (fallback) return *fallback;
    throw ToolError(std::string("`") + key + "` is missing");
  }
  if (!c[key].is_number()) throw ToolError(std::string("`") + key + "` must be a number");
  return c[key].get<double>();
}

std::vector<double> listField(const json& c, const char* key) {
  if (!c.contains(key) || !c[key].is_array() ||
      !std::all_of(c[key].begin(), c[key].end(), [](const json& v) { return v.is_number(); })) {
    throw ToolError(std::string("`") + key + "` must be a list of numbers");
  }
  return c[key].get<std::vector<double>>();
}

std::string textField(const json& c, const char* key) {
  if (!c.contains(key) || !c[key].is_string()) {
    throw ToolError(std::string("`") + key + "` must be a name");
  }
  return c[key].get<std::string>();
}

bool flagField(const json& c, const char* key, bool fallback) {
  if (!c.contains(key)) return fallback;
  if (!c[key].is_boolean()) throw ToolError(std::string("`") + key + "` must be true or false");
  return c[key].get<bool>();
}

// The index in ctrl of an actuator; "NAME[1]" selects a later control.
int controlIndex(const mjModel* m, std::string name) {
  int offset = 0;
  if (name.ends_with(']') && mj_name2id(m, mjOBJ_ACTUATOR, name.c_str()) < 0) {
    const size_t open = name.rfind('[');
    if (open != std::string::npos) {
      offset = std::atoi(name.c_str() + open + 1);
      name.erase(open);
    }
  }
  const int id = findId(m, mjOBJ_ACTUATOR, name);
  if (offset < 0 || offset >= m->actuator_ctrlnum[id]) {
    throw ToolError("actuator '" + name + "' has " + std::to_string(m->actuator_ctrlnum[id]) +
                    " control(s)");
  }
  return controlOf(m, id) + offset;
}

// What a table or constant asks for, against the range of the actuator.
void noteRange(const mjModel* m, int control, double low, double high, const std::string& name,
               std::vector<std::string>* notes) {
  if (!m->actuator_ctrllimited[control]) return;
  const mjtNum* range = m->actuator_ctrlrange + 2 * control;
  if (low >= range[0] - 1e-9 && high <= range[1] + 1e-9) return;
  notes->push_back("Actuator '" + name + "' is given up to " +
                   number(std::abs(low) > std::abs(high) ? low : high).dump() +
                   ", outside its control range " + numbers(range, 2).dump() +
                   "; MuJoCo cuts it off.");
}

class SignalController : public Controller {
 public:
  SignalController(const mjModel* m, const json& c, std::vector<std::string>* notes)
      : type_(c["type"].get<std::string>()), actuator_(textField(c, "actuator")) {
    control_ = controlIndex(m, actuator_);
    double low = 0, high = 0;
    if (type_ == "constant") {
      requireOnly(c, {"actuator", "value"});
      signal_ = Signal(numberField(c, "value"));
      low = high = signal_.at(0);
    } else if (type_ == "table") {
      requireOnly(c, {"actuator", "times", "values", "hold", "repeat"});
      signal_ = Signal(listField(c, "times"), listField(c, "values"), flagField(c, "hold", false),
                       flagField(c, "repeat", false));
      low = signal_.min();
      high = signal_.max();
    } else {
      requireOnly(c, {"actuator", "amplitude", "frequencyHz", "phaseRad", "offset"});
      amplitude_ = numberField(c, "amplitude");
      frequency_ = numberField(c, "frequencyHz");
      phase_ = numberField(c, "phaseRad", 0);
      offset_ = numberField(c, "offset", 0);
      low = offset_ - std::abs(amplitude_);
      high = offset_ + std::abs(amplitude_);
    }
    range_ = {low, high};
    noteRange(m, control_, low, high, actuator_, notes);
  }

  void apply(const mjModel*, mjData* d) override {
    const double t = d->time - from;
    d->ctrl[control_] = type_ == "sine"
                            ? offset_ + amplitude_ * std::sin(2 * mjPI * frequency_ * t + phase_)
                            : signal_.at(t);
  }

  json describe() const override {
    return json{{"type", type_},
                {"actuator", actuator_},
                {"min", number(range_.first)},
                {"max", number(range_.second)}};
  }

 private:
  std::string type_, actuator_;
  int control_ = 0;
  Signal signal_;
  double amplitude_ = 0, frequency_ = 0, phase_ = 0, offset_ = 0;
  std::pair<double, double> range_;
};

// Moves a joint to a target. A position servo gets the target as it is; for a
// motor, the force of a spring and damper is computed here.
class PositionController : public Controller {
 public:
  PositionController(const mjModel* m, mjData* d, const json& c, std::vector<std::string>* notes) {
    requireOnly(c, {"joint", "actuator", "target", "times", "values", "hold", "repeat", "kp", "kd",
                    "gravityCompensation"});
    joint_ = textField(c, "joint");
    const int joint = findId(m, mjOBJ_JOINT, joint_);
    if (m->jnt_type[joint] != mjJNT_HINGE && m->jnt_type[joint] != mjJNT_SLIDE) {
      throw ToolError("joint '" + joint_ + "' is a " + jointTypeName(m->jnt_type[joint]) +
                      " joint; only hinges and slides have a position target");
    }
    position_ = m->jnt_qposadr[joint];
    dof_ = m->jnt_dofadr[joint];

    std::vector<int> drivers;
    for (int i = 0; i < m->nactuator; ++i) {
      if (m->actuator_trntype[i] == mjTRN_JOINT && m->actuator_trnid[2 * i] == joint) {
        drivers.push_back(i);
      }
    }
    int actuator = -1;
    if (c.contains("actuator")) {
      actuator = findId(m, mjOBJ_ACTUATOR, textField(c, "actuator"));
      if (std::find(drivers.begin(), drivers.end(), actuator) == drivers.end()) {
        throw ToolError("actuator '" + nameOf(m, mjOBJ_ACTUATOR, actuator) +
                        "' does not drive joint '" + joint_ + "'");
      }
    } else if (drivers.size() == 1) {
      actuator = drivers[0];
    } else {
      throw ToolError(
          "joint '" + joint_ + "' has " + std::to_string(drivers.size()) + " actuators" +
          (drivers.empty() ? "; add one to the model, such as <motor joint=\"" + joint_ + "\"/>"
                           : "; name one with `actuator`"));
    }
    actuator_ = nameOf(m, mjOBJ_ACTUATOR, actuator);
    control_ = controlOf(m, actuator);

    if (c.contains("target") == c.contains("times")) {
      throw ToolError("give either `target` or `times` with `values`");
    }
    target_ = c.contains("target")
                  ? Signal(numberField(c, "target"))
                  : Signal(listField(c, "times"), listField(c, "values"),
                           flagField(c, "hold", false), flagField(c, "repeat", false));
    if (m->jnt_limited[joint]) {
      const mjtNum* range = m->jnt_range + 2 * joint;
      if (target_.min() < range[0] - 1e-9 || target_.max() > range[1] + 1e-9) {
        notes->push_back("The target of joint '" + joint_ + "' leaves its range " +
                         numbers(range, 2).dump() + ".");
      }
    }

    servo_ = isPositionServo(m, actuator);
    const double gear = m->actuator_gear[6 * outputOf(m, actuator)];
    if (gear == 0) throw ToolError("actuator '" + actuator_ + "' has a gear of 0");
    if (servo_) {
      if (c.contains("kp") || c.contains("kd") || c.contains("gravityCompensation")) {
        throw ToolError("actuator '" + actuator_ +
                        "' is a position servo with gains of its own; change its kp and kv in the "
                        "model instead of giving kp, kd or gravityCompensation");
      }
      scale_ = gear;  // the servo compares gear * position with the control
      noteRange(m, control_, std::min(gear * target_.min(), gear * target_.max()),
                std::max(gear * target_.min(), gear * target_.max()), actuator_, notes);
      return;
    }
    if (!isDirect(m, actuator) || m->actuator_biastype[actuator] != mjBIAS_NONE) {
      throw ToolError("actuator '" + actuator_ +
                      "' is neither a motor nor a position servo, so a position target does not "
                      "work with it");
    }
    scale_ = 1 / (gear * m->actuator_gainprm[mjNGAIN * actuator]);
    // default gains: 2 Hz and critically damped, for the inertia in the start pose
    std::vector<mjtNum> unit(m->nv, 0), response(m->nv, 0);
    unit[dof_] = 1;
    mj_solveM(m, d, response.data(), unit.data(), 1);
    const double inertia = 1 / std::max<double>(response[dof_], 1e-12);
    const double pace = 2 * mjPI * 2;
    kp_ = numberField(c, "kp", inertia * pace * pace);
    kd_ = numberField(c, "kd", 2 * std::sqrt(std::max(0.0, kp_) * inertia));
    compensate_ = flagField(c, "gravityCompensation", true);
    if (kp_ < 0 || kd_ < 0) throw ToolError("`kp` and `kd` must not be negative");
    if (kd_ * m->opt.timestep > 2 * inertia) {
      notes->push_back("The kd of joint '" + joint_ +
                       "' is too large for the time step and will make it shake; use at most " +
                       number(inertia / m->opt.timestep).dump() + ".");
    }
  }

  void apply(const mjModel*, mjData* d) override {
    const double t = d->time - from;
    if (servo_) {
      d->ctrl[control_] = scale_ * target_.at(t);
      return;
    }
    double force =
        kp_ * (target_.at(t) - d->qpos[position_]) + kd_ * (target_.slope(t) - d->qvel[dof_]);
    if (compensate_) force += d->qfrc_bias[dof_] - d->qfrc_passive[dof_];
    d->ctrl[control_] = scale_ * force;
  }

  json describe() const override {
    json j{{"type", "position"}, {"joint", joint_}, {"actuator", actuator_}};
    if (servo_) {
      j["servo"] = true;
    } else {
      j["kp"] = number(kp_);
      j["kd"] = number(kd_);
      j["gravityCompensation"] = compensate_;
    }
    return j;
  }

 private:
  std::string joint_, actuator_;
  int position_ = 0, dof_ = 0, control_ = 0;
  Signal target_;
  bool servo_ = false, compensate_ = true;
  double scale_ = 1, kp_ = 0, kd_ = 0;
};

// control = u0 - K * (state - state0), where the state is every joint's
// position and velocity, in the order of MuJoCo's degrees of freedom.
class StateFeedback : public Controller {
 public:
  StateFeedback(const mjModel* m, const json& c) : difference_(m->nv) {
    requireOnly(c, {"actuators", "qpos", "control", "gain", "about"});
    if (!c.contains("actuators") || !c["actuators"].is_array()) {
      throw ToolError("`actuators` must be a list of names");
    }
    for (const auto& name : c["actuators"]) {
      if (!name.is_string()) throw ToolError("`actuators` must be a list of names");
      names_.push_back(name.get<std::string>());
      controls_.push_back(controlIndex(m, names_.back()));
    }
    qpos_ = listField(c, "qpos");
    control_ = listField(c, "control");
    if (static_cast<int>(qpos_.size()) != m->nq || control_.size() != controls_.size()) {
      throw ToolError(
          "`qpos` or `control` has the wrong size: the model has changed since this "
          "controller was made. Run controller_balance again");
    }
    if (!c.contains("gain") || !c["gain"].is_array() || c["gain"].size() != controls_.size()) {
      throw ToolError("`gain` needs one row for each actuator");
    }
    for (const auto& row : c["gain"]) {
      json holder{{"gain", row}};
      gain_.push_back(listField(holder, "gain"));
      if (static_cast<int>(gain_.back().size()) != 2 * m->nv) {
        throw ToolError("each row of `gain` needs " + std::to_string(2 * m->nv) +
                        " numbers: the model has changed since this controller was made");
      }
    }
    qpos0_.assign(qpos_.begin(), qpos_.end());
  }

  void apply(const mjModel* m, mjData* d) override {
    mj_differentiatePos(m, difference_.data(), 1, qpos0_.data(), d->qpos);
    for (size_t i = 0; i < controls_.size(); ++i) {
      double u = control_[i];
      for (int k = 0; k < m->nv; ++k) {
        u -= gain_[i][k] * difference_[k] + gain_[i][m->nv + k] * d->qvel[k];
      }
      d->ctrl[controls_[i]] = u;
    }
  }

  json describe() const override { return json{{"type", "stateFeedback"}, {"actuators", names_}}; }

 private:
  std::vector<std::string> names_;
  std::vector<int> controls_;
  std::vector<double> qpos_, control_;
  std::vector<mjtNum> qpos0_, difference_;
  std::vector<std::vector<double>> gain_;
};

}  // namespace

bool isDirect(const mjModel* m, int actuator) {
  return m->actuator_dyntype[actuator] == mjDYN_NONE &&
         m->actuator_gaintype[actuator] == mjGAIN_FIXED && m->actuator_ctrlnum[actuator] == 1 &&
         m->actuator_outnum[actuator] == 1 && m->actuator_gainprm[mjNGAIN * actuator] != 0;
}

bool isPositionServo(const mjModel* m, int actuator) {
  const mjtNum gain = m->actuator_gainprm[mjNGAIN * actuator];
  return m->actuator_gaintype[actuator] == mjGAIN_FIXED &&
         m->actuator_biastype[actuator] == mjBIAS_AFFINE && m->actuator_ctrlnum[actuator] == 1 &&
         gain > 0 && std::abs(m->actuator_biasprm[mjNBIAS * actuator + 1] + gain) < 1e-9 * gain;
}

ControllerSet::ControllerSet(const mjModel* m, mjData* d, const json& controllers) {
  if (!controllers.is_array()) throw ToolError("Controllers must be a JSON list");
  std::set<std::string> driven;
  for (size_t i = 0; i < controllers.size(); ++i) {
    const json& c = controllers[i];
    try {
      if (!c.is_object()) throw ToolError("must be a JSON object");
      const std::string type = textField(c, "type");
      std::unique_ptr<Controller> made;
      if (type == "constant" || type == "table" || type == "sine") {
        made = std::make_unique<SignalController>(m, c, &notes_);
      } else if (type == "position") {
        made = std::make_unique<PositionController>(m, d, c, &notes_);
      } else if (type == "stateFeedback") {
        made = std::make_unique<StateFeedback>(m, c);
      } else {
        throw ToolError("unknown type '" + type +
                        "'. There are: constant, table, sine, position, stateFeedback");
      }
      made->from = numberField(c, "fromS", 0);
      made->until = numberField(c, "untilS", mjMAXVAL);
      if (made->until <= made->from) throw ToolError("`untilS` must be after `fromS`");
      const json about = made->describe();
      const json names =
          about.contains("actuators") ? about["actuators"] : json::array({about["actuator"]});
      for (const std::string name : names) {
        if (!driven.insert(name).second && made->from == 0 && made->until == mjMAXVAL) {
          notes_.push_back("Actuator '" + name + "' has several controllers; the last one counts.");
        }
      }
      controllers_.push_back(std::move(made));
    } catch (const ToolError& e) {
      throw ToolError("Controller " + std::to_string(i + 1) + ": " + e.what());
    }
  }
  initial_.assign(d->ctrl, d->ctrl + m->nu);
}

void ControllerSet::apply(const mjModel* m, mjData* d) {
  std::copy(initial_.begin(), initial_.end(), d->ctrl);
  for (const auto& controller : controllers_) {
    if (d->time >= controller->from && d->time < controller->until) controller->apply(m, d);
  }
}

json ControllerSet::describe() const {
  json list = json::array();
  for (const auto& controller : controllers_) list.push_back(controller->describe());
  return list;
}

json controllersSchema() {
  return args::list(
      json{{"type", "object"},
           {"properties", {{"type", {{"type", "string"}}}}},
           {"required", {"type"}}},
      "What drives the actuators; controls that none of them sets keep their start value (0, or "
      "from the keyframe). Types: "
      "{type:\"constant\", actuator, value}; "
      "{type:\"table\", actuator, times, values, hold?, repeat?} (linear between the points, or "
      "hold the last); "
      "{type:\"sine\", actuator, amplitude, frequencyHz, phaseRad?, offset?}; "
      "{type:\"position\", joint, target | times+values, actuator?, kp?, kd?, "
      "gravityCompensation?} moves a joint to an angle (rad) or distance (m) with a motor or a "
      "position servo; without kp and kd it chooses gains; "
      "{type:\"stateFeedback\", ...} as returned by controller_balance. "
      "Each takes fromS and untilS; times in a controller count from its fromS.");
}

}  // namespace mcp::engine
