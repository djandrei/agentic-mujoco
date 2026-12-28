// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

// Controllers are data, not code: a list of JSON objects, each of which drives
// one or more actuators.
//
//   {"type": "constant", "actuator": "lift", "value": 2}
//   {"type": "table", "actuator": "lift", "times": [0, 1], "values": [0, 2]}
//   {"type": "sine", "actuator": "lift", "amplitude": 1, "frequencyHz": 0.5}
//   {"type": "position", "joint": "elbow", "target": 1.2}
//   {"type": "stateFeedback", ...}           made by controller_balance
//
// Every type takes "fromS" and "untilS"; outside that time the actuator gets
// what the other controllers give it, or 0.
namespace mcp::engine {

using nlohmann::json;

class Controller {
 public:
  virtual ~Controller() = default;
  // Writes data->ctrl for the current qpos, qvel and time. May use values that
  // were computed in the last step.
  virtual void apply(const mjModel* m, mjData* d) = 0;
  // What was made of the JSON: actuators, gains, ranges.
  virtual json describe() const = 0;

  double from = 0;
  double until = mjMAXVAL;
};

class ControllerSet {
 public:
  // Throws ToolError that names the controller and the field. `d` holds the
  // start pose; it is used to choose gains.
  ControllerSet(const mjModel* m, mjData* d, const json& controllers);

  void apply(const mjModel* m, mjData* d);
  json describe() const;
  // Doubtful things that are not errors.
  const std::vector<std::string>& notes() const { return notes_; }
  bool empty() const { return controllers_.empty(); }

 private:
  std::vector<std::unique_ptr<Controller>> controllers_;
  std::vector<mjtNum> initial_;  // controls that no controller sets
  std::vector<std::string> notes_;
};

json controllersSchema();

// Actuators may have several controls and force outputs; most have one each.
inline int controlOf(const mjModel* m, int actuator) { return m->actuator_ctrladr[actuator]; }
inline int outputOf(const mjModel* m, int actuator) { return m->actuator_outadr[actuator]; }

// The actuator's force is gain * control + bias, with a constant gain and no
// state of its own.
bool isDirect(const mjModel* m, int actuator);
// A position servo: its control is the wanted position.
bool isPositionServo(const mjModel* m, int actuator);

}  // namespace mcp::engine
