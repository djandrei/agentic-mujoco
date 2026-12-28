// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <functional>
#include <string>
#include <vector>

#include "agentic/engine/SimEngine.h"

namespace mcp::engine {

// A number that can be read from every moment of a run, by name:
//
//   joint:elbow.position        also velocity, acceleration, force
//   actuator:lift.force         also control, velocity, power
//   sensor:grip                 all numbers of a sensor, or sensor:grip[2]
//   body:cup.z                  also x, y, speed, tilt, contactForce
//   site:tip.x                  also y, z
//   tendon:rope.length          also velocity
//   equality:loop.error         how far a constraint is violated
//   energy.total                also kinetic, potential
//   contacts.count              also contacts.maxForce
struct SignalReader {
  std::string name;
  std::string unit;
  std::function<double(const mjModel*, const mjData*)> read;
};

// Throws ToolError that says what there is. An empty list gives the positions
// of the first joints.
std::vector<SignalReader> parseSignals(const mjModel* m, const json& names);

struct SignalTable {
  std::vector<double> times;
  std::vector<std::vector<double>> values;  // one list for each signal
};
SignalTable readSignals(const Run& run, const std::vector<SignalReader>& signals, double from,
                        double to);
// Lowest, highest, mean and last value.
json statistics(const SignalReader& signal, const SignalTable& table, size_t index);
// When the signal passes through `value`, by linear interpolation: the first
// `most` times in each direction, how many there are, and the mean period.
json crossings(const SignalTable& table, size_t index, double value, size_t most);

json signalsSchema(const std::string& description);

}  // namespace mcp::engine
