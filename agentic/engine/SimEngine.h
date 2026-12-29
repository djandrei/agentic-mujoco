// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "agentic/engine/CompileEngine.h"
#include "agentic/engine/Controllers.h"

namespace mcp::engine {

// A force on a body during part of a run, at its centre of mass, along the
// world axes. With a frequency it swings back and forth.
struct Push {
  int body = 0;
  double force[3] = {0, 0, 0};
  double torque[3] = {0, 0, 0};
  double at = 0;
  double duration = 0;
  double frequency = 0;
};

struct Run;

struct RunOptions {
  double duration = 1;               // simulated seconds
  double sampleHz = 100;             // how often the state is kept
  double timestep = 0;               // 0: as in the model
  double wallSeconds = 120;          // real time after which the run is cut off
  json pose;                         // start pose, see setPose()
  json velocity;                     // {joint: value or list}
  std::shared_ptr<const Run> after;  // start where this run ended, instead of at the pose
  json controllers = json::array();
  json pushes = json::array();
};

enum class RunEnd { kDuration, kUnstable, kTimeout, kCancelled };

// A finished run: the states over time, from which everything else can be
// computed again.
struct Run {
  std::shared_ptr<const Compiled> compiled;
  ModelPtr own;  // the model with the settings of the run
  std::vector<double> times;
  std::vector<mjtNum> states;  // times.size() states of stateSize numbers
  int stateSize = 0;
  RunEnd end = RunEnd::kDuration;
  json summary;

  size_t samples() const { return times.size(); }
  const mjModel* model() const { return own.get(); }
  // The index of the sample nearest to t.
  size_t nearest(double t) const;
  // Puts a sample into data and computes everything that depends on it.
  void restore(mjData* d, size_t sample) const;
};

// Called about every 30 ms of real time, so that a viewer can keep up.
using RunObserver = std::function<void(const Run& run, const mjData* data)>;

// Simulates. Throws ToolError for wrong options; an unstable, cancelled or cut
// off run is a result, and keeps what was simulated until then.
std::shared_ptr<const Run> simulate(std::shared_ptr<const Compiled> compiled,
                                    const RunOptions& options, const RunObserver& observer = {});

// Limits of one run.
constexpr int kMostSteps = 20'000'000;
constexpr size_t kMostStateBytes = 256u << 20;

json pushesSchema();
void setVelocity(const mjModel* m, mjData* d, const json& velocity);
// Joint positions and speeds, body poses and contacts of the current state.
json stateJson(const mjModel* m, const mjData* d, const std::vector<int>& bodies, int maxJoints);

}  // namespace mcp::engine
