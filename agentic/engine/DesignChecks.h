// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "agentic/engine/SimEngine.h"

// Answers to common design questions, each with the assumptions it rests on.
// All throw ToolError for questions that make no sense for the model.
namespace mcp::engine {

// The torque or force each joint needs, by inverse dynamics: to hold a pose, to
// hold any pose within the limits, or to follow a motion. `a` holds the
// arguments of check_torque.
json checkTorque(const mjModel* m, const json& a);

// The positions that a site or body can reach within the joint limits.
json checkReach(const mjModel* m, const json& a);

// The smallest distance between two groups of parts: in the pose of `d`, over
// joint ranges, or over a run when `run` is given.
json checkClearance(const mjModel* m, mjData* d, const Run* run, const json& a);

// Whether a body that stands in the pose of `d` tips over, and how far it is
// from that.
json checkStability(const mjModel* m, mjData* d, const json& a);

}  // namespace mcp::engine
