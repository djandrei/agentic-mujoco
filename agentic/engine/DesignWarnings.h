// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>
#include <vector>

#include "agentic/engine/CompileEngine.h"
#include "agentic/session/MessageLog.h"

namespace mcp::engine {

// Likely mistakes in a model that compiles. MuJoCo accepts all of these. Every
// warning has a code, so that an agent can leave out the ones it means:
//
//   mass-implausible     a moving body lighter than 0.1 g or heavier than 1 t
//   inertia-implausible  an inertia that no body of this size and mass can have
//   overlap-at-start     parts that intersect in the initial pose
//   joint-no-limit       a slide, or a position-controlled hinge, without range
//   joint-no-damping     a driven joint with nothing that takes energy out
//   mesh-units           a mesh that is probably in millimetres
//   mesh-mass            a hollow part weighed as if it were nearly solid
//   motor-too-weak       an actuator that cannot hold its own arm up
//   keyframe-degrees     a keyframe that seems to give a hinge in degrees
const std::vector<std::string>& designWarningCodes();
std::vector<LogMessage> designWarnings(const Compiled& compiled);

}  // namespace mcp::engine
