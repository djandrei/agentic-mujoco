// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>

#include "agentic/engine/CompileEngine.h"

namespace mcp::engine {

struct BalanceOptions {
  json pose;
  std::vector<std::string> actuators;  // empty: all
  double stiffness = 1;                // above 1: faster, with more force
};

// Computes a stateFeedback controller that keeps the model at a pose: a linear
// quadratic regulator for the model linearised there. Throws ToolError when the
// actuators cannot hold the pose, or cannot stop it from falling.
json balance(const Compiled& compiled, const BalanceOptions& options);

}  // namespace mcp::engine
