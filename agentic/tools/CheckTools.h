// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/protocol/Registry.h"
#include "agentic/session/SessionManager.h"

namespace mcp {

// check_torque, check_reach, check_clearance, check_stability, design_sweep.
void registerCheckTools(ToolRegistry& tools, SessionManager& sessions);

}  // namespace mcp
