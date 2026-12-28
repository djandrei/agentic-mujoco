// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>

#include "agentic/protocol/Registry.h"
#include "agentic/session/SessionManager.h"

namespace mcp {

// What the server tells every client about itself.
std::string serverInstructions();

// True with AGENTIC_TEST_HOOKS=1, which adds tools for the end-to-end tests.
bool testHooksEnabled();

// Versions, status, projects, messages and changes.
void registerCoreTools(ToolRegistry& tools, SessionManager& sessions);

}  // namespace mcp
