// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/protocol/Registry.h"
#include "agentic/session/SessionManager.h"

namespace mcp {

// Compiling and describing models: model_check, model_tree, model_element,
// geometry_info.
void registerModelTools(ToolRegistry& tools, SessionManager& sessions);

}  // namespace mcp
