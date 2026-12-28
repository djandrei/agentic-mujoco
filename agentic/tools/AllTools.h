// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/protocol/Registry.h"
#include "agentic/session/SessionManager.h"

namespace mcp {

// Registers every tool, resource and prompt, as both launch modes do.
void registerAllTools(ToolRegistry& tools, ResourceRegistry& resources, PromptRegistry& prompts,
                      SessionManager& sessions);

}  // namespace mcp
