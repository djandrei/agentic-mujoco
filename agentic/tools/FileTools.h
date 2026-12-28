// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/protocol/Registry.h"
#include "agentic/session/SessionManager.h"

namespace mcp {

// file_list, file_read, file_write, file_rename, file_delete.
void registerFileTools(ToolRegistry& tools, SessionManager& sessions);

}  // namespace mcp
