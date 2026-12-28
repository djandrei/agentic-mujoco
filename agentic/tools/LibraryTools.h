// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/protocol/Registry.h"
#include "agentic/session/SessionManager.h"

namespace mcp {

// library_catalog, library_install, library_installed, library_remove,
// library_files.
void registerLibraryTools(ToolRegistry& tools, SessionManager& sessions);

}  // namespace mcp
