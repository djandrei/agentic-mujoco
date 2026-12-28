// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/protocol/Registry.h"
#include "agentic/session/SessionManager.h"

namespace mcp {

// Changing, importing and exporting models: model_set, mesh_info, urdf_import,
// export.
void registerEditTools(ToolRegistry& tools, SessionManager& sessions);

}  // namespace mcp
