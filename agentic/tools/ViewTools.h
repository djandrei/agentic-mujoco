// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/protocol/Registry.h"
#include "agentic/session/SessionManager.h"

namespace mcp {

// Pictures of models: camera_get, camera_set, view_options, view_capture.
void registerViewTools(ToolRegistry& tools, SessionManager& sessions);

}  // namespace mcp
