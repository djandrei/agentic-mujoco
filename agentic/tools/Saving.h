// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>

#include "agentic/session/EngineSession.h"

// Files that tools other than file_write create in the project.
namespace mcp {

// Throws ToolError when the file is there and `replace` is false.
void refuseReplacing(EngineSession& session, const std::string& path, bool replace);
// A field of a CSV file, quoted when needed.
std::string csvText(const std::string& text);

}  // namespace mcp
