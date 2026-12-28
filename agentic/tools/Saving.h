// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>

#include "agentic/protocol/Registry.h"
#include "agentic/session/EngineSession.h"
#include "agentic/view/CaptureEngine.h"

// Files that tools other than file_write create in the project.
namespace mcp {

// Throws ToolError when the file is there and `replace` is false.
void refuseReplacing(EngineSession& session, const std::string& path, bool replace);
// A field of a CSV file, quoted when needed.
std::string csvText(const std::string& text);

// Adds the arguments `path` and `replace` to the properties of a tool that
// makes a picture.
json withPicturePath(json properties);
// The reply with the picture, which is also saved when the arguments have a
// `path`. Throws ToolError when that is not possible.
ToolResult pictureResult(EngineSession& session, const json& arguments, json reply,
                         const Image& image);

}  // namespace mcp
