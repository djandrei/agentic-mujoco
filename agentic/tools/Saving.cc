// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/Saving.h"

#include <string>

namespace mcp {

void refuseReplacing(EngineSession& session, const std::string& path, bool replace) {
  if (!replace && session.files().currentVersion(path)) {
    throw ToolError("'" + path + "' exists; pass replace: true to overwrite it");
  }
}

std::string csvText(const std::string& text) {
  if (text.find_first_of(",\"\n") == std::string::npos) return text;
  std::string quoted = "\"";
  for (char c : text) quoted += c == '"' ? "\"\"" : std::string(1, c);
  return quoted + "\"";
}

}  // namespace mcp
