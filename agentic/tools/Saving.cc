// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/Saving.h"

#include <filesystem>
#include <stdexcept>
#include <string>
#include <utility>

#include "agentic/tools/ToolArgs.h"
#include "agentic/view/Base64.h"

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

json withPicturePath(json properties) {
  properties["path"] = args::text("Also save the picture to this .png file in the project.");
  properties["replace"] = args::flag("Overwrite the file if it exists.");
  return properties;
}

ToolResult pictureResult(EngineSession& session, const json& a, json reply, const Image& image) {
  const std::string png = image.png();
  if (a.contains("path")) {
    std::filesystem::path path;
    try {
      path = session.project().resolve(a["path"].get<std::string>());
    } catch (const std::invalid_argument& e) {
      throw ToolError(e.what());
    }
    const std::string relative = session.project().relative(path);
    if (path.extension() != ".png") {
      throw ToolError("'" + relative + "' must end in .png, the format of the picture");
    }
    refuseReplacing(session, relative, a.value("replace", false));
    FileStore::writeAtomically(path, png);
    session.filesChanged("exported", relative, "picture");
    reply["path"] = relative;
  }
  ToolResult result = ToolResult::data(std::move(reply));
  result.content.insert(result.content.begin(), imageContent(base64Encode(png), "image/png"));
  return result;
}

}  // namespace mcp
