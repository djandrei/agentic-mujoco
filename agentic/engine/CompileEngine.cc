// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/CompileEngine.h"

#include <algorithm>
#include <regex>
#include <string>
#include <utility>
#include <vector>

namespace mcp::engine {

namespace {

std::string trimmed(std::string text) {
  while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.pop_back();
  return text;
}

void replaceAll(std::string& text, const std::string& from, const std::string& to) {
  for (size_t at = text.find(from); at != std::string::npos; at = text.find(from, at + to.size())) {
    text.replace(at, from.size(), to);
  }
}

std::string describeElement(const XmlElement& element) {
  const std::string name = element.value("name");
  return name.empty() ? element.tag : element.tag + " '" + name + "'";
}

}  // namespace

DataPtr makeData(const mjModel* model) {
  mjData* data = nullptr;
  guarded("allocating the simulation state", [&] { data = mj_makeData(model); });
  if (!data) throw ToolError("Not enough memory for the simulation state");
  return DataPtr(data);
}

ToolError Compiled::error() const {
  json list = json::array();
  std::string text = "'" + file + "' does not compile";
  for (const auto& message : messages) {
    if (message.severity != "error") continue;
    if (list.empty()) {
      text += ": " + message.text;
      if (!message.file.empty()) text += " (" + message.file;
      if (message.line) text += ":" + std::to_string(message.line);
      if (!message.file.empty()) text += ")";
    }
    list.push_back(message.toJson());
  }
  return ToolError(text, json{{"errors", list}});
}

bool Compiled::isStale(const Project& project) const {
  return std::any_of(used.begin(), used.end(), [&](const UsedFile& file) {
    return ProjectFiles::stampOf(project.root() / file.path) != file.stamp;
  });
}

LogMessage locateError(const std::string& text, const std::string& mainFile,
                       const Sources& sources) {
  // Two forms end MuJoCo's errors:
  //   Element 'joint', line 7
  //   Element name 'elbow', id 3, line 10
  static const std::regex kPlace(
      R"re(\s*Element (name )?'([^']*)'(?:, id -?\d+)?(?:, line (-?\d+))?\s*$)re");
  LogMessage message;
  message.severity = "error";
  message.source = "model";
  message.text = trimmed(text);

  std::smatch place;
  if (!std::regex_search(message.text, place, kPlace)) return message;
  const bool isName = place[1].matched;
  const std::string word = place[2];
  const int line = place[3].matched ? std::atoi(place[3].str().c_str()) : 0;
  std::string body = place.prefix();
  for (const char* prefix : {"XML Error: ", "Error: "}) {
    if (body.starts_with(prefix)) body.erase(0, std::string(prefix).size());
  }
  message.text = trimmed(body);
  if (!word.empty()) message.element = isName ? "'" + word + "'" : word;

  // MuJoCo gives lines for the main file only: elements of included files have
  // line 0. Those are searched for by what the message says about them.
  if (line > 0) {
    message.file = mainFile;
    message.line = line;
  }
  struct Match {
    const std::string* file;
    const XmlElement* element;
  };
  std::vector<Match> matches;
  for (const auto& [file, source] : sources) {
    if ((line > 0) != (file == mainFile)) continue;
    for (const auto& element : source->elements()) {
      if (line > 0 && element.line != line) continue;
      if (isName ? element.value("name") != word : element.tag != word) continue;
      // "unrecognized attribute: 'sise'" and "mesh geom 'q' must have ..."
      if (!isName && message.text.find("attribute") != std::string::npos && line == 0 &&
          std::none_of(element.attributes.begin(), element.attributes.end(), [&](const auto& a) {
            return message.text.find("'" + a.name + "'") != std::string::npos;
          })) {
        continue;
      }
      matches.push_back({&file, &element});
    }
  }
  if (matches.size() > 1 && isName) {
    // a joint and a geom may share a name; prefer the kind the message mentions
    auto mentioned = matches;
    std::erase_if(mentioned, [&](const Match& match) {
      return message.text.find(match.element->tag) == std::string::npos;
    });
    if (!mentioned.empty()) matches = mentioned;
  }
  if (matches.size() == 1) {
    message.file = *matches[0].file;
    message.line = matches[0].element->line;
    message.element = describeElement(*matches[0].element);
  } else if (line <= 0 && matches.size() > 1) {
    message.text += ". Possible places: ";
    for (size_t i = 0; i < matches.size() && i < 5; ++i) {
      message.text +=
          (i ? ", " : "") + *matches[i].file + ":" + std::to_string(matches[i].element->line);
    }
    if (matches.size() > 5) message.text += ", ...";
  }
  return message;
}

Compiled compileModel(const Project& project, const std::string& file, Overlay overlay) {
  Compiled result;
  std::filesystem::path path;
  try {
    path = project.resolve(file);
  } catch (const std::invalid_argument& e) {
    throw ToolError(e.what());
  }
  result.file = project.relative(path);
  if (!overlay.contains(result.file) && !std::filesystem::is_regular_file(path)) {
    throw ToolError("Model file '" + result.file + "' does not exist");
  }

  ProjectFiles files(project, std::move(overlay));
  char error[2000] = "";
  mjSpec* spec = nullptr;
  mjModel* model = nullptr;
  const char* name = path.c_str();
  std::string failure;
  try {
    guarded("reading the model",
            [&] { spec = mj_parseXML(name, files.vfs(), error, sizeof(error)); });
    result.spec.reset(spec);
    if (spec) {
      // A texture "by reference" would be read later, outside of `files`.
      for (mjsElement* e = mjs_firstElement(spec, mjOBJ_TEXTURE); e; e = mjs_nextElement(spec, e)) {
        mjsTexture* texture = mjs_asTexture(e);
        if (texture->embed == mjEMBED_FALSE) texture->embed = mjEMBED_AUTO;
      }
      guarded("compiling the model", [&] { model = mj_compile(spec, files.vfs()); });
      result.model.reset(model);
      if (!model) failure = mjs_getError(spec);
    } else {
      failure = error;
    }
  } catch (const ToolError& e) {
    static_cast<void>(result.spec.release());  // damaged: deleting it is not safe
    failure = e.what();
  }

  result.used = files.used();
  if (!model) {
    // what went wrong while files were opened says more than what MuJoCo makes of it
    for (const auto& problem : files.problems()) {
      LogMessage message;
      message.severity = "error";
      message.source = "model";
      message.text = problem.text;
      message.file = problem.file;
      message.line = problem.line;
      result.messages.push_back(message);
    }
    if (result.messages.empty()) {
      result.messages.push_back(
          locateError(failure.empty() ? "unknown error" : failure, result.file, files.sources()));
    }
  }
  if (result.spec) {
    for (int i = 0; i < mjs_numWarnings(spec); ++i) {
      LogMessage message;
      message.severity = "warning";
      message.source = "model";
      message.text = trimmed(mjs_getWarning(spec, i));
      result.messages.push_back(message);
    }
  }
  const std::string root = project.root().string() + "/";
  for (auto& message : result.messages) {
    replaceAll(message.text, root, "");
    if (message.file.empty()) message.file = result.file;
  }
  result.sources = files.takeSources();
  return result;
}

}  // namespace mcp::engine
