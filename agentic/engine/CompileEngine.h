// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "agentic/engine/EngineGuard.h"
#include "agentic/engine/ProjectFiles.h"
#include "agentic/session/MessageLog.h"
#include "agentic/session/Project.h"

namespace mcp::engine {

struct SpecDeleter {
  void operator()(mjSpec* spec) const { mj_deleteSpec(spec); }
};
struct ModelDeleter {
  void operator()(mjModel* model) const { mj_deleteModel(model); }
};
struct DataDeleter {
  void operator()(mjData* data) const { deleteData(data); }
};
using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;
using DataPtr = std::unique_ptr<mjData, DataDeleter>;

// New data for the model, at its initial state. Throws ToolError.
DataPtr makeData(const mjModel* model);

using Sources = std::map<std::string, std::unique_ptr<XmlSource>>;

// A model compiled from files, or the reasons why it did not compile.
struct Compiled {
  std::string file;  // relative to the project
  SpecPtr spec;
  ModelPtr model;                    // null when compiling failed
  std::vector<LogMessage> messages;  // errors and compiler warnings
  std::vector<UsedFile> used;        // every file that was read
  Sources sources;                   // the XML files among them

  bool ok() const { return model != nullptr; }
  // The first error as a ToolError that carries all messages.
  ToolError error() const;
  // Whether a file that was read has changed since.
  bool isStale(const Project& project) const;
};

// Compiles `file` (.xml or .urdf). Problems of the model are returned as
// messages; only a missing file and engine failures throw.
Compiled compileModel(const Project& project, const std::string& file, Overlay overlay = {});

// Turns MuJoCo's error text into a message with file, line and element.
LogMessage locateError(const std::string& text, const std::string& mainFile,
                       const Sources& sources);

}  // namespace mcp::engine
