// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>
#include <vector>

#include "agentic/engine/CompileEngine.h"

namespace mcp::engine {

struct UrdfResult {
  std::string mjcf;
  std::vector<std::string> notes;  // what was left out or changed
  Compiled compiled;               // of `mjcf`
};

// Converts a URDF file to MJCF text that is meant to be saved as `output`
// (relative to the project). The URDF file is not changed.
UrdfResult importUrdf(const Project& project, const std::string& file, const std::string& output,
                      bool floatingBase);

// The model as MuJoCo writes it: includes merged, defaults and replicas
// resolved. `output` is where it will be saved, so that its paths fit. Throws
// ToolError when the text does not compile to an equal model.
std::string flattened(const Project& project, const Compiled& compiled, const std::string& output);

}  // namespace mcp::engine
