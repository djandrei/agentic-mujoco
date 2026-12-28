// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>

#include "agentic/engine/CompileEngine.h"

namespace mcp::engine {

// Measures a mesh of a compiled model, in the units of that model: size,
// volume, whether it is closed, how much its convex hull adds.
json meshJson(const mjModel* m, int mesh);

// Measures a mesh file (.stl, .obj, .msh) by itself, in the units of the file,
// and guesses that unit.
json meshFileJson(const Project& project, const std::string& file);

// Quotes a text for use in an attribute with double quotes.
std::string xmlQuoted(const std::string& text);

}  // namespace mcp::engine
