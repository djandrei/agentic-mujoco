// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "agentic/engine/CompileEngine.h"

// Facts about compiled models, in SI units and radians.
namespace mcp::engine {

using nlohmann::json;

// The name of an object, or "#<id>" when it has none. Both forms are accepted
// wherever a tool takes a name.
std::string nameOf(const mjModel* m, int type, int id);
// "geom 'foot'", or "geom #4 of body 'leg'".
std::string describe(const mjModel* m, int type, int id);
// Throws ToolError listing the names there are when nothing matches.
int findId(const mjModel* m, int type, const std::string& name);
// The mjtObj of "body", "joint", ... Throws ToolError.
int objectType(const std::string& name);
const std::vector<std::string>& objectTypeNames();
const char* geomTypeName(int type);
const char* jointTypeName(int type);

// Rounded to 6 significant digits: enough for design work, short to read.
// Values that JSON cannot hold become null.
json number(double value);
json numbers(const mjtNum* values, int count);

// A pose to start from: {"key": keyframe name} and/or {"joints": {name: value}}.
// Hinges take radians, slides metres, balls a quaternion, free joints a
// position and a quaternion. Empty: the model's initial pose. Leaves data with
// kinematics and contacts computed.
void setPose(const mjModel* m, mjData* d, const json& pose);
json poseSchema(const std::string& description);

// The axis-aligned bounds, in the world, of what `include` selects. Planes are
// left out because they have no end.
struct Bounds {
  std::array<double, 3> min{};
  std::array<double, 3> max{};
  bool empty = true;
  void add(const double point[3]);
  void add(const Bounds& other);
  json toJson() const;  // null when empty
};
Bounds geomBounds(const mjModel* m, const mjData* d, int geom);
Bounds bodyBounds(const mjModel* m, const mjData* d, int body, bool subtree);
bool inSubtree(const mjModel* m, int body, int root);

// Mass, centre of mass and inertia about it, of a body with all its children.
struct MassProperties {
  double mass = 0;
  std::array<double, 3> com{};
  std::array<double, 9> inertia{};  // about the centre of mass, world axes
};
MassProperties massOf(const mjModel* m, const mjData* d, int root);

// Current contacts, deepest first.
json contactList(const mjModel* m, const mjData* d, int limit, bool overlapsOnly);

json treeJson(const Compiled& compiled, int root, int maxBodies);
json elementJson(const Compiled& compiled, const std::string& type, const std::string& name);

// Where a named element is written; "" when it is not in the project's files,
// for example because its name got a prefix from <attach>.
std::string sourceOf(const Sources& sources, const std::string& type, const std::string& name);

}  // namespace mcp::engine
