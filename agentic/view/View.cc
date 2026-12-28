// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/view/View.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/ModelInfo.h"
#include "agentic/protocol/Registry.h"
#include "agentic/tools/ToolArgs.h"

namespace mcp {

namespace {

constexpr double kFitMargin = 1.08;

const std::map<std::string, std::pair<double, double>>& namedViews() {
  static const std::map<std::string, std::pair<double, double>> kViews{
      {"front", {90, 0}}, {"back", {-90, 0}},   {"right", {180, 0}}, {"left", {0, 0}},
      {"top", {90, -90}}, {"bottom", {90, 90}}, {"iso", {135, -25}}};
  return kViews;
}

const std::vector<std::pair<std::string, int>>& labelKinds() {
  static const std::vector<std::pair<std::string, int>> kKinds{
      {"none", mjLABEL_NONE},
      {"body", mjLABEL_BODY},
      {"joint", mjLABEL_JOINT},
      {"geom", mjLABEL_GEOM},
      {"site", mjLABEL_SITE},
      {"actuator", mjLABEL_ACTUATOR},
      {"tendon", mjLABEL_TENDON},
      {"contact", mjLABEL_CONTACTPOINT},
      {"contactForce", mjLABEL_CONTACTFORCE}};
  return kKinds;
}

struct Flag {
  const char* name;
  bool ViewOptions::* field;
  const char* description;
};

constexpr Flag kFlags[] = {
    {"shadows", &ViewOptions::shadows, "Shadows; slower."},
    {"transparent", &ViewOptions::transparent, "Moving parts see-through, to look inside."},
    {"wireframe", &ViewOptions::wireframe, "Draw edges only."},
    {"joints", &ViewOptions::joints, "Joint axes as arrows."},
    {"centerOfMass", &ViewOptions::centerOfMass, "Centre of mass of every body tree."},
    {"inertia", &ViewOptions::inertia, "Boxes with the inertia of each body."},
    {"contacts", &ViewOptions::contacts, "Contact points."},
    {"contactForces", &ViewOptions::contactForces, "Contact forces as arrows."},
    {"actuators", &ViewOptions::actuators, "Actuators, coloured by their control."},
    {"tendons", &ViewOptions::tendons, "Tendons."},
    {"worldAxes", &ViewOptions::worldAxes, "World axes: x red, y green, z blue."},
    {"convexHulls", &ViewOptions::convexHulls, "Convex hulls of meshes: what really collides."},
};

}  // namespace

json Camera::properties() {
  std::vector<std::string> views;
  for (const auto& [name, angles] : namedViews()) views.push_back(name);
  return json{
      {"view", args::choice(views, "Named direction; front looks along +y, right along -x.")},
      {"azimuth", args::number("Degrees; 0 looks along +x, 90 along +y.")},
      {"elevation", args::number("Degrees; -90 looks straight down.", -90, 90)},
      {"orthographic", args::flag("Parallel projection, for comparing sizes.")},
      {"fit", args::text("Place the camera so that this body and its children fill the picture; "
                         "\"\" fits everything shown. This is the default.")},
      {"lookatM", args::numbers("Point to look at, instead of fitting.", 3)},
      {"distanceM", args::number("Distance to that point, instead of fitting.", 1e-4)},
      {"modelCamera", args::text("Use this <camera> of the model; \"\" stops using one.")}};
}

void Camera::update(const json& change) {
  if (change.contains("view") || change.contains("azimuth") || change.contains("elevation") ||
      change.contains("fit") || change.contains("lookatM") || change.contains("distanceM")) {
    modelCamera.clear();
  }
  if (change.contains("view")) {
    std::tie(azimuth, elevation) = namedViews().at(change["view"].get<std::string>());
  }
  azimuth = change.value("azimuth", azimuth);
  elevation = change.value("elevation", elevation);
  orthographic = change.value("orthographic", orthographic);
  if (change.contains("fit")) {
    fitBody = change["fit"].get<std::string>();
    lookat.reset();
    distance.reset();
  }
  if (change.contains("lookatM")) lookat = change["lookatM"].get<std::array<double, 3>>();
  if (change.contains("distanceM")) distance = change["distanceM"].get<double>();
  modelCamera = change.value("modelCamera", modelCamera);
}

json Camera::toJson() const {
  if (!modelCamera.empty()) return json{{"modelCamera", modelCamera}};
  json j{{"azimuth", azimuth}, {"elevation", elevation}, {"orthographic", orthographic}};
  if (lookat) j["lookatM"] = *lookat;
  if (distance) j["distanceM"] = *distance;
  if (!lookat || !distance) j["fit"] = fitBody;
  return j;
}

json ViewOptions::properties() {
  json p;
  for (const auto& flag : kFlags) p[flag.name] = args::flag(flag.description);
  std::vector<std::string> kinds;
  for (const auto& [name, value] : labelKinds()) kinds.push_back(name);
  p["labels"] = args::choice(kinds, "Write the names of these parts next to them.");
  p["groups"] = args::list(args::integer("", 0, mjNGROUP - 1),
                           "Geom groups to draw (default 0, 1, 2). Many robots keep collision "
                           "shapes in group 3.");
  p["only"] =
      args::list(args::text(""), "Draw only these bodies and their children; [] draws all.");
  p["hide"] =
      args::list(args::text(""), "Leave out these bodies and their children; [] hides none.");
  return p;
}

void ViewOptions::update(const json& change) {
  for (const auto& flag : kFlags) this->*flag.field = change.value(flag.name, this->*flag.field);
  labels = change.value("labels", labels);
  groups = change.value("groups", groups);
  only = change.value("only", only);
  hide = change.value("hide", hide);
}

json ViewOptions::toJson() const {
  json j{{"labels", labels}, {"groups", groups}, {"only", only}, {"hide", hide}};
  for (const auto& flag : kFlags) j[flag.name] = this->*flag.field;
  return j;
}

void ViewOptions::apply(mjvOption* option, mjtByte* renderFlags) const {
  mjv_defaultOption(option);
  for (const auto& [name, value] : labelKinds()) {
    if (name == labels) option->label = value;
  }
  if (worldAxes) option->frame = mjFRAME_WORLD;
  for (int i = 0; i < mjNGROUP; ++i) {
    option->geomgroup[i] = std::find(groups.begin(), groups.end(), i) != groups.end();
  }
  option->flags[mjVIS_TRANSPARENT] = transparent;
  option->flags[mjVIS_JOINT] = joints;
  option->flags[mjVIS_COM] = centerOfMass;
  option->flags[mjVIS_INERTIA] = inertia;
  option->flags[mjVIS_CONTACTPOINT] = contacts || contactForces;
  option->flags[mjVIS_CONTACTFORCE] = contactForces;
  option->flags[mjVIS_ACTUATOR] = actuators;
  option->flags[mjVIS_TENDON] = tendons;
  option->flags[mjVIS_CONVEXHULL] = convexHulls;
  renderFlags[mjRND_SHADOW] = shadows;
  renderFlags[mjRND_REFLECTION] = shadows;
  renderFlags[mjRND_WIREFRAME] = wireframe;
}

std::vector<bool> ViewOptions::shownBodies(const mjModel* m) const {
  std::vector<bool> shown(m->nbody, only.empty());
  const auto mark = [&](const std::vector<std::string>& names, bool value) {
    for (const auto& name : names) {
      const int root = engine::findId(m, mjOBJ_BODY, name);
      for (int i = root; i < m->nbody; ++i) {
        // "world" means the fixed parts, not the whole model
        if (root ? engine::inSubtree(m, i, root) : i == 0) shown[i] = value;
      }
    }
  };
  mark(only, true);
  mark(hide, false);
  return shown;
}

engine::Bounds shownBounds(const mjModel* m, const mjData* d, const View& view) {
  const std::vector<bool> shown = view.options.shownBodies(m);
  const std::string& fit = view.camera.fitBody;
  const int root = fit.empty() ? 0 : engine::findId(m, mjOBJ_BODY, fit);
  const auto& groups = view.options.groups;
  engine::Bounds bounds;
  for (int i = 0; i < m->ngeom; ++i) {
    const int body = m->geom_bodyid[i];
    if (!shown[body] || !engine::inSubtree(m, body, root) ||
        std::find(groups.begin(), groups.end(), m->geom_group[i]) == groups.end()) {
      continue;
    }
    bounds.add(engine::geomBounds(m, d, i));
  }
  return bounds;
}

Placement placeCamera(const mjModel* m, const engine::Bounds& bounds, const View& view,
                      double aspect) {
  const Camera& c = view.camera;
  Placement placement;
  mjvCamera& camera = placement.camera;
  mjv_defaultCamera(&camera);
  if (!c.modelCamera.empty()) {
    camera.type = mjCAMERA_FIXED;
    camera.fixedcamid = engine::findId(m, mjOBJ_CAMERA, c.modelCamera);
    return placement;
  }
  camera.azimuth = c.azimuth;
  camera.elevation = c.elevation;
  camera.orthographic = c.orthographic;

  double center[3], half[3];
  for (int k = 0; k < 3; ++k) {
    center[k] = bounds.empty ? m->stat.center[k] : (bounds.min[k] + bounds.max[k]) / 2;
    half[k] = bounds.empty ? m->stat.extent / 2 : (bounds.max[k] - bounds.min[k]) / 2;
    camera.lookat[k] = c.lookat ? (*c.lookat)[k] : center[k];
  }

  const double az = c.azimuth * mjPI / 180, el = c.elevation * mjPI / 180;
  const double forward[3] = {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az),
                             std::sin(el)};
  const double right[3] = {std::sin(az), -std::cos(az), 0};
  const double up[3] = {-std::sin(el) * std::cos(az), -std::sin(el) * std::sin(az), std::cos(el)};
  const double tangent = std::tan(m->vis.global.fovy * mjPI / 360);
  double needed = 1e-3, nearest = 0;
  for (int corner = 0; corner < 8; ++corner) {
    double x = 0, y = 0, depth = 0;
    for (int k = 0; k < 3; ++k) {
      const double p = center[k] + ((corner >> k) & 1 ? half[k] : -half[k]) - camera.lookat[k];
      x += p * right[k];
      y += p * up[k];
      depth += p * forward[k];
    }
    const double reach = kFitMargin * std::max(std::abs(y), std::abs(x) / aspect) / tangent;
    nearest = std::max(nearest, -depth);
    needed = std::max(needed, c.orthographic ? reach : reach - depth);
  }
  camera.distance = c.distance ? *c.distance : needed;
  if (c.orthographic) {
    placement.orthographicHalfHeight = camera.distance * tangent;
    camera.distance += nearest;  // in front of everything: the distance changes no sizes
  }
  return placement;
}

}  // namespace mcp
