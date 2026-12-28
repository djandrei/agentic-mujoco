// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "agentic/engine/ModelInfo.h"

namespace mcp {

// From where a picture is taken. Without a target the camera is placed so that
// everything shown fits; that is worked out again for every picture.
struct Camera {
  double azimuth = 135;    // degrees; 0 looks along +x, 90 along +y
  double elevation = -25;  // degrees; -90 looks straight down
  bool orthographic = false;
  std::string fitBody;  // fit only this body and its children
  std::optional<std::array<double, 3>> lookat;
  std::optional<double> distance;
  std::string modelCamera;  // a <camera> of the model; replaces all of the above

  nlohmann::json toJson() const;
  // Applies the fields of `change` that are present.
  void update(const nlohmann::json& change);
  static nlohmann::json properties();
};

// What a picture shows.
struct ViewOptions {
  bool shadows = false;
  bool transparent = false;
  bool wireframe = false;
  bool joints = false;
  bool centerOfMass = false;
  bool inertia = false;
  bool contacts = false;
  bool contactForces = false;
  bool actuators = false;
  bool tendons = true;
  bool worldAxes = false;
  bool convexHulls = false;
  std::string labels = "none";
  std::vector<int> groups{0, 1, 2};  // geom groups
  std::vector<std::string> only;     // bodies, with their children; empty: all
  std::vector<std::string> hide;

  nlohmann::json toJson() const;
  void update(const nlohmann::json& change);
  static nlohmann::json properties();

  // Fills MuJoCo's own structures.
  void apply(mjvOption* option, mjtByte* renderFlags) const;
  // Whether the geoms of each body are shown. Throws ToolError for unknown names.
  std::vector<bool> shownBodies(const mjModel* m) const;
};

struct View {
  Camera camera;
  ViewOptions options;
};

// MuJoCo's camera for a picture with the given width / height.
struct Placement {
  mjvCamera camera;
  // Half the height that an orthographic picture shows, in metres; 0 otherwise.
  double orthographicHalfHeight = 0;
};
Placement placeCamera(const mjModel* m, const engine::Bounds& shown, const View& view,
                      double aspect);
// The space taken by what the view shows, or by the body it is fitted to.
engine::Bounds shownBounds(const mjModel* m, const mjData* d, const View& view);

}  // namespace mcp
