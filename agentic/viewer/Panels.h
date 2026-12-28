// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/viewer/Places.h"
#include "agentic/viewer/ViewerModel.h"

namespace mcp {

// The panels around the 3D view. They show a ViewerModel; only drawing is here.
class Panels {
 public:
  Panels(ViewerModel& model, Places& places) : model_(model), places_(places) {}

  // Draws all of them into a dock space of this size at the window's top left.
  // Returns the free area in the middle: x, y, width, height in points.
  std::array<float, 4> draw(float width, float height);
  // Play, scrub and speed, in a strip of this place. Nothing without a run.
  void playback(const std::array<float, 4>& place);

 private:
  void arrange(unsigned dock, float width, float height);
  // ImGui::Begin() for a panel, whose tab the tests can click.
  bool begin(const char* name);
  void files();
  void source();
  void modelTree();
  void body(const nlohmann::json& body);
  // A line for a part in the model tree; returns whether it was clicked.
  bool part(const std::string& type, const std::string& name, const std::string& detail);
  void properties();
  void plots();
  void values();
  void activity();
  void changes();
  void messages();

  ViewerModel& model_;
  Places& places_;
  bool arranged_ = false;
  std::map<std::string, std::vector<size_t>> children_;  // of the tree being drawn
};

}  // namespace mcp
