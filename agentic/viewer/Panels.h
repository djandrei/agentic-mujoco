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

 private:
  void arrange(unsigned dock, float width, float height);
  void activity();
  void changes();
  void messages();

  ViewerModel& model_;
  Places& places_;
  bool arranged_ = false;
};

}  // namespace mcp
