// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <map>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "agentic/viewer/Places.h"
#include "agentic/viewer/ViewerModel.h"

struct ImGuiContext;
struct ImGuiSettingsHandler;
struct ImGuiTextBuffer;

namespace mcp {

// The panels around the 3D view. They show a ViewerModel; only drawing is here.
class Panels {
 public:
  // Call once, before the first frame: the layout is kept in ImGui's settings.
  Panels(ViewerModel& model, Places& places);

  // Draws all of them into a dock space of this size at the window's top left.
  // Returns the free area in the middle: x, y, width, height in points.
  std::array<float, 4> draw(float width, float height);
  // Play, scrub and speed, in a strip of this place. Nothing without a run.
  void playback(const std::array<float, 4>& place);


  // A button for each panel, which opens, uncovers or closes it.
  void buttons();
  // Hides every panel, or brings back those that were open.
  void setViewOnly(bool on);
  bool viewOnly() const { return viewOnly_; }
  nlohmann::json toJson() const;

 private:
  struct Panel {
    const char* name;
    void (Panels::*draw)();
    bool open = true;
    bool visible = false;  // in the last frame: open, and not behind another tab
  };
  static void saveLayout(ImGuiContext* context, ImGuiSettingsHandler* handler,
                         ImGuiTextBuffer* text);
  static void loadLayout(ImGuiContext* context, ImGuiSettingsHandler* handler, void* entry,
                         const char* line);
  Panel& panel(const std::string& name);
  void arrange(unsigned dock, float width, float height);
  // ImGui::Begin() for a panel, with a button to close it.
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
  std::vector<Panel> panels_;
  bool viewOnly_ = false;
  bool arranged_ = false;                                // by arrange() or by the saved layout
  std::map<std::string, std::vector<size_t>> children_;  // of the tree being drawn
};

}  // namespace mcp
