// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/Places.h"

#include <imgui.h>

#include <string>

namespace mcp {

void Places::item(const std::string& label) {
  const ImVec2 low = ImGui::GetItemRectMin(), high = ImGui::GetItemRectMax();
  places_[label] = {low.x, low.y, high.x - low.x, high.y - low.y};
}

void Places::panel(const std::string& label) {
  const ImVec2 low = ImGui::GetWindowPos(), size = ImGui::GetWindowSize();
  places_[label] = {low.x, low.y, size.x, size.y};
}

bool Places::button(const char* label) {
  const bool pressed = ImGui::Button(label);
  item(label);
  return pressed;
}

}  // namespace mcp
