// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <map>
#include <string>

namespace mcp {

// The places of buttons and panels in the window, in points, for the tests:
// they click where the person would.
class Places {
 public:
  void clear() { places_.clear(); }
  // An ImGui button whose place is kept.
  bool button(const char* label);
  // Keeps the place of the item drawn last.
  void item(const std::string& label);
  void panel(const std::string& label);
  void set(const std::string& label, const std::array<float, 4>& place) { places_[label] = place; }
  const std::map<std::string, std::array<float, 4>>& all() const { return places_; }

 private:
  std::map<std::string, std::array<float, 4>> places_;
};

}  // namespace mcp
