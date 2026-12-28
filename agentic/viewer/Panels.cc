// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/Panels.h"

#include <imgui.h>
#include <imgui_internal.h>  // DockBuilder

#include <algorithm>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

namespace mcp {

namespace {

const ImVec4 kRed(1.00f, 0.50f, 0.45f, 1), kGreen(0.50f, 0.85f, 0.55f, 1),
    kYellow(0.95f, 0.80f, 0.40f, 1);

// One text after another in a line, without ImGui's formatting.
void text(const std::string& value) { ImGui::TextUnformatted(value.c_str()); }

void colored(const ImVec4& color, const std::string& value) {
  ImGui::PushStyleColor(ImGuiCol_Text, color);
  text(value);
  ImGui::PopStyleColor();
}

void wrapped(const ImVec4& color, const std::string& value) {
  ImGui::PushStyleColor(ImGuiCol_Text, color);
  ImGui::PushTextWrapPos(0);
  text(value);
  ImGui::PopTextWrapPos();
  ImGui::PopStyleColor();
}

void grey(const std::string& value) {
  colored(ImGui::GetStyle().Colors[ImGuiCol_TextDisabled], value);
}

// Keeps a list at its end, unless the person has scrolled up.
void followEnd() {
  if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY()) ImGui::SetScrollHereY(1);
}

}  // namespace

void Panels::arrange(unsigned dock, float width, float height) {
  ImGui::DockBuilderRemoveNode(dock);
  ImGui::DockBuilderAddNode(dock, ImGuiDockNodeFlags_DockSpace);
  ImGui::DockBuilderSetNodeSize(dock, {width, height});
  ImGuiID middle = dock;
  ImGuiID bottom = ImGui::DockBuilderSplitNode(middle, ImGuiDir_Down, 0.26f, nullptr, &middle);
  const ImGuiID right =
      ImGui::DockBuilderSplitNode(bottom, ImGuiDir_Right, 0.33f, nullptr, &bottom);
  const ImGuiID center =
      ImGui::DockBuilderSplitNode(bottom, ImGuiDir_Right, 0.5f, nullptr, &bottom);
  ImGuiID left = ImGui::DockBuilderSplitNode(middle, ImGuiDir_Left, 0.20f, nullptr, &middle);
  ImGuiID side = ImGui::DockBuilderSplitNode(middle, ImGuiDir_Right, 0.40f, nullptr, &middle);
  const ImGuiID model = ImGui::DockBuilderSplitNode(left, ImGuiDir_Down, 0.6f, nullptr, &left);
  const ImGuiID details = ImGui::DockBuilderSplitNode(side, ImGuiDir_Down, 0.4f, nullptr, &side);
  ImGui::DockBuilderDockWindow("Files", left);
  ImGui::DockBuilderDockWindow("Model", model);
  ImGui::DockBuilderDockWindow("Source", side);
  ImGui::DockBuilderDockWindow("Properties", details);
  ImGui::DockBuilderDockWindow("Activity", bottom);
  ImGui::DockBuilderDockWindow("Messages", center);
  ImGui::DockBuilderDockWindow("Changes", right);
  ImGui::DockBuilderFinish(dock);
}

std::array<float, 4> Panels::draw(float width, float height) {
  const ImGuiViewport* viewport = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(viewport->Pos);
  ImGui::SetNextWindowSize({width, height});
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {0, 0});
  ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0);
  ImGui::Begin("Dock", nullptr,
               ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                   ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoBackground |
                   ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus |
                   ImGuiWindowFlags_NoSavedSettings);
  ImGui::PopStyleVar(2);
  const ImGuiID dock = ImGui::GetID("dock");
  if (!arranged_) {
    arrange(dock, width, height);
    arranged_ = true;
  }
  ImGui::DockSpace(dock, {0, 0}, ImGuiDockNodeFlags_PassthruCentralNode);
  ImGui::End();

  files();
  modelTree();
  source();
  properties();
  activity();
  messages();
  changes();

  const ImGuiDockNode* middle = ImGui::DockBuilderGetCentralNode(dock);
  if (!middle) return {0, 0, width, height};
  return {middle->Pos.x - viewport->Pos.x, middle->Pos.y - viewport->Pos.y, middle->Size.x,
          middle->Size.y};
}

void Panels::files() {
  if (ImGui::Begin("Files")) {
    places_.panel("Files");
    // the list is sorted, so each folder's files follow each other
    std::vector<std::string> open;  // the folders around the current file
    size_t closedAt = 0;            // depth of a folder that is folded; 0: none
    const auto leave = [&](size_t depth) {
      while (open.size() > depth) {
        open.pop_back();
        if (closedAt == open.size() + 1) {
          closedAt = 0;
        } else if (!closedAt) {
          ImGui::TreePop();
        }
      }
    };
    std::string chosen;
    for (const std::string& path : model_.files()) {
      std::vector<std::string> folders;
      size_t from = 0;
      for (size_t slash; (slash = path.find('/', from)) != std::string::npos; from = slash + 1) {
        folders.push_back(path.substr(from, slash - from));
      }
      size_t shared = 0;
      while (shared < open.size() && shared < folders.size() && open[shared] == folders[shared]) {
        ++shared;
      }
      leave(shared);
      for (size_t i = shared; i < folders.size(); ++i) {
        open.push_back(folders[i]);
        if (closedAt) continue;
        const bool unfolded = i > 0 || folders[i] != "libraries";
        if (!ImGui::TreeNodeEx(folders[i].c_str(), unfolded ? ImGuiTreeNodeFlags_DefaultOpen : 0)) {
          closedAt = open.size();
        }
      }
      if (closedAt) continue;
      const std::string name = path.substr(from);
      if (ImGui::Selectable(name.c_str(), path == model_.source().path)) chosen = path;
      places_.item("file:" + path);
    }
    leave(0);
    if (!chosen.empty()) model_.showSource(chosen);
  }
  ImGui::End();
}

void Panels::source() {
  if (ImGui::Begin("Source")) {
    places_.panel("Source");
    auto& source = model_.source();
    if (!source.path.empty()) grey(source.path);
    if (!source.problem.empty()) wrapped(kYellow, source.problem);
    ImGui::BeginChild("lines", {0, 0}, 0, ImGuiWindowFlags_HorizontalScrollbar);
    const float height = ImGui::GetTextLineHeightWithSpacing();
    if (source.scrollTo) {
      ImGui::SetScrollY(std::max(0.0f, height * static_cast<float>(source.scrollTo - 4)));
      source.scrollTo = 0;
    }
    ImGuiListClipper clipper;
    clipper.Begin(static_cast<int>(source.lines.size()), height);
    while (clipper.Step()) {
      for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; ++i) {
        if (i + 1 >= source.firstMarked && i + 1 <= source.lastMarked) {
          const ImVec2 at = ImGui::GetCursorScreenPos();
          ImGui::GetWindowDrawList()->AddRectFilled(
              at, {at.x + ImGui::GetWindowWidth() + ImGui::GetScrollX(), at.y + height},
              IM_COL32(40, 85, 50, 255));
        }
        char number[16];
        std::snprintf(number, sizeof(number), "%5d ", i + 1);
        grey(number);
        ImGui::SameLine(0, 0);
        text(source.lines[i]);
      }
    }
    ImGui::EndChild();
  }
  ImGui::End();
}

bool Panels::part(const std::string& type, const std::string& name, const std::string& detail) {
  const auto& selection = model_.selection();
  const bool chosen = selection && selection->type == type && selection->name == name;
  const std::string id = type + ":" + name;
  ImGui::PushID(id.c_str());
  const bool clicked = ImGui::Selectable("##part", chosen);
  places_.item(id);
  ImGui::SameLine(0, 0);
  grey(type + " ");
  ImGui::SameLine(0, 0);
  text(name);
  if (!detail.empty()) {
    ImGui::SameLine();
    grey(detail);
  }
  ImGui::PopID();
  return clicked;
}

void Panels::body(const nlohmann::json& body) {
  const auto choose = [this](const char* type, const nlohmann::json& name,
                             const std::string& detail) {
    if (part(type, name.get<std::string>(), detail)) {
      model_.select(type, name.get<std::string>());
    }
  };
  const std::string name = body["name"].get<std::string>();
  const auto& selection = model_.selection();
  const bool chosen = selection && selection->type == "body" && selection->name == name;
  const bool open = ImGui::TreeNodeEx(name.c_str(), ImGuiTreeNodeFlags_OpenOnArrow |
                                                        ImGuiTreeNodeFlags_SpanAvailWidth |
                                                        ImGuiTreeNodeFlags_DefaultOpen |
                                                        (chosen ? ImGuiTreeNodeFlags_Selected : 0));
  places_.item("body:" + name);
  if (ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen()) model_.select("body", name);
  if (!open) return;
  for (const auto& joint : body.value("joints", nlohmann::json::array())) {
    choose("joint", joint["name"], joint.value("type", ""));
  }
  for (const auto& geom : body.value("geoms", nlohmann::json::array())) {
    choose("geom", geom["name"], geom.value("type", ""));
  }
  for (const auto& site : body.value("sites", nlohmann::json::array())) choose("site", site, "");
  const auto below = children_.find(name);
  if (below != children_.end()) {
    for (size_t child : below->second) this->body(model_.tree()["bodies"][child]);
  }
  ImGui::TreePop();
}

void Panels::modelTree() {
  if (ImGui::Begin("Model") && model_.tree().is_object()) {
    places_.panel("Model");
    const auto& bodies = model_.tree()["bodies"];
    children_.clear();
    for (size_t i = 0; i < bodies.size(); ++i) {
      if (bodies[i].contains("parent")) {
        children_[bodies[i]["parent"].get<std::string>()].push_back(i);
      }
    }
    const nlohmann::json world = bodies.empty() ? nlohmann::json() : bodies[0];
    if (world.is_object()) body(world);
    static constexpr const char* kLists[][2] = {
        {"actuators", "actuator"},  {"sensors", "sensor"}, {"tendons", "tendon"},
        {"equalities", "equality"}, {"cameras", "camera"}, {"meshes", "mesh"}};
    for (const auto& [list, type] : kLists) {
      const auto items = model_.tree().value(list, nlohmann::json::array());
      if (items.empty() || !ImGui::TreeNodeEx(list, ImGuiTreeNodeFlags_DefaultOpen)) continue;
      for (const auto& item : items) {
        const std::string name = (item.is_object() ? item["name"] : item).get<std::string>();
        if (part(type, name, "")) model_.select(type, name);
      }
      ImGui::TreePop();
    }
  }
  ImGui::End();
}

void Panels::properties() {
  if (ImGui::Begin("Properties")) {
    places_.panel("Properties");
    if (const auto& selection = model_.selection()) {
      text(selection->type + " " + selection->name);
      const std::string at = selection->properties.value("source", "");
      if (const size_t colon = at.rfind(':'); colon != std::string::npos) {
        ImGui::SameLine();
        if (places_.button("Show source")) {
          model_.showSource(at.substr(0, colon), std::max(1, std::atoi(at.c_str() + colon + 1)));
        }
        ImGui::SameLine();
        grey(at);
      }
      if (ImGui::BeginTable("values", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable)) {
        for (const auto& [name, value] : selection->properties["properties"].items()) {
          ImGui::TableNextRow();
          ImGui::TableNextColumn();
          grey(name);
          ImGui::TableNextColumn();
          ImGui::PushTextWrapPos(0);
          text(value.is_string() ? value.get<std::string>() : value.dump());
          ImGui::PopTextWrapPos();
        }
        ImGui::EndTable();
      }
    } else {
      grey("Click a part in the model or in the 3D view.");
    }
  }
  ImGui::End();
}

void Panels::activity() {
  if (ImGui::Begin("Activity")) {
    places_.panel("Activity");
    for (const auto& call : model_.history().calls) {
      grey(call.time);
      ImGui::SameLine();
      colored(call.error.empty() ? kGreen : kRed, call.tool);
      ImGui::SameLine();
      char millis[32];
      std::snprintf(millis, sizeof(millis), call.millis < 10 ? "%.1f ms" : "%.0f ms", call.millis);
      grey(millis);
      if (!call.arguments.empty()) {
        ImGui::SameLine();
        text(call.arguments);
      }
      if (!call.error.empty()) wrapped(kRed, call.error);
    }
    if (!model_.running().empty()) colored(kYellow, model_.running() + " is running");
    followEnd();
  }
  ImGui::End();
}

void Panels::messages() {
  const auto& messages = model_.messages();
  if (ImGui::Begin("Messages")) {
    places_.panel("Messages");
    for (const auto& message : messages) {
      std::string line = message.file;
      if (message.line) line += ":" + std::to_string(message.line);
      if (!message.element.empty()) line += (line.empty() ? "" : " ") + message.element;
      if (!line.empty()) grey(line);
      wrapped(message.severity == "error"     ? kRed
              : message.severity == "warning" ? kYellow
                                              : ImGui::GetStyle().Colors[ImGuiCol_Text],
              message.text);
    }
    followEnd();
  }
  ImGui::End();
}

void Panels::changes() {
  static constexpr size_t kMostLines = 12;
  if (ImGui::Begin("Changes")) {
    places_.panel("Changes");
    const auto lines = [](const ImVec4& color, const char* mark, const auto& list) {
      for (size_t i = 0; i < std::min(list.size(), kMostLines); ++i) colored(color, mark + list[i]);
      if (list.size() > kMostLines) {
        grey("  and " + std::to_string(list.size() - kMostLines) + " more lines");
      }
    };
    for (const auto& [change, hunk] : model_.history().changes) {
      text(change.path);
      ImGui::SameLine();
      grey(change.kind + (change.detail.empty() ? "" : ", " + change.detail));
      if (!hunk) continue;
      lines(kRed, "- ", hunk->removed);
      lines(kGreen, "+ ", hunk->added);
    }
    followEnd();
  }
  ImGui::End();
}

}  // namespace mcp
