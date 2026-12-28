// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/Panels.h"

#include <imgui.h>
#include <imgui_internal.h>  // DockBuilder

#include <algorithm>
#include <string>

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

  activity();
  messages();
  changes();

  const ImGuiDockNode* middle = ImGui::DockBuilderGetCentralNode(dock);
  if (!middle) return {0, 0, width, height};
  return {middle->Pos.x - viewport->Pos.x, middle->Pos.y - viewport->Pos.y, middle->Size.x,
          middle->Size.y};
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
