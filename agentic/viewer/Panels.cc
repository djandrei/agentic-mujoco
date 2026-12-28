// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/Panels.h"

#include <imgui.h>
#include <imgui_internal.h>  // DockBuilder

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

#include "agentic/engine/Controllers.h"
#include "agentic/engine/ModelInfo.h"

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

// Raise it when panels are added, so that a saved layout without them is not used.
constexpr int kLayoutVersion = 1;

}  // namespace

Panels::Panels(ViewerModel& model, Places& places)
    : model_(model),
      places_(places),
      panels_{{"Files", &Panels::files},       {"Model", &Panels::modelTree},
              {"Source", &Panels::source},     {"Properties", &Panels::properties},
              {"Values", &Panels::values},     {"Activity", &Panels::activity},
              {"Messages", &Panels::messages}, {"Changes", &Panels::changes},
              {"Plots", &Panels::plots}} {
  // Sizes and places are ImGui's own settings; which panels are open is ours.
  ImGuiSettingsHandler handler;
  handler.TypeName = "Agentic";
  handler.TypeHash = ImHashStr("Agentic");
  handler.UserData = this;
  handler.ReadOpenFn = [](ImGuiContext*, ImGuiSettingsHandler* self, const char*) {
    return self->UserData;
  };
  handler.ReadLineFn = loadLayout;
  handler.WriteAllFn = saveLayout;
  ImGui::AddSettingsHandler(&handler);
}

void Panels::saveLayout(ImGuiContext*, ImGuiSettingsHandler* handler, ImGuiTextBuffer* text) {
  const auto* self = static_cast<const Panels*>(handler->UserData);
  text->appendf("[Agentic][Panels]\nVersion=%d\n", kLayoutVersion);
  for (const Panel& panel : self->panels_) {
    if (!panel.open) text->appendf("Closed=%s\n", panel.name);
  }
  text->append("\n");
}

void Panels::loadLayout(ImGuiContext*, ImGuiSettingsHandler*, void* entry, const char* line) {
  auto* self = static_cast<Panels*>(entry);
  const std::string text = line;
  if (text == "Version=" + std::to_string(kLayoutVersion)) self->arranged_ = true;
  for (Panel& panel : self->panels_) {
    if (text == std::string("Closed=") + panel.name) panel.open = false;
  }
}

Panels::Panel& Panels::panel(const std::string& name) {
  return *std::find_if(panels_.begin(), panels_.end(),
                       [&](const Panel& panel) { return panel.name == name; });
}

void Panels::setViewOnly(bool on) { viewOnly_ = on; }

void Panels::buttons() {
  for (Panel& panel : panels_) {
    const bool shown = panel.visible && !viewOnly_;
    ImGui::PushStyleColor(ImGuiCol_Button,
                          shown ? IM_COL32(45, 90, 150, 255) : IM_COL32(45, 45, 52, 255));
    if (places_.button(panel.name)) {
      panel.open = !shown;
      viewOnly_ = false;
      if (panel.open) ImGui::SetWindowFocus(panel.name);
      ImGui::MarkIniSettingsDirty();
    }
    ImGui::PopStyleColor();
    if (const auto news = model_.news(panel.name); news != ViewerModel::News::kNone && !shown) {
      const ImVec2 low = ImGui::GetItemRectMin(), high = ImGui::GetItemRectMax();
      ImGui::GetWindowDrawList()->AddCircleFilled({high.x - 2, low.y + 2}, 4,
                                                  news == ViewerModel::News::kError
                                                      ? IM_COL32(255, 90, 80, 255)
                                                      : IM_COL32(110, 180, 255, 255));
    }
    ImGui::SameLine(0, 3);
  }
}

nlohmann::json Panels::toJson() const {
  nlohmann::json list = nlohmann::json::object();
  for (const Panel& panel : panels_) {
    static constexpr const char* kNews[] = {"", "new", "error"};
    list[panel.name] = {{"open", panel.open},
                        {"visible", panel.visible && !viewOnly_},
                        {"dot", kNews[static_cast<int>(model_.news(panel.name))]}};
  }
  return list;
}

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
  ImGui::DockBuilderDockWindow("Plots", right);
  ImGui::DockBuilderDockWindow("Changes", right);
  ImGui::DockBuilderDockWindow("Values", details);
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
    ImGui::MarkIniSettingsDirty();
  }
  ImGui::DockSpace(dock, {0, 0}, ImGuiDockNodeFlags_PassthruCentralNode);
  ImGui::End();

  for (Panel& panel : panels_) {
    panel.visible = false;
    if (!panel.open || viewOnly_) continue;
    (this->*panel.draw)();
    if (!panel.open) ImGui::MarkIniSettingsDirty();  // by its close button
  }

  const ImGuiDockNode* middle = ImGui::DockBuilderGetCentralNode(dock);
  if (!middle) return {0, 0, width, height};
  return {middle->Pos.x - viewport->Pos.x, middle->Pos.y - viewport->Pos.y, middle->Size.x,
          middle->Size.y};
}

bool Panels::begin(const char* name) {
  Panel& panel = this->panel(name);
  panel.visible = ImGui::Begin(name, &panel.open);
  const ImGuiWindow* window = ImGui::GetCurrentWindow();
  if (window->DockIsActive) {
    const ImRect tab = window->DC.DockTabItemRect;
    places_.set(std::string("tab:") + name,
                {tab.Min.x, tab.Min.y, tab.GetWidth(), tab.GetHeight()});
  }
  if (panel.visible) {
    places_.panel(name);
    model_.seen(name);
  }
  return panel.visible;
}

void Panels::files() {
  if (begin("Files")) {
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
  if (begin("Source")) {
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
  if (begin("Model") && model_.tree().is_object()) {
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
  if (begin("Properties")) {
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

void Panels::playback(const std::array<float, 4>& place) {
  const auto& playback = model_.playback();
  if (!playback.run) return;
  const ImVec2 origin = ImGui::GetMainViewport()->Pos;
  ImGui::SetNextWindowPos({origin.x + place[0], origin.y + place[1]});
  ImGui::SetNextWindowSize({place[2], place[3]});
  ImGui::Begin("Playback", nullptr,
               ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                   ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoSavedSettings);
  if (places_.button(playback.playing ? "Pause" : "Play")) model_.play(!playback.playing);
  ImGui::SameLine();
  ImGui::SetNextItemWidth(70);
  static constexpr double kSpeeds[] = {0.1, 0.25, 0.5, 1, 2, 5};
  char shown[16];
  std::snprintf(shown, sizeof(shown), "%gx", playback.speed);
  if (ImGui::BeginCombo("##speed", shown)) {
    for (double speed : kSpeeds) {
      std::snprintf(shown, sizeof(shown), "%gx", speed);
      if (ImGui::Selectable(shown, speed == playback.speed)) model_.setSpeed(speed);
      places_.item(std::string("speed:") + shown);
    }
    ImGui::EndCombo();
  }
  places_.item("speed");
  ImGui::SameLine();
  ImGui::Checkbox("Contacts", &model_.ownContacts);
  places_.item("Contacts");
  ImGui::SameLine();
  ImGui::Checkbox("Forces", &model_.ownForces);
  places_.item("Forces");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(-1);
  float time = static_cast<float>(playback.time);
  const float end = static_cast<float>(playback.run->times.back());
  if (ImGui::SliderFloat("##time", &time, 0, end, "%.2f s", ImGuiSliderFlags_NoInput)) {
    model_.play(false);
    model_.seek(time);
  }
  places_.item("time");
  ImGui::End();
}

void Panels::plots() {
  if (begin("Plots")) {
    if (ImGui::BeginCombo("##kind", model_.plotKind().c_str())) {
      for (const auto& kind : ViewerModel::plotKinds()) {
        if (ImGui::Selectable(kind.c_str(), kind == model_.plotKind())) model_.choosePlot(kind);
      }
      ImGui::EndCombo();
    }
    const auto& plot = model_.plot();
    const auto& playback = model_.playback();
    if (!playback.run) {
      grey("Shows the last run.");
    } else if (plot.signals.empty()) {
      grey("This model has none.");
    }
    for (size_t i = 0; i < plot.signals.size(); ++i) {
      const auto& values = plot.values[i];
      if (values.empty()) continue;
      const auto [low, high] = std::minmax_element(values.begin(), values.end());
      const double end = std::max(1e-9, playback.run->times.back());
      const size_t now = std::min(values.size() - 1, model_.plotIndex());
      char numbers[96];
      std::snprintf(numbers, sizeof(numbers), "%.4g %s   (%.4g to %.4g)",
                    static_cast<double>(values[now]), plot.signals[i].unit.c_str(),
                    static_cast<double>(*low), static_cast<double>(*high));
      text(plot.signals[i].name);
      ImGui::SameLine();
      grey(numbers);

      constexpr float kHeight = 46;
      const ImVec2 at = ImGui::GetCursorScreenPos();
      const float width = std::max(20.0f, ImGui::GetContentRegionAvail().x);
      ImGui::InvisibleButton(plot.signals[i].name.c_str(), {width, kHeight});
      if (i == 0) places_.item("plot");
      if (ImGui::IsItemActive()) {
        model_.play(false);
        model_.seek((ImGui::GetIO().MousePos.x - at.x) / width * end);
      }
      ImDrawList* canvas = ImGui::GetWindowDrawList();
      canvas->AddRectFilled(at, {at.x + width, at.y + kHeight}, IM_COL32(30, 30, 36, 255));
      const float range = std::max(*high - *low, 1e-9f);
      std::vector<ImVec2> points(values.size());
      for (size_t k = 0; k < values.size(); ++k) {
        const double time = playback.run->times[plot.samples[k]];
        points[k] = {at.x + width * static_cast<float>(time / end),
                     at.y + 3 + (kHeight - 6) * (*high - values[k]) / range};
      }
      canvas->AddPolyline(points.data(), static_cast<int>(points.size()),
                          IM_COL32(102, 178, 255, 255), ImDrawFlags_None, 1.5f);
      const float cursor = at.x + width * static_cast<float>(playback.time / end);
      canvas->AddLine({cursor, at.y}, {cursor, at.y + kHeight}, IM_COL32(255, 200, 90, 200));
    }
  }
  ImGui::End();
}

void Panels::values() {
  if (begin("Values") && model_.compiled()) {
    const mjModel* m = model_.compiled()->model.get();
    const mjData* d = model_.data();
    const auto row = [](const std::string& name, const std::string& value) {
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      text(name);
      ImGui::TableNextColumn();
      text(value);
    };
    const auto number = [](double value) {
      char shown[32];
      std::snprintf(shown, sizeof(shown), "%.4g", value);
      return std::string(shown);
    };
    if (ImGui::BeginTable("table", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable)) {
      for (int i = 0; i < m->nactuator; ++i) {
        row("control " + engine::nameOf(m, mjOBJ_ACTUATOR, i),
            number(d->ctrl[engine::controlOf(m, i)]) + "   force " +
                number(d->actuator_force[engine::outputOf(m, i)]));
      }
      for (int i = 0; i < m->nsensor; ++i) {
        std::string value;
        for (int k = 0; k < std::min(m->sensor_dim[i], 4); ++k) {
          value += (k ? "  " : "") + number(d->sensordata[m->sensor_adr[i] + k]);
        }
        row("sensor " + engine::nameOf(m, mjOBJ_SENSOR, i), value);
      }
      for (int i = 0; i < m->njnt; ++i) {
        if (m->jnt_type[i] != mjJNT_HINGE && m->jnt_type[i] != mjJNT_SLIDE) continue;
        row("joint " + engine::nameOf(m, mjOBJ_JOINT, i),
            number(d->qpos[m->jnt_qposadr[i]]) + (m->jnt_type[i] == mjJNT_HINGE ? " rad" : " m"));
      }
      ImGui::EndTable();
    }
  }
  ImGui::End();
}

void Panels::activity() {
  if (begin("Activity")) {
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
  if (begin("Messages")) {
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
  if (begin("Changes")) {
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
