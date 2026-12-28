// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/TokenWindow.h"

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <ctime>
#include <memory>
#include <string>
#include <utility>

#include "agentic/transport/TokenFile.h"

namespace mcp {

namespace {

std::string clock(std::chrono::system_clock::time_point time) {
  const std::time_t seconds = std::chrono::system_clock::to_time_t(time);
  std::tm parts{};
  localtime_r(&seconds, &parts);
  char text[16];
  std::strftime(text, sizeof(text), "%H:%M:%S", &parts);
  return text;
}

std::string masked(const std::string& value) {
  if (value.size() < 12) return "********";
  return value.substr(0, 4) + "..." + value.substr(value.size() - 4);
}

}  // namespace

void TokenWindow::setServer(const std::string& url, std::shared_ptr<TokenStore> tokens) {
  url_ = url;
  tokens_ = std::move(tokens);
}

void TokenWindow::drawStatus() {
  if (!tokens_) return;
  const std::string text = "MCP " + url_ + (tokens_->list().empty() ? ", no access tokens" : "");
  const ImGuiStyle& style = ImGui::GetStyle();
  const float width = ImGui::CalcTextSize(text.c_str()).x + style.ItemSpacing.x +
                      ImGui::CalcTextSize("Tokens...").x + 2 * style.FramePadding.x +
                      style.WindowPadding.x;
  ImGui::SameLine(std::max(ImGui::GetCursorPosX(), ImGui::GetWindowWidth() - width));
  ImGui::TextUnformatted(text.c_str());
  ImGui::SameLine();
  if (places_.button("Tokens...")) open_ = !open_;
}

void TokenWindow::draw() {
  if (!open_ || !tokens_) return;
  ImGui::SetNextWindowSize({700, 300}, ImGuiCond_FirstUseEver);
  if (ImGui::Begin("Access tokens", &open_,
                   ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoSavedSettings)) {
    ImGui::TextWrapped(
        "MCP clients authenticate with one of these tokens. They are valid until the viewer closes "
        "and are never saved.");
    const auto tokens = tokens_->list();
    const auto chosen = std::find_if(tokens.begin(), tokens.end(),
                                     [this](const TokenEntry& t) { return t.id == selected_; });
    if (ImGui::BeginTable("tokens", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV)) {
      for (const char* column : {"Label", "Token", "Created", "Last used"}) {
        ImGui::TableSetupColumn(column);
      }
      ImGui::TableHeadersRow();
      for (const TokenEntry& token : tokens) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::PushID(token.id);
        if (ImGui::Selectable(token.label.empty() ? "(no label)" : token.label.c_str(),
                              token.id == selected_, ImGuiSelectableFlags_SpanAllColumns)) {
          selected_ = token.id;
        }
        places_.item("token:" + token.label);
        ImGui::PopID();
        for (const std::string& text :
             {showValues_ ? token.value : masked(token.value), clock(token.created),
              token.lastUsed ? clock(*token.lastUsed) : std::string("never")}) {
          ImGui::TableNextColumn();
          ImGui::TextUnformatted(text.c_str());
        }
      }
      ImGui::EndTable();
    }

    ImGui::SetNextItemWidth(160);
    ImGui::InputTextWithHint("##label", "Label (optional)", label_, sizeof(label_));
    places_.item("token label");
    ImGui::SameLine();
    if (places_.button("Add")) {
      selected_ = tokens_->add(label_).id;
      label_[0] = 0;
    }
    ImGui::BeginDisabled(chosen == tokens.end());
    ImGui::SameLine();
    if (places_.button("Copy token")) ImGui::SetClipboardText(chosen->value.c_str());
    ImGui::SameLine();
    if (places_.button("Copy claude mcp add")) {
      ImGui::SetClipboardText(claudeCommand(url_, chosen->value).c_str());
    }
    ImGui::SameLine();
    if (places_.button("Delete")) ImGui::OpenPopup("Delete access token");
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::Checkbox("Show values", &showValues_);

    if (ImGui::BeginPopupModal("Delete access token", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
      ImGui::TextUnformatted("Clients that use this token are rejected from their next request.");
      if (tokens.size() == 1) {
        ImGui::TextUnformatted(
            "This is the last token: no client can connect until you add a new one.");
      }
      if (places_.button("Delete token")) {
        tokens_->remove(selected_);
        selected_ = 0;
        ImGui::CloseCurrentPopup();
      }
      ImGui::SameLine();
      if (places_.button("Cancel")) ImGui::CloseCurrentPopup();
      ImGui::EndPopup();
    }
  }
  ImGui::End();
}

}  // namespace mcp
