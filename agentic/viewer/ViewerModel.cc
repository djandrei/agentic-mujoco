// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/ViewerModel.h"

#include <ctime>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>

#include "agentic/engine/ModelInfo.h"

namespace mcp {

namespace {

std::string localTime() {
  const std::time_t now = std::time(nullptr);
  std::tm parts{};
  localtime_r(&now, &parts);
  char text[16];
  std::strftime(text, sizeof(text), "%H:%M:%S", &parts);
  return text;
}

// Long texts, lists and objects are only hinted at.
std::string summary(const nlohmann::json& arguments) {
  nlohmann::json shortened = nlohmann::json::object();
  for (const auto& [name, value] : arguments.items()) {
    if (value.is_string() && value.get_ref<const std::string&>().size() > 60) {
      shortened[name] = value.get<std::string>().substr(0, 57) + "...";
    } else if (value.is_array() && value.size() > 4) {
      shortened[name] = "[" + std::to_string(value.size()) + " items]";
    } else if (value.is_structured() && value.dump().size() > 60) {
      shortened[name] = value.is_array() ? "[...]" : "{...}";
    } else {
      shortened[name] = value;
    }
  }
  return shortened.empty()
             ? ""
             : shortened.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

template <typename Entries>
void trim(Entries* entries, size_t most) {
  while (entries->size() > most) entries->pop_front();
}

}  // namespace

void ViewerModel::follow(EngineSession* session) {
  if (session == session_) return;
  session_ = session;
  compiled_.reset();
  data_.reset();
  ownCamera_.reset();
  if (!session) return;
  // Compiled here and not by the session, which must not notice the viewer.
  const Project& project = session->project();
  if (!std::filesystem::exists(project.mainPath())) return;
  try {
    show(std::make_shared<const engine::Compiled>(
        engine::compileModel(project, project.mainFile())));
  } catch (const std::exception&) {
    // The agent has not asked about this model yet; it gets the error when it does.
  }
}

void ViewerModel::show(const std::shared_ptr<const engine::Compiled>& compiled) {
  // what does not compile leaves the last picture
  if (compiled == compiled_ || !compiled->ok()) return;
  auto data = engine::makeData(compiled->model.get());
  engine::setPose(compiled->model.get(), data.get(), nullptr);
  compiled_ = compiled;
  data_ = std::move(data);
}

void ViewerModel::modelUsed(EngineSession& session,
                            const std::shared_ptr<const engine::Compiled>& compiled) {
  if (&session == session_) show(compiled);
}

void ViewerModel::viewChanged(EngineSession& session) {
  if (&session == session_) ownCamera_.reset();
}

ViewerModel::History& ViewerModel::historyOf(const EngineSession* session) {
  return histories_[session ? session->project().root().string() : ""];
}

const ViewerModel::History& ViewerModel::history() const {
  static const History kEmpty;
  const auto known = histories_.find(session_ ? session_->project().root().string() : "");
  return known == histories_.end() ? kEmpty : known->second;
}

void ViewerModel::filesChanged(EngineSession& session, const Change& change,
                               const FileChange* content) {
  auto& changes = historyOf(&session).changes;
  changes.push_back({change, content ? content->hunk : std::nullopt});
  trim(&changes, kMostEntries);
}

void ViewerModel::callFinished(const std::string& tool, const nlohmann::json& arguments,
                               const ToolResult& result, double millis) {
  running_.clear();
  Call call{localTime(), tool, summary(arguments), "", millis};
  if (result.isError) {
    call.error = "failed";
    for (const auto& item : result.content) {
      if (item.contains("text")) call.error = item["text"].get<std::string>();
    }
  }
  auto& calls = historyOf(session_).calls;
  calls.push_back(std::move(call));
  trim(&calls, kMostEntries);
}

const std::deque<LogMessage>& ViewerModel::messages() {
  for (auto& message : MessageLog::instance().since(lastMessage_)) {
    lastMessage_ = message.seq;
    messages_.push_back(std::move(message));
  }
  trim(&messages_, kMostEntries);
  return messages_;
}

std::optional<std::string> ViewerModel::refusal(const std::string& tool) const {
  if (!paused || tool == "status" || tool == "version" || tool == "viewer_state") {
    return std::nullopt;
  }
  return "paused: the user paused the agent in the viewer. Wait and retry; it works again once "
         "they resume.";
}

View ViewerModel::view() const { return session_ ? session_->view() : View(); }

nlohmann::json ViewerModel::toJson() {
  nlohmann::json j{{"project", session_ ? nlohmann::json(session_->project().id()) : nullptr},
                   {"file", compiled_ ? nlohmann::json(compiled_->file) : nullptr},
                   {"ownCamera", nullptr}};
  if (ownCamera_) {
    const mjvCamera& camera = ownCamera_->camera;
    j["ownCamera"] = {{"azimuth", engine::number(camera.azimuth)},
                      {"elevation", engine::number(camera.elevation)},
                      {"distance", engine::number(camera.distance)},
                      {"lookat", engine::numbers(camera.lookat, 3)}};
  }
  j["paused"] = paused;
  j["calls"] = nlohmann::json::array();
  for (const Call& call : history().calls) {
    j["calls"].push_back(
        {{"tool", call.tool}, {"arguments", call.arguments}, {"error", call.error}});
  }
  j["changes"] = nlohmann::json::array();
  for (const ShownChange& shown : history().changes) {
    nlohmann::json change = shown.change.toJson();
    if (shown.hunk) {
      change["removed"] = shown.hunk->removed;
      change["added"] = shown.hunk->added;
    }
    j["changes"].push_back(change);
  }
  j["messages"] = nlohmann::json::array();
  for (const LogMessage& message : messages()) j["messages"].push_back(message.toJson());
  return j;
}

}  // namespace mcp
