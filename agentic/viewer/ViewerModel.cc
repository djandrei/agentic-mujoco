// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/ViewerModel.h"

#include <algorithm>
#include <chrono>
#include <cmath>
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
  source_ = Source();
  tree_ = nullptr;
  selection_.reset();
  playback_ = Playback{nullptr, 0, playback_.speed, false, 0};
  plot_ = Plot();
  listFiles();
  if (!session) return;
  // Compiled here and not by the session, which must not notice the viewer.
  const Project& project = session->project();
  if (!std::filesystem::exists(project.mainPath())) return;
  showSource(project.mainFile());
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
  playback_ = Playback{nullptr, 0, playback_.speed, false, 0};
  plot_ = Plot();
  auto data = engine::makeData(compiled->model.get());
  engine::setPose(compiled->model.get(), data.get(), nullptr);
  compiled_ = compiled;
  data_ = std::move(data);
  constexpr int kMostBodies = 2000;
  tree_ = engine::treeJson(*compiled, 0, kMostBodies);
  if (selection_) {
    // the same part of the new model, if it is still there
    const Selection before = *selection_;
    selection_.reset();
    select(before.type, before.name);
  }
}

void ViewerModel::listFiles() {
  constexpr size_t kMostFiles = 5000;
  files_.clear();
  if (!session_) return;
  const auto root = session_->project().root();
  std::error_code error;
  std::filesystem::recursive_directory_iterator at(
      root, std::filesystem::directory_options::skip_permission_denied, error);
  for (; !error && at != std::filesystem::recursive_directory_iterator(); at.increment(error)) {
    if (at->path().filename().string().starts_with('.')) {
      at.disable_recursion_pending();
    } else if (at->is_regular_file(error) && files_.size() < kMostFiles) {
      files_.push_back(at->path().lexically_relative(root).generic_string());
    }
  }
  std::sort(files_.begin(), files_.end());
}

void ViewerModel::showSource(const std::string& path, int line) {
  if (path != source_.path || line == 0) {
    source_ = Source();
    source_.path = path;
    try {
      const std::string content = session_->files().read(path).content;
      if (content.find('\0') != std::string::npos) throw ToolError("This is not a text file.");
      source_.lines = splitLines(content);
    } catch (const std::exception& e) {
      source_.problem = e.what();
    }
  }
  source_.scrollTo = line;
}

void ViewerModel::select(const std::string& type, const std::string& name) {
  if (!compiled_) return;
  const mjModel* m = compiled_->model.get();
  try {
    Selection chosen{type, name, engine::elementJson(*compiled_, type, name), 0};
    const int id = engine::findId(m, engine::objectType(type), name);
    if (type == "body") chosen.body = id;
    if (type == "joint") chosen.body = m->jnt_bodyid[id];
    if (type == "geom") chosen.body = m->geom_bodyid[id];
    if (type == "site") chosen.body = m->site_bodyid[id];
    selection_ = std::move(chosen);
  } catch (const ToolError&) {
    selection_.reset();  // it is not in this model
  }
}

void ViewerModel::modelUsed(EngineSession& session,
                            const std::shared_ptr<const engine::Compiled>& compiled) {
  if (&session == session_) show(compiled);
}

void ViewerModel::viewChanged(EngineSession& session) {
  if (&session == session_) ownCamera_.reset();
}

void ViewerModel::runAdvanced(EngineSession& session, const engine::Run& run, const mjData* data) {
  if (&session != session_ || run.compiled != compiled_) return;
  playback_.run.reset();
  playback_.playing = false;
  plot_ = Plot();
  mjData* mine = data_.get();
  engine::guarded("showing the run", [&] { mjv_copyData(mine, run.model(), data); });
  ++liveTurns_;
  if (turn_) turn_();
}

void ViewerModel::runFinished(EngineSession& session) {
  if (&session != session_) return;
  const auto& run = session.run();
  show(run->compiled);
  playback_ = Playback{run, 0, playback_.speed, true, 0};
  showSample(0);
  startPlot();
  addNews("Plots", false);
}

void ViewerModel::showSample(size_t sample) {
  playback_.run->restore(data_.get(), sample);
  playback_.sample = sample;
}

void ViewerModel::play(bool playing) {
  if (!playback_.run) return;
  if (playing && playback_.time >= playback_.run->times.back()) seek(0);
  playback_.playing = playing;
}

void ViewerModel::seek(double time) {
  if (!playback_.run) return;
  playback_.time = std::clamp(time, 0.0, playback_.run->times.back());
  const size_t sample = playback_.run->nearest(playback_.time);
  if (sample != playback_.sample) showSample(sample);
}

void ViewerModel::advance(double seconds) {
  if (playback_.playing) {
    seek(playback_.time + seconds * playback_.speed);
    if (playback_.time >= playback_.run->times.back()) playback_.playing = false;
  }
  const auto start = std::chrono::steady_clock::now();
  while (plot_.next < plot_.samples.size() &&
         std::chrono::steady_clock::now() - start < std::chrono::milliseconds(4)) {
    const engine::Run& run = *playback_.run;
    run.restore(plotData_.get(), plot_.samples[plot_.next++]);
    for (size_t i = 0; i < plot_.signals.size(); ++i) {
      plot_.values[i].push_back(
          static_cast<float>(plot_.signals[i].read(run.model(), plotData_.get())));
    }
  }
}

const std::vector<std::string>& ViewerModel::plotKinds() {
  static const std::vector<std::string> kKinds{"Joint positions", "Joint speeds", "Actuator forces",
                                               "Sensors", "Energy"};
  return kKinds;
}

size_t ViewerModel::plotIndex() const {
  const auto at = std::lower_bound(plot_.samples.begin(), plot_.samples.end(), playback_.sample);
  return static_cast<size_t>(at - plot_.samples.begin());
}

void ViewerModel::choosePlot(const std::string& kind) {
  if (kind == plotKind_) return;
  plotKind_ = kind;
  startPlot();
}

void ViewerModel::startPlot() {
  constexpr size_t kMostSignals = 12;
  plot_ = Plot();
  if (!playback_.run) return;
  const engine::Run& run = *playback_.run;
  const mjModel* m = run.model();
  nlohmann::json names = nlohmann::json::array();
  if (plotKind_ == "Energy") {
    names = {"energy.total", "energy.kinetic", "energy.potential"};
  } else if (plotKind_ == "Actuator forces") {
    for (int i = 0; i < m->nactuator; ++i) {
      names.push_back("actuator:" + engine::nameOf(m, mjOBJ_ACTUATOR, i) + ".force");
    }
  } else if (plotKind_ == "Sensors") {
    for (int i = 0; i < m->nsensor; ++i) {
      names.push_back("sensor:" + engine::nameOf(m, mjOBJ_SENSOR, i));
    }
  } else {
    const std::string field = plotKind_ == "Joint speeds" ? ".velocity" : ".position";
    for (int i = 0; i < m->njnt; ++i) {
      if (m->jnt_type[i] == mjJNT_HINGE || m->jnt_type[i] == mjJNT_SLIDE) {
        names.push_back("joint:" + engine::nameOf(m, mjOBJ_JOINT, i) + field);
      }
    }
  }
  if (names.empty()) return;
  plot_.signals = engine::parseSignals(m, names);
  if (plot_.signals.size() > kMostSignals) plot_.signals.resize(kMostSignals);
  plot_.values.resize(plot_.signals.size());
  const size_t count = run.samples(), points = std::min(count, kPlotPoints);
  for (size_t i = 0; i < points; ++i) {
    plot_.samples.push_back(points < 2 ? 0 : i * (count - 1) / (points - 1));
  }
  plotData_ = engine::makeData(m);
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
  if (&session != session_) return;
  addNews("Changes", false);
  listFiles();
  if (content) {
    addNews("Source", false);
    showSource(change.path);
    if (content->hunk && !content->created) {
      source_.firstMarked = static_cast<int>(content->hunk->startLine);
      source_.lastMarked = source_.firstMarked + static_cast<int>(content->hunk->added.size()) - 1;
      source_.scrollTo = source_.firstMarked;
    }
  } else if (change.path == source_.path) {
    showSource(change.path);
  }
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
  if (result.isError) addNews("Activity", true);
  auto& calls = historyOf(session_).calls;
  calls.push_back(std::move(call));
  trim(&calls, kMostEntries);
}

const std::deque<LogMessage>& ViewerModel::messages() {
  for (auto& message : MessageLog::instance().since(lastMessage_)) {
    lastMessage_ = message.seq;
    addNews("Messages", message.severity == "error");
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

void ViewerModel::addNews(const std::string& panel, bool error) {
  News& news = news_[panel];
  news = std::max(news, error ? News::kError : News::kNew);
}

ViewerModel::News ViewerModel::news(const std::string& panel) const {
  const auto known = news_.find(panel);
  return known == news_.end() ? News::kNone : known->second;
}

View ViewerModel::view() const {
  View view = session_ ? session_->view() : View();
  view.options.contacts |= ownContacts;
  view.options.contactForces |= ownForces;
  return view;
}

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
  j["files"] = files_;
  j["source"] = {{"path", source_.path},
                 {"lines", source_.lines.size()},
                 {"marked", {source_.firstMarked, source_.lastMarked}},
                 {"problem", source_.problem}};
  j["selection"] = nullptr;
  if (selection_) {
    j["selection"] = {{"type", selection_->type},
                      {"name", selection_->name},
                      {"body", selection_->body},
                      {"properties", selection_->properties}};
  }
  j["paused"] = paused;
  j["liveTurns"] = liveTurns_;
  if (data_) j["qpos"] = engine::numbers(data_->qpos, compiled_->model->nq);
  j["playback"] = nullptr;
  if (playback_.run) {
    j["playback"] = {
        {"timeS", playback_.time},      {"sampleTimeS", playback_.run->times[playback_.sample]},
        {"shownTimeS", data_->time},    {"endS", playback_.run->times.back()},
        {"playing", playback_.playing}, {"speed", playback_.speed}};
  }
  j["plot"] = nlohmann::json::array();
  for (size_t i = 0; i < plot_.signals.size(); ++i) {
    j["plot"].push_back(
        {{"signal", plot_.signals[i].name},
         {"points", plot_.values[i].size()},
         {"now", plotIndex() < plot_.values[i].size() ? plot_.values[i][plotIndex()] : 0}});
  }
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
