// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "agentic/engine/CompileEngine.h"
#include "agentic/engine/Signals.h"
#include "agentic/engine/SimEngine.h"
#include "agentic/protocol/Registry.h"
#include "agentic/session/EngineSession.h"
#include "agentic/session/MessageLog.h"
#include "agentic/session/SessionObserver.h"
#include "agentic/view/View.h"

namespace mcp {

// What the viewer shows, without anything about how it is drawn. It follows the
// session of the last tool call. Nothing here changes a session: what the person
// does stays in this object.
class ViewerModel : public SessionObserver {
 public:
  // Follows this session; null when no project is open.
  void follow(EngineSession* session);
  EngineSession* session() const { return session_; }

  void modelUsed(EngineSession& session,
                 const std::shared_ptr<const engine::Compiled>& compiled) override;
  void viewChanged(EngineSession& session) override;
  void filesChanged(EngineSession& session, const Change& change,
                    const FileChange* content) override;

  void runAdvanced(EngineSession& session, const engine::Run& run, const mjData* data) override;
  void runFinished(EngineSession& session) override;
  // Called after runAdvanced() has taken over the state, to draw it.
  void setTurn(std::function<void()> turn) { turn_ = std::move(turn); }

  // The last run, replayed. Everything here is the person's own.
  struct Playback {
    std::shared_ptr<const engine::Run> run;  // null: the model stands still
    double time = 0;
    double speed = 1;
    bool playing = false;
    size_t sample = 0;  // the one on screen
  };
  const Playback& playback() const { return playback_; }
  void play(bool playing);
  void setSpeed(double speed) { playback_.speed = speed; }
  void seek(double time);
  // Lets this much real time pass, and works on the plots for a few
  // milliseconds.
  void advance(double seconds);
  // Whether the next frame will differ without any event.
  bool animating() const { return playback_.playing || plot_.next < plot_.samples.size(); }

  // Signals over the whole run, read bit by bit so that the window stays quick.
  struct Plot {
    std::vector<engine::SignalReader> signals;
    std::vector<size_t> samples;             // of the run, at most kPlotPoints
    std::vector<std::vector<float>> values;  // one list for each signal
    size_t next = 0;                         // how many samples are read
  };
  const Plot& plot() const { return plot_; }
  // The point of the plots that belongs to the moment on screen.
  size_t plotIndex() const;
  static const std::vector<std::string>& plotKinds();
  void choosePlot(const std::string& kind);
  const std::string& plotKind() const { return plotKind_; }

  // Shown on top of what the agent chose to show.
  bool ownContacts = false, ownForces = false;

  // Around every tool call.
  void callStarted(const std::string& tool) { running_ = tool; }
  void callFinished(const std::string& tool, const nlohmann::json& arguments,
                    const ToolResult& result, double millis);
  // The call that runs now, or "".
  const std::string& running() const { return running_; }

  struct Call {
    std::string time;  // local, hh:mm:ss
    std::string tool;
    std::string arguments;  // shortened
    std::string error;      // empty when it succeeded
    double millis = 0;
  };
  struct ShownChange {
    Change change;
    std::optional<LineHunk> hunk;
  };
  // Kept for each project, since the agent may go back to one.
  struct History {
    std::deque<Call> calls;
    std::deque<ShownChange> changes;
  };
  const History& history() const;
  // The newest messages of the engine and of model_check.
  const std::deque<LogMessage>& messages();

  // Every file of the project, relative to it; hidden ones are left out.
  const std::vector<std::string>& files() const { return files_; }

  // The file in the source panel: the one the agent wrote last, or the one the
  // person chose.
  struct Source {
    std::string path;
    std::vector<std::string> lines;
    int firstMarked = 0, lastMarked = -1;  // 1-based; what the agent changed
    int scrollTo = 0;                      // a line to show, once
    std::string problem;                   // why it cannot be shown
  };
  Source& source() { return source_; }
  void showSource(const std::string& path, int line = 0);

  // model_tree of the model on screen.
  const nlohmann::json& tree() const { return tree_; }
  // The part that the person chose: its type and name, or empty.
  struct Selection {
    std::string type, name;
    nlohmann::json properties;
    int body = 0;  // to highlight
  };
  const std::optional<Selection>& selection() const { return selection_; }
  void select(const std::string& type, const std::string& name);
  void deselect() { selection_.reset(); }

  // Panels with something new, which show a dot while they are hidden.
  enum class News { kNone, kNew, kError };
  News news(const std::string& panel) const;
  void seen(const std::string& panel) { news_.erase(panel); }

  // While paused every tool call fails, except those that only tell the state.
  bool paused = false;
  std::optional<std::string> refusal(const std::string& tool) const;

  // The model on screen, or null.
  const std::shared_ptr<const engine::Compiled>& compiled() const { return compiled_; }
  mjData* data() const { return data_.get(); }
  // The agent's camera and options.
  View view() const;

  // The person's own camera, until the agent sets its camera again.
  std::optional<Placement>& ownCamera() { return ownCamera_; }

  nlohmann::json toJson();

 private:
  static constexpr size_t kMostEntries = 1000;

  History& historyOf(const EngineSession* session);
  void listFiles();
  void addNews(const std::string& panel, bool error);
  static constexpr size_t kPlotPoints = 1000;

  void showSample(size_t sample);
  void startPlot();
  void show(const std::shared_ptr<const engine::Compiled>& compiled);

  EngineSession* session_ = nullptr;
  std::shared_ptr<const engine::Compiled> compiled_;
  engine::DataPtr data_;
  std::optional<Placement> ownCamera_;
  std::vector<std::string> files_;
  Source source_;
  nlohmann::json tree_;
  std::optional<Selection> selection_;
  std::string running_;
  std::map<std::string, News> news_;
  std::function<void()> turn_;
  Playback playback_;
  Plot plot_;
  engine::DataPtr plotData_;
  std::string plotKind_ = plotKinds().front();
  long liveTurns_ = 0;
  std::map<std::string, History> histories_;  // by project folder; "" before one is open
  std::deque<LogMessage> messages_;
  std::uint64_t lastMessage_ = 0;
};

}  // namespace mcp
