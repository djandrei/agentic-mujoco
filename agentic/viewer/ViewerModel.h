// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

#include "agentic/engine/CompileEngine.h"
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
  void show(const std::shared_ptr<const engine::Compiled>& compiled);

  EngineSession* session_ = nullptr;
  std::shared_ptr<const engine::Compiled> compiled_;
  engine::DataPtr data_;
  std::optional<Placement> ownCamera_;
  std::string running_;
  std::map<std::string, History> histories_;  // by project folder; "" before one is open
  std::deque<LogMessage> messages_;
  std::uint64_t lastMessage_ = 0;
};

}  // namespace mcp
