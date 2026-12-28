// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include "agentic/session/Project.h"
#include "agentic/session/EngineSession.h"

namespace mcp {

// Owns the open project sessions. One instance per process; `mode` is reported
// to clients ("headless" or "viewer").
class SessionManager {
 public:
  explicit SessionManager(std::string mode);

  // Reports what happens in every session, also in ones opened later.
  void setObserver(SessionObserver* observer);

  const std::string& mode() const { return mode_; }

  // Opens (or returns the already open) session for `dir`, creating the
  // project config when missing. Throws ToolError on failure.
  EngineSession& open(const std::filesystem::path& dir);
  void close(const std::string& id);

  std::vector<EngineSession*> sessions() const;
  EngineSession* find(const std::string& idOrPath) const;
  EngineSession* current() const { return current_; }
  // Called whenever the current session changes (open, resolve by argument,
  // close); the viewer follows the project of the last tool call.
  using CurrentChanged = std::function<void(EngineSession*)>;
  void setCurrentChanged(CurrentChanged callback) { currentChanged_ = std::move(callback); }

  // Picks the session a tool call refers to: args["project"] when given,
  // otherwise the current one. Throws ToolError when nothing applies.
  EngineSession& resolve(const nlohmann::json& args);

 private:
  std::string mode_;
  SessionObserver* observer_ = nullptr;
  void setCurrent(EngineSession* session);

  std::vector<std::unique_ptr<EngineSession>> sessions_;
  EngineSession* current_ = nullptr;
  CurrentChanged currentChanged_;
};

}  // namespace mcp
