// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <map>
#include <memory>
#include <string>

#include <nlohmann/json.hpp>

#include "agentic/engine/CompileEngine.h"
#include "agentic/engine/SimEngine.h"
#include "agentic/session/ChangeLog.h"
#include "agentic/session/FileStore.h"
#include "agentic/session/Project.h"
#include "agentic/session/SessionObserver.h"
#include "agentic/view/View.h"

namespace mcp {

// One open project and everything the tools remember about it. The only
// session type: headless and viewer mode differ in the observer.
class EngineSession {
 public:
  explicit EngineSession(std::shared_ptr<Project> project)
      : project_(std::move(project)), files_(*project_) {}
  EngineSession(const EngineSession&) = delete;
  EngineSession& operator=(const EngineSession&) = delete;

  Project& project() { return *project_; }
  const Project& project() const { return *project_; }
  FileStore& files() { return files_; }
  const ChangeLog& changes() const { return changes_; }

  // From where and how the agent's pictures are taken.
  const View& view() const { return view_; }
  void setView(const View& view) { view_ = view; }

  // The last run, or null.
  const std::shared_ptr<const engine::Run>& run() const { return run_; }
  // Called by the tools about every 30 ms of a run, and with the finished one.
  void runAdvanced(const engine::Run& run, const mjData* data);
  void setRun(std::shared_ptr<const engine::Run> run);

  void setObserver(SessionObserver* observer) { observer_ = observer; }

  // Session fields of the `status` tool.
  nlohmann::json status() const;

  // The compiled model of a file, compiled again when a file it uses has
  // changed. The result may be a failure; model() throws that instead.
  std::shared_ptr<const engine::Compiled> compile(const std::string& file);
  std::shared_ptr<const engine::Compiled> model(const std::string& file);

  // Called by the tools after they changed the project's files.
  void fileWritten(const FileChange& change);
  void filesChanged(const std::string& kind, const std::string& path,
                    const std::string& detail = "");

 private:
  std::shared_ptr<Project> project_;
  FileStore files_;
  ChangeLog changes_;
  View view_;
  std::shared_ptr<const engine::Run> run_;
  // by path; a few, because a design often has several models
  std::map<std::string, std::shared_ptr<const engine::Compiled>> models_;
  SessionObserver* observer_ = nullptr;
};

}  // namespace mcp
