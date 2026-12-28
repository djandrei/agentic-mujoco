// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>

#include <nlohmann/json.hpp>

#include "agentic/session/ChangeLog.h"
#include "agentic/session/FileStore.h"
#include "agentic/session/Project.h"
#include "agentic/session/SessionObserver.h"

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

  void setObserver(SessionObserver* observer) { observer_ = observer; }

  // Session fields of the `status` tool.
  nlohmann::json status() const;

  // Called by the tools after they changed the project's files.
  void fileWritten(const FileChange& change);
  void filesChanged(const std::string& kind, const std::string& path,
                    const std::string& detail = "");

 private:
  std::shared_ptr<Project> project_;
  FileStore files_;
  ChangeLog changes_;
  SessionObserver* observer_ = nullptr;
};

}  // namespace mcp
