// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/session/EngineSession.h"

#include <string>

namespace mcp {

nlohmann::json EngineSession::status() const {
  return nlohmann::json{{"changes", changes_.lastSeq()}};
}

void EngineSession::fileWritten(const FileChange& change) {
  std::string detail;
  if (change.created) {
    detail = "created";
  } else if (change.hunk) {
    detail = "lines " + std::to_string(change.hunk->startLine) + " (-" +
             std::to_string(change.hunk->removed.size()) + " +" +
             std::to_string(change.hunk->added.size()) + ")";
  }
  const Change& entry = changes_.add("written", change.path, detail);
  if (observer_) observer_->filesChanged(*this, entry, &change);
}

void EngineSession::filesChanged(const std::string& kind, const std::string& path,
                                 const std::string& detail) {
  const Change& entry = changes_.add(kind, path, detail);
  if (observer_) observer_->filesChanged(*this, entry, nullptr);
}

}  // namespace mcp
