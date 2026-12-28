// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/session/EngineSession.h"

#include <memory>
#include <string>
#include <utility>

namespace mcp {

nlohmann::json EngineSession::status() const {
  return nlohmann::json{{"changes", changes_.lastSeq()}};
}

std::shared_ptr<const engine::Compiled> EngineSession::compile(const std::string& file) {
  constexpr size_t kModelsKept = 4;
  const auto known = models_.find(file);
  if (known != models_.end() && known->second->ok() && !known->second->isStale(*project_)) {
    if (observer_) observer_->modelUsed(*this, known->second);
    return known->second;
  }
  auto compiled = std::make_shared<const engine::Compiled>(engine::compileModel(*project_, file));
  if (known == models_.end() && models_.size() >= kModelsKept) models_.clear();
  models_[file] = compiled;
  if (observer_) observer_->modelUsed(*this, compiled);
  return compiled;
}

std::shared_ptr<const engine::Compiled> EngineSession::model(const std::string& file) {
  auto compiled = compile(file);
  if (!compiled->ok()) throw compiled->error();
  return compiled;
}

void EngineSession::setView(const View& view) {
  view_ = view;
  if (observer_) observer_->viewChanged(*this);
}

void EngineSession::runAdvanced(const engine::Run& run, const mjData* data) {
  if (observer_) observer_->runAdvanced(*this, run, data);
}

void EngineSession::setRun(std::shared_ptr<const engine::Run> run) {
  run_ = std::move(run);
  if (observer_) observer_->runFinished(*this);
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
