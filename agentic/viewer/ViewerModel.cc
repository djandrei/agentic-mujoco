// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/ViewerModel.h"

#include <filesystem>
#include <memory>
#include <string>
#include <utility>

#include "agentic/engine/ModelInfo.h"

namespace mcp {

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

View ViewerModel::view() const { return session_ ? session_->view() : View(); }

nlohmann::json ViewerModel::toJson() const {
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
  return j;
}

}  // namespace mcp
