// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

#include "agentic/engine/CompileEngine.h"
#include "agentic/session/EngineSession.h"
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

  // The model on screen, or null.
  const std::shared_ptr<const engine::Compiled>& compiled() const { return compiled_; }
  mjData* data() const { return data_.get(); }
  // The agent's camera and options.
  View view() const;

  // The person's own camera, until the agent sets its camera again.
  std::optional<Placement>& ownCamera() { return ownCamera_; }

  nlohmann::json toJson() const;

 private:
  void show(const std::shared_ptr<const engine::Compiled>& compiled);

  EngineSession* session_ = nullptr;
  std::shared_ptr<const engine::Compiled> compiled_;
  engine::DataPtr data_;
  std::optional<Placement> ownCamera_;
};

}  // namespace mcp
