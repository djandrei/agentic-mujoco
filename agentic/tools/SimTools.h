// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>

#include "agentic/protocol/Registry.h"
#include "agentic/session/SessionManager.h"

namespace mcp {

void registerSimTools(ToolRegistry& tools, SessionManager& sessions);

// A model at one moment: in a pose, or during the last run when the arguments
// hold {"pose": {"runTimeS": ...}}.
struct Moment {
  std::shared_ptr<const engine::Compiled> compiled;
  std::shared_ptr<const engine::Run> run;  // null for a pose
  engine::DataPtr data;
  const mjModel* model() const { return run ? run->model() : compiled->model.get(); }
};
Moment momentOf(EngineSession& session, const json& arguments);
// poseSchema() with runTimeS.
json momentSchema(const std::string& description);

// Starting speeds by joint, as setVelocity() takes them.
json velocitySchema();

// The limit on the length of a run, for descriptions of `durationS`.
std::string mostStepsText();

// The last run. Throws ToolError when there is none.
std::shared_ptr<const engine::Run> lastRun(EngineSession& session);
// The controllers of a call: from `controllers`, `controllersFile` or both.
json controllersOf(EngineSession& session, const json& arguments);

}  // namespace mcp
