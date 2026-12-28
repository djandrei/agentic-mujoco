// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/BuildInfo.h"

#include <mujoco/mujoco.h>

#include <string>

#include "agentic/BuildConfig.h"

namespace mcp {

std::string serverName() { return "agentic-mujoco"; }

std::string serverVersion() { return AGENTIC_VERSION; }

std::string serverCommit() { return AGENTIC_COMMIT; }

std::string mujocoVersion() { return mj_versionString(); }

std::string protocolVersion() { return "2025-06-18"; }

}  // namespace mcp
