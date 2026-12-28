// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/CoreTools.h"

#include <chrono>
#include <cstdlib>
#include <string>
#include <thread>
#include <utility>

#include "agentic/BuildInfo.h"
#include "agentic/Capabilities.h"
#include "agentic/protocol/CallContext.h"

namespace mcp {

std::string serverInstructions() {
  return "Agentic-MuJoCo gives you control of the MuJoCo physics engine.";
}

namespace {

json noArguments() {
  return json{{"type", "object"}, {"properties", json::object()}, {"additionalProperties", false}};
}

// Tools for the end-to-end tests, registered only with AGENTIC_TEST_HOOKS=1.
void registerTestHooks(ToolRegistry& tools) {
  tools.add(ToolDef{
      "test_sleep", "Test only: wait, reporting progress, until done or cancelled.",
      json{{"type", "object"},
           {"properties", json{{"seconds", json{{"type", "number"}}}}},
           {"required", json::array({"seconds"})}},
      [](const json& args) {
        const double total = args["seconds"].get<double>();
        const auto start = std::chrono::steady_clock::now();
        double passed = 0;
        while (passed < total && !CallContext::isCancelled()) {
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          passed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
          CallContext::reportProgress(passed, total);
        }
        return ToolResult::data(json{{"cancelled", CallContext::isCancelled()}});
      },
      hints::kReads});
}

}  // namespace

bool testHooksEnabled() {
  const char* value = std::getenv("AGENTIC_TEST_HOOKS");
  return value && std::string(value) == "1";
}

void registerCoreTools(ToolRegistry& tools, std::string mode) {
  tools.add(ToolDef{"version", "Report the versions of this server, of MuJoCo and of the protocol.",
                    noArguments(),
                    [](const json&) {
                      return ToolResult::data(json{{"server", serverName()},
                                                   {"version", serverVersion()},
                                                   {"commit", serverCommit()},
                                                   {"mujoco", mujocoVersion()},
                                                   {"protocolVersion", protocolVersion()}});
                    },
                    hints::kReads});

  tools.add(ToolDef{
      "status", "Report the run mode and which capabilities are switched off.", noArguments(),
      [mode = std::move(mode)](const json&) {
        return ToolResult::data(json{{"mode", mode}, {"capabilitiesOff", capabilitiesOff()}});
      },
      hints::kReads});

  if (testHooksEnabled()) registerTestHooks(tools);
}

}  // namespace mcp
