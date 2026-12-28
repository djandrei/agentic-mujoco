// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/app/Application.h"

#include <csignal>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "agentic/BuildInfo.h"
#include "agentic/Capabilities.h"
#include "agentic/engine/EngineGuard.h"
#include "agentic/protocol/CallContext.h"
#include "agentic/session/MessageLog.h"
#include "agentic/tools/AllTools.h"
#include "agentic/tools/CoreTools.h"
#include "agentic/view/CaptureEngine.h"
#include "agentic/transport/TokenFile.h"

namespace mcp {

Application::Application(const std::string& mode, const Options& options) : sessions_(mode) {
  engine::installLogHandler([](const engine::EngineMessage& message) {
    LogMessage entry;
    entry.severity = message.level >= mjLOG_ERROR ? "error" : "warning";
    entry.source = "engine";
    entry.text = message.text;
    MessageLog::instance().record(std::move(entry));
  });
  if (options.requireCapture) {
    if (const std::string problem = CaptureEngine::problem(); !problem.empty()) {
      throw std::runtime_error("--require-capture: pictures cannot be drawn: " + problem);
    }
  }
  registerAllTools(tools_, resources_, prompts_, sessions_);
  applyCapabilities(tools_, capabilitiesOff());
  server_ =
      std::make_unique<Server>(ServerInfo{serverName(), serverVersion(), serverInstructions()},
                               tools_, resources_, prompts_);
  if (!options.project.empty()) sessions_.open(options.project);
}

Application::~Application() = default;

void startHttp(HttpTransport& transport, const Options& options, const std::string& token) {
  transport.start();
  std::string error;
  if (!options.tokenFile.empty() && !writeTokenFile(options.tokenFile, token, &error)) {
    transport.stop();
    throw std::runtime_error("cannot write token file: " + error);
  }
  std::cerr << "agentic-mujoco: MCP server listening on " << transport.url() << "\n";
  if (options.tokenFile.empty()) {
    std::cerr << "agentic-mujoco: bearer token " << token << "\n"
              << "agentic-mujoco: claude mcp add --transport http mujoco " << transport.url()
              << " --header \"Authorization: Bearer " << token << "\"\n";
  } else {
    // The token stays out of stderr, which often ends up in shared logs.
    std::cerr << "agentic-mujoco: bearer token written to " << options.tokenFile << "\n"
              << "agentic-mujoco: "
              << claudeCommandWithTokenFile(transport.url(), options.tokenFile) << "\n";
  }
}

void installSignalHandlers() {
  const auto handler = [](int) { CallContext::requestStop(); };
  std::signal(SIGINT, handler);
  std::signal(SIGTERM, handler);
}

}  // namespace mcp
