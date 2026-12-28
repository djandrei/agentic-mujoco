// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>

#include "agentic/app/Options.h"
#include "agentic/protocol/Registry.h"
#include "agentic/protocol/Server.h"
#include "agentic/session/SessionManager.h"
#include "agentic/transport/HttpTransport.h"

namespace mcp {

// Everything both launch modes share: the registries with every tool, and the
// server. `mode` is "headless" or "viewer".
class Application {
 public:
  // Opens options.project when it is given; throws when that is impossible.
  Application(const std::string& mode, const Options& options);
  ~Application();

  Server& server() { return *server_; }
  SessionManager& sessions() { return sessions_; }
  ToolRegistry& tools() { return tools_; }

 private:
  SessionManager sessions_;
  ToolRegistry tools_;
  ResourceRegistry resources_;
  PromptRegistry prompts_;
  std::unique_ptr<Server> server_;
};

// Starts the HTTP transport, writes the token file and prints how to connect.
// Throws std::runtime_error.
void startHttp(HttpTransport& transport, const Options& options, const std::string& token);

// SIGINT and SIGTERM set CallContext::stopRequested().
void installSignalHandlers();

}  // namespace mcp
