// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>

#include "agentic/protocol/Schema.h"
#include "agentic/protocol/Server.h"
#include "agentic/session/SessionManager.h"
#include "agentic/testing/Expect.h"
#include "agentic/testing/TempDir.h"
#include "agentic/tools/AllTools.h"

namespace mcp::testing {

// Every tool of the server and an open, empty project. Calls go through the
// server, so arguments and replies are checked against the tools' schemas.
class ToolFixture : public ::testing::Test {
 protected:
  ToolFixture() {
    registerAllTools(tools, resources, prompts, sessions);
    server = std::make_unique<Server>(ServerInfo{"test", "1", ""}, tools, resources, prompts);
    server->handleMessage(json{{"jsonrpc", "2.0"},
                               {"id", 0},
                               {"method", "initialize"},
                               {"params", json{{"protocolVersion", "2025-06-18"}}}});
    sessions.open(folder.path);
  }

  EngineSession& session() { return *sessions.current(); }

  void write(const std::string& path, const std::string& content) {
    session().files().write(path, content);
  }

  // The whole result of a call.
  json result(const std::string& name, const json& arguments = json::object()) {
    const auto reply =
        server->handleMessage(json{{"jsonrpc", "2.0"},
                                   {"id", 1},
                                   {"method", "tools/call"},
                                   {"params", json{{"name", name}, {"arguments", arguments}}}});
    if (!reply || !reply->contains("result")) {
      throw std::logic_error(name + ": " + (reply ? reply->dump() : "no reply"));
    }
    const json& result = (*reply)["result"];
    const ToolDef* tool = tools.find(name);
    if (tool->outputSchema.is_object() && result.contains("structuredContent")) {
      const auto problem = schema::validate(tool->outputSchema, result["structuredContent"], name);
      EXPECT_FALSE(problem) << *problem;
    }
    return result;
  }

  // The structured reply of a call that must succeed.
  json call(const std::string& name, const json& arguments = json::object()) {
    const json r = result(name, arguments);
    if (r["isError"].get<bool>()) {
      throw std::logic_error(name + " failed: " + r["content"][0]["text"].get<std::string>());
    }
    return r.value("structuredContent", json());
  }

  // The message of a call that must fail.
  std::string failure(const std::string& name, const json& arguments = json::object()) {
    const json r = result(name, arguments);
    EXPECT_TRUE(r["isError"].get<bool>()) << name << " should have failed: " << r.dump();
    return r["content"][0]["text"].get<std::string>();
  }

  TempDir folder;
  ToolRegistry tools;
  ResourceRegistry resources;
  PromptRegistry prompts;
  SessionManager sessions{"headless"};
  std::unique_ptr<Server> server;
};

}  // namespace mcp::testing
