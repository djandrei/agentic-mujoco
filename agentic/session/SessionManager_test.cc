// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/session/SessionManager.h"

#include "agentic/testing/Expect.h"
#include <memory>

#include "agentic/protocol/Registry.h"
#include "agentic/testing/TempDir.h"

using nlohmann::json;

namespace {}  // namespace

TEST(SessionManager, SessionManagerOpensAProjectOnceAndMakesItCurrent) {
  mcp::testing::TempDir tmp;
  mcp::SessionManager manager("fake");
  REQUIRE(manager.mode() == "fake");
  REQUIRE(manager.current() == nullptr);

  auto& first = manager.open(tmp.path);
  auto& again = manager.open(tmp.path.string() + "/.");
  REQUIRE(&first == &again);
  REQUIRE(manager.sessions().size() == 1);
  REQUIRE(manager.current() == &first);
  REQUIRE(first.project().root() == std::filesystem::canonical(tmp.path));
  REQUIRE(std::filesystem::exists(first.project().configPath()));
}

TEST(SessionManager, SessionManagerResolvesTheProjectArgument) {
  mcp::testing::TempDir a;
  mcp::testing::TempDir b;
  mcp::SessionManager manager("fake");
  ASSERT_THROW(manager.resolve(json::object()), mcp::ToolError);

  auto& sa = manager.open(a.path);
  auto& sb = manager.open(b.path);
  REQUIRE(manager.current() == &sb);
  REQUIRE(&manager.resolve(json::object()) == &sb);
  REQUIRE(&manager.resolve(json{{"project", sa.project().id()}}) == &sa);
  REQUIRE(manager.current() == &sa);  // resolving by argument switches the current project
  REQUIRE(&manager.resolve(json{{"project", b.path.string()}}) == &sb);
  ASSERT_THROW(manager.resolve(json{{"project", "/nonexistent/project"}}), mcp::ToolError);
}

TEST(SessionManager, SessionManagerClosesSessionsAndRejectsBadFolders) {
  mcp::testing::TempDir a;
  mcp::testing::TempDir b;
  mcp::SessionManager manager("fake");
  auto& sa = manager.open(a.path);
  manager.open(b.path);
  manager.close(sa.project().id());
  REQUIRE(manager.sessions().size() == 1);
  REQUIRE(manager.current() != nullptr);
  REQUIRE(manager.find(a.path.string()) == nullptr);

  ASSERT_THROW(manager.open(a.path / "missing"), mcp::ToolError);
}
