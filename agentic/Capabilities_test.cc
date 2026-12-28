// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/Capabilities.h"

#include "agentic/testing/Expect.h"

#include <set>
#include <string>

#include "agentic/protocol/Registry.h"

using mcp::parseCapabilitiesOff;
using Names = std::set<std::string>;

TEST(Capabilities, AGENTICCAPABILITIESOFFParsing) {
  REQUIRE(parseCapabilitiesOff("") == Names{});
  REQUIRE(parseCapabilitiesOff("network") == Names{"network"});
  REQUIRE(parseCapabilitiesOff("code") == Names{"code"});
  REQUIRE(parseCapabilitiesOff(" network , code ") == Names{"code", "network"});
  // Empty and unknown names are ignored; names are case-sensitive.
  REQUIRE(parseCapabilitiesOff(",,network,,") == Names{"network"});
  REQUIRE(parseCapabilitiesOff("network,foo") == Names{"network"});
  REQUIRE(parseCapabilitiesOff("foo,NETWORK") == Names{});
}

TEST(Capabilities, ApplyCapabilitiesRemovesTheNetworkTools) {
  const auto makeRegistry = [] {
    mcp::ToolRegistry tools;
    for (const char* name :
         {"status", "library_install", "library_registry_add", "library_catalog", "docs_update",
          "library_remove", "library_registry_list", "docs_search"}) {
      tools.add(
          mcp::ToolDef{name, "", {}, [](const mcp::json&) { return mcp::ToolResult::text(""); }});
    }
    return tools;
  };

  {
    auto tools = makeRegistry();
    mcp::applyCapabilities(tools, {});
    REQUIRE(tools.size() == 8);
  }
  {
    auto tools = makeRegistry();
    mcp::applyCapabilities(tools, {"code"});
    REQUIRE(tools.size() == 8);
  }
  {
    auto tools = makeRegistry();
    mcp::applyCapabilities(tools, {"network"});
    REQUIRE(tools.size() == 4);
    for (const char* name :
         {"library_install", "library_registry_add", "library_catalog", "docs_update"}) {
      REQUIRE(tools.find(name) == nullptr);
    }
    for (const char* name : {"status", "library_remove", "library_registry_list", "docs_search"}) {
      REQUIRE(tools.find(name) != nullptr);
    }
  }
}

TEST(Capabilities, ToolRegistryRemove) {
  mcp::ToolRegistry tools;
  tools.add(mcp::ToolDef{"a", "", {}, [](const mcp::json&) { return mcp::ToolResult::text(""); }});
  tools.remove("missing");
  REQUIRE(tools.size() == 1);
  tools.remove("a");
  REQUIRE(tools.size() == 0);
  REQUIRE(tools.listJson().empty());
}
