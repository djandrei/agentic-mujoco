// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>

namespace mcp {

// Name reported to MCP clients in the `initialize` result (serverInfo.name).
std::string serverName();

// The fork's release version, the commit it was built from, and MuJoCo's version.
std::string serverVersion();
std::string serverCommit();
std::string mujocoVersion();

// MCP protocol revision this server implements and offers during negotiation.
std::string protocolVersion();

}  // namespace mcp
