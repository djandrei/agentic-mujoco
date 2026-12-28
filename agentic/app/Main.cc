// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include <iostream>

#include "agentic/BuildInfo.h"

int main() {
  std::cout << mcp::serverName() << " " << mcp::serverVersion() << " (" << mcp::serverCommit()
            << "), MuJoCo " << mcp::mujocoVersion() << "\n";
  return 0;
}
