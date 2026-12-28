// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "agentic/BuildInfo.h"
#include "agentic/app/Headless.h"
#include "agentic/app/Options.h"

int main(int argc, char** argv) {
  try {
    const mcp::Options options = mcp::parseOptions(std::vector<std::string>(argv + 1, argv + argc));
    if (options.help) {
      std::cout << mcp::usage();
      return 0;
    }
    if (options.version) {
      std::cout << mcp::serverName() << " " << mcp::serverVersion() << " (" << mcp::serverCommit()
                << "), MuJoCo " << mcp::mujocoVersion() << "\n";
      return 0;
    }
    return mcp::runHeadless(options);
  } catch (const mcp::OptionsError& e) {
    std::cerr << "agentic-mujoco: " << e.what() << "\n";
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "agentic-mujoco: " << e.what() << "\n";
    return 1;
  }
}
