// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string_view>

// Files that are built into the program (see agentic_embed() in CMakeLists.txt).
namespace mcp::embedded {

std::string_view menagerie();  // agentic/library/menagerie.json
std::string_view hosts();      // agentic/hosts.json
std::string_view manual();     // made by agentic/docs/make_manual.py
// agentic/docs/guides/
std::string_view guideFirstRobot();
std::string_view guideChoosingMotors();
std::string_view guideFixingInstability();
std::string_view guideCadParts();
std::string_view guideBalancing();

}  // namespace mcp::embedded
