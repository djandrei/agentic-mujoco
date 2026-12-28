// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/app/Options.h"

namespace mcp {

// Whether a window can be expected to open.
bool hasDisplay();

// Opens the viewer and serves over HTTP until the window is closed, or SIGINT
// or SIGTERM. Returns the process's exit code.
int runViewer(const Options& options);

}  // namespace mcp
