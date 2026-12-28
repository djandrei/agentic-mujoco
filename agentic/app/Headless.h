// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/app/Options.h"

namespace mcp {

// Serves over stdio or HTTP without a window until end of input, SIGINT or
// SIGTERM. Returns the process's exit code.
int runHeadless(const Options& options);

}  // namespace mcp
