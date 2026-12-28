// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "agentic/protocol/Registry.h"

namespace mcp {

// docs_search, docs_page, docs_element, docs_status, and the prompts.
void registerDocsTools(ToolRegistry& tools, PromptRegistry& prompts);

}  // namespace mcp
