// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/AllTools.h"

#include "agentic/tools/CheckTools.h"
#include "agentic/tools/CoreTools.h"
#include "agentic/tools/DocsTools.h"
#include "agentic/tools/EditTools.h"
#include "agentic/tools/FileTools.h"
#include "agentic/tools/LibraryTools.h"
#include "agentic/tools/ModelTools.h"
#include "agentic/tools/SimTools.h"
#include "agentic/tools/ViewTools.h"

namespace mcp {

void registerAllTools(ToolRegistry& tools, ResourceRegistry& /*resources*/, PromptRegistry& prompts,
                      SessionManager& sessions) {
  registerCoreTools(tools, sessions);
  registerFileTools(tools, sessions);
  registerModelTools(tools, sessions);
  registerEditTools(tools, sessions);
  registerViewTools(tools, sessions);
  registerSimTools(tools, sessions);
  registerCheckTools(tools, sessions);
  registerLibraryTools(tools, sessions);
  registerDocsTools(tools, prompts);
}

}  // namespace mcp
