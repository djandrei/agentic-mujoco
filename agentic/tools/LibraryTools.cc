// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/LibraryTools.h"

#include <string>

#include "agentic/library/Catalogue.h"
#include "agentic/library/Library.h"
#include "agentic/tools/ToolArgs.h"

namespace mcp {

using library::Catalogue;
using library::Library;

void registerLibraryTools(ToolRegistry& tools, SessionManager& sessions) {
  tools.add(ToolDef{
      "library_catalog",
      "List ready-made models of real robots that can be installed: arms, grippers, hands, legged "
      "and wheeled robots, drones and cameras from MuJoCo Menagerie. Search by words, such as "
      "\"arm\", a maker or a licence.",
      args::object({{"query", args::text("Words that must all occur. Default: everything.")}}),
      [](const json& a) {
        const Catalogue& catalogue = Catalogue::instance();
        json list = json::array();
        for (const auto* model : catalogue.search(a.value("query", ""))) {
          list.push_back(model->toJson());
        }
        return ToolResult::data(json{{"source", catalogue.source},
                                     {"commit", catalogue.commit},
                                     {"count", list.size()},
                                     {"models", list}});
      },
      hints::kReads});

  tools.add(ToolDef{
      "library_install",
      "Download a robot of the catalogue into libraries/NAME in the project, checking every file. "
      "Then open its scene.xml or another of `models`. To build on it, for example to give an arm "
      "your own gripper, copy its .xml file into the project, point the compiler's meshdir (and "
      "texturedir) at its assets folder, and edit the copy. Its licence applies to what you make "
      "with it.",
      args::object({{"project", args::project()},
                    {"name", args::text("Name from library_catalog.")},
                    {"replace", args::flag("Install again over an existing folder, and lose "
                                           "changes made in it.")}},
                   {"name"}),
      [&sessions](const json& a) {
        EngineSession& session = sessions.resolve(a);
        const json reply = Library(session.project())
                               .install(Catalogue::instance(), a["name"].get<std::string>(),
                                        a.value("replace", false));
        session.filesChanged("installed", reply["folder"].get<std::string>(),
                             "at " + reply["commit"].get<std::string>().substr(0, 9));
        return ToolResult::data(reply);
      },
      hints::kInstalls});

  tools.add(ToolDef{"library_installed",
                    "List the robots installed in the project, with source, commit and licence.",
                    args::object({{"project", args::project()}}),
                    [&sessions](const json& a) {
                      Library library(sessions.resolve(a).project());
                      return ToolResult::data(json{{"libraries", library.installed()}});
                    },
                    hints::kReads});

  tools.add(
      ToolDef{"library_files", "List the files of an installed robot.",
              args::object({{"project", args::project()},
                            {"name", args::text("Name from library_installed.")},
                            {"filter", args::text("Only paths that contain this, such as .xml.")}},
                           {"name"}),
              [&sessions](const json& a) {
                EngineSession& session = sessions.resolve(a);
                const std::string folder =
                    Library(session.project()).folderOf(a["name"].get<std::string>());
                const std::string filter = a.value("filter", "");
                json list = json::array();
                for (const auto& file : session.files().list(folder)) {
                  if (file.path.find(filter, folder.size() + 1) == std::string::npos) continue;
                  list.push_back(json{{"path", file.path}, {"size", file.size}});
                }
                return ToolResult::data(json{{"folder", folder}, {"files", list}});
              },
              hints::kReads});

  tools.add(ToolDef{"library_remove",
                    "Delete an installed robot from the project, with changes made in its folder.",
                    args::object({{"project", args::project()},
                                  {"name", args::text("Name from library_installed.")}},
                                 {"name"}),
                    [&sessions](const json& a) {
                      EngineSession& session = sessions.resolve(a);
                      Library library(session.project());
                      const std::string name = a["name"].get<std::string>();
                      const std::string folder = library.folderOf(name);
                      library.remove(name);
                      session.filesChanged("deleted", folder);
                      return ToolResult::data(json{{"removed", folder}});
                    },
                    hints::kReplacesFiles});
}

}  // namespace mcp
