// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/CoreTools.h"

#include <chrono>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include "agentic/BuildInfo.h"
#include "agentic/Capabilities.h"
#include "agentic/Embedded.h"
#include "agentic/protocol/CallContext.h"
#include "agentic/session/MessageLog.h"
#include "agentic/tools/Output.h"
#include "agentic/tools/ToolArgs.h"
#include "agentic/view/CaptureEngine.h"

namespace mcp {

std::string serverInstructions() {
  return "Agentic-MuJoCo gives you control of the MuJoCo physics engine, to design and test robots "
         "and mechanisms. Work happens in a project: a folder opened with project_open, whose "
         "main model is main.xml unless project_set changes it. Models are ordinary MJCF files, "
         "in metres, kilograms and seconds. In them, orientations and the range, ref and springref "
         "of joints are in degrees unless the compiler element says angle=\"radian\"; all other "
         "angles, such as keyframes and actuator ranges, are always in radians. The tools take and "
         "give radians.\n"
         "A usual round: write the model with file_write, model_check it, view_capture it, sim_run "
         "it with controllers, then read sim_plot, sim_data and view_sequence. Change numbers with "
         "model_set. check_torque, check_reach, check_clearance and check_stability answer design "
         "questions, design_sweep compares variants, and library_install brings in real robots. "
         "docs_page guide/first-robot shows a complete example; docs_element describes any MJCF "
         "element.\n"
         "All paths are relative to the project and must stay inside it. Files on disk are the "
         "truth: pass baseVersion from file_read to file_write to notice changes made meanwhile.";
}

namespace {

json projectSchema() {
  return output::object(json{{"id", output::string()},
                             {"name", output::string()},
                             {"root", output::string()},
                             {"main", output::string()},
                             {"mainExists", output::boolean()}},
                        json{{"config", output::anyObject()}, {"changes", output::integer()}});
}

json describe(EngineSession& session, bool withConfig) {
  json info = session.project().infoJson();
  if (!withConfig) info.erase("config");
  info.update(session.status());
  return info;
}

template <typename Entries>
json toJsonList(const Entries& entries) {
  json list = json::array();
  for (const auto& entry : entries) list.push_back(entry.toJson());
  return list;
}

// Tools for the end-to-end tests, registered only with AGENTIC_TEST_HOOKS=1.
void registerTestHooks(ToolRegistry& tools) {
  tools.add(ToolDef{
      "test_sleep", "Test only: wait, reporting progress, until done or cancelled.",
      json{{"type", "object"},
           {"properties", json{{"seconds", json{{"type", "number"}}}}},
           {"required", json::array({"seconds"})}},
      [](const json& args) {
        const double total = args["seconds"].get<double>();
        const auto start = std::chrono::steady_clock::now();
        double passed = 0;
        while (passed < total && !CallContext::isCancelled()) {
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          passed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
          CallContext::reportProgress(passed, total);
        }
        return ToolResult::data(json{{"cancelled", CallContext::isCancelled()}});
      },
      hints::kReads});
}

}  // namespace

bool testHooksEnabled() {
  const char* value = std::getenv("AGENTIC_TEST_HOOKS");
  return value && std::string(value) == "1";
}

void registerCoreTools(ToolRegistry& tools, SessionManager& sessions) {
  json hosts = json::array();
  const json hostsFile = json::parse(embedded::hosts());
  for (const auto& entry : hostsFile["hosts"]) hosts.push_back(entry["host"]);
  tools.add(ToolDef{"version",
                    "Report the versions of this server, of MuJoCo and of the protocol, and the "
                    "hosts that its tools may connect to.",
                    args::object({}),
                    [&sessions, hosts](const json&) {
                      return ToolResult::data(json{{"server", serverName()},
                                                   {"version", serverVersion()},
                                                   {"commit", serverCommit()},
                                                   {"mujoco", mujocoVersion()},
                                                   {"protocolVersion", protocolVersion()},
                                                   {"mode", sessions.mode()},
                                                   {"hosts", hosts}});
                    },
                    hints::kReads});

  tools.add(ToolDef{"status",
                    "Report the run mode, the open projects, which one is current, and whether "
                    "pictures can be drawn, and which capabilities are switched off.",
                    args::object({}),
                    [&sessions](const json&) {
                      json projects = json::array();
                      for (auto* session : sessions.sessions())
                        projects.push_back(describe(*session, false));
                      json result{{"mode", sessions.mode()}, {"projects", projects}};
                      result["current"] = sessions.current()
                                              ? json(sessions.current()->project().id())
                                              : json(nullptr);
                      result["capabilitiesOff"] = capabilitiesOff();
                      // hosting rule H-13: say whether pictures work, and if not why
                      const std::string problem = CaptureEngine::problem();
                      result["captures"] = problem.empty();
                      if (problem.empty()) {
                        const auto& context = CaptureEngine::instance().context();
                        result["renderer"] = context.renderer();
                        result["softwareRendering"] = context.isSoftware();
                      } else {
                        result["captureProblem"] = problem;
                      }
                      return ToolResult::data(result);
                    },
                    hints::kReads});

  tools.add(ToolDef{
      "project_open",
      "Open a folder as a project and make it the current one. Creates "
      ".mujoco-project.json in it if missing.",
      args::object({{"path", args::text("Absolute path of an existing folder.")}}, {"path"}),
      [&sessions](const json& a) {
        return ToolResult::data(describe(sessions.open(a["path"].get<std::string>()), true));
      },
      hints::kChangesState, projectSchema()});

  tools.add(ToolDef{"project_list", "List the open projects.", args::object({}),
                    [&sessions](const json&) {
                      json list = json::array();
                      for (auto* session : sessions.sessions()) {
                        list.push_back(describe(*session, false));
                      }
                      return ToolResult::data(json{{"projects", list}});
                    },
                    hints::kReads});

  tools.add(ToolDef{
      "project_info", "Describe a project: its folder, main model and settings.",
      args::object({{"project", args::project()}}),
      [&sessions](const json& a) { return ToolResult::data(describe(sessions.resolve(a), true)); },
      hints::kReads, projectSchema()});

  tools.add(ToolDef{
      "project_set",
      "Change the project's settings: `main`, the model that tools use when no file is given.",
      args::object(
          {{"project", args::project()}, {"main", args::text("Main model file (.xml or .urdf).")}},
          {"main"}),
      [&sessions](const json& a) {
        auto& project = sessions.resolve(a).project();
        try {
          const auto path = project.resolve(a["main"].get<std::string>());
          project.config()["main"] = project.relative(path);
        } catch (const std::invalid_argument& e) {
          throw ToolError(e.what());
        }
        project.save();
        return ToolResult::data(project.infoJson());
      },
      hints::kChangesState});

  const json paging{{"project", args::project()},
                    {"since", args::integer("Return entries after this sequence number.", 0)},
                    {"limit", args::integer("At most this many entries (default 100).", 1)}};

  tools.add(ToolDef{"log_get",
                    "Read messages: compile errors, design warnings, and what the engine reported.",
                    args::object(paging),
                    [](const json& a) {
                      const auto& log = MessageLog::instance();
                      const auto messages = log.since(a.value("since", 0), a.value("limit", 100));
                      return ToolResult::data(json{
                          {"messages", toJsonList(messages)},
                          {"nextSince", messages.empty() ? log.lastSeq() : messages.back().seq},
                          {"lastSeq", log.lastSeq()}});
                    },
                    hints::kReads});

  tools.add(ToolDef{"changes_get",
                    "List what the tools changed in the project since it was opened.",
                    args::object(paging),
                    [&sessions](const json& a) {
                      const auto& log = sessions.resolve(a).changes();
                      const auto changes = log.since(a.value("since", 0), a.value("limit", 100));
                      return ToolResult::data(
                          json{{"changes", toJsonList(changes)},
                               {"nextSince", changes.empty() ? log.lastSeq() : changes.back().seq},
                               {"lastSeq", log.lastSeq()}});
                    },
                    hints::kReads});

  if (testHooksEnabled()) registerTestHooks(tools);
}

}  // namespace mcp
