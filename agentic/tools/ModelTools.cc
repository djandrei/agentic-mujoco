// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/ModelTools.h"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/CompileEngine.h"
#include "agentic/engine/DesignWarnings.h"
#include "agentic/engine/ModelInfo.h"
#include "agentic/tools/Output.h"
#include "agentic/tools/ToolArgs.h"

namespace mcp {

namespace {

using engine::Compiled;

json counts(const mjModel* m) {
  return json{{"bodies", m->nbody - 1},   {"joints", m->njnt},     {"geoms", m->ngeom},
              {"actuators", m->nu},       {"sensors", m->nsensor}, {"tendons", m->ntendon},
              {"equalities", m->neq},     {"meshes", m->nmesh},    {"keyframes", m->nkey},
              {"degreesOfFreedom", m->nv}};
}

ToolResult modelCheck(EngineSession& session, const json& a) {
  const auto compiled = session.compile(a.value("file", session.project().mainFile()));
  std::vector<LogMessage> messages = compiled->messages;
  bool runs = compiled->ok();
  if (compiled->ok()) {
    const json ignore = a.value("ignore", json::array());
    try {
      for (const auto& warning : engine::designWarnings(*compiled)) {
        if (std::find(ignore.begin(), ignore.end(), warning.code) == ignore.end()) {
          messages.push_back(warning);
        }
      }
    } catch (const ToolError& e) {
      LogMessage message;  // it compiles, but cannot be simulated
      message.severity = "error";
      message.source = "engine";
      message.text = e.what();
      message.file = compiled->file;
      messages.push_back(message);
      runs = false;
    }
  }
  json errors = json::array(), warnings = json::array();
  for (auto& message : messages) {
    message = MessageLog::instance().record(message);
    json entry = message.toJson();
    entry.erase("severity");
    (message.severity == "error" ? errors : warnings).push_back(entry);
  }
  json result{
      {"ok", compiled->ok()}, {"file", compiled->file}, {"errors", errors}, {"warnings", warnings}};
  json files = json::array();
  for (const auto& file : compiled->used) files.push_back(file.path);
  result["files"] = files;
  if (compiled->ok()) {
    const mjModel* m = compiled->model.get();
    result["counts"] = counts(m);
    result["totalMassKg"] = engine::number(m->body_subtreemass[0]);
    result["timestepS"] = engine::number(m->opt.timestep);
    result["gravity"] = engine::numbers(m->opt.gravity, 3);
  }
  return ToolResult::data(result);
}

ToolResult geometryInfo(EngineSession& session, const json& a) {
  const auto compiled = session.model(a.value("file", session.project().mainFile()));
  const mjModel* m = compiled->model.get();
  const auto data = engine::makeData(m);
  engine::setPose(m, data.get(), a.value("pose", json()));
  const int root =
      a.contains("body") ? engine::findId(m, mjOBJ_BODY, a["body"].get<std::string>()) : 0;

  const auto mass = engine::massOf(m, data.get(), root);
  json inertia = json::array();
  for (int i = 0; i < 3; ++i) inertia.push_back(engine::numbers(mass.inertia.data() + 3 * i, 3));
  json result{{"file", compiled->file},
              {"body", engine::nameOf(m, mjOBJ_BODY, root)},
              {"massKg", engine::number(mass.mass)},
              {"comM", engine::numbers(mass.com.data(), 3)},
              {"inertiaAboutComKgM2", inertia},
              {"bounds", engine::bodyBounds(m, data.get(), root, true).toJson()}};
  const int limit = a.value("maxBodies", 50);
  json bodies = json::array();
  int left = 0;
  for (int i = std::max(root, 1); i < m->nbody; ++i) {
    if (!engine::inSubtree(m, i, root)) continue;
    if (static_cast<int>(bodies.size()) >= limit) {
      ++left;
      continue;
    }
    bodies.push_back(json{{"name", engine::nameOf(m, mjOBJ_BODY, i)},
                          {"positionM", engine::numbers(data->xpos + 3 * i, 3)},
                          {"quat", engine::numbers(data->xquat + 4 * i, 4)},
                          {"massKg", engine::number(m->body_mass[i])},
                          {"comM", engine::numbers(data->xipos + 3 * i, 3)},
                          {"bounds", engine::bodyBounds(m, data.get(), i, false).toJson()}});
  }
  result["bodies"] = bodies;
  if (left) result["bodiesLeftOut"] = left;
  result["overlaps"] = engine::contactList(m, data.get(), 30, true);
  return ToolResult::data(result);
}

}  // namespace

void registerModelTools(ToolRegistry& tools, SessionManager& sessions) {
  const json file = args::text("Model file. Default: the project's main model.");

  tools.add(ToolDef{
      "model_check",
      "Compile a model and report errors with file, line and element, and warnings about likely "
      "design mistakes that MuJoCo itself accepts: implausible masses and inertias, parts that "
      "overlap at the start, joints without limits or damping, meshes in millimetres, motors too "
      "weak to hold their arm. Call it after every edit.",
      args::object({{"project", args::project()},
                    {"file", file},
                    {"ignore", args::list(args::choice(engine::designWarningCodes(), ""),
                                          "Codes of warnings to leave out.")}}),
      [&sessions](const json& a) { return modelCheck(sessions.resolve(a), a); }, hints::kReads,
      output::object(json{{"ok", output::boolean()},
                          {"file", output::string()},
                          {"errors", output::list(output::anyObject())},
                          {"warnings", output::list(output::anyObject())},
                          {"files", output::list(output::string())}},
                     json{{"counts", output::anyObject()},
                          {"totalMassKg", output::number()},
                          {"timestepS", output::number()},
                          {"gravity", output::list(output::number())}})});

  tools.add(ToolDef{
      "model_tree",
      "List the bodies of a compiled model with their joints, geoms and sites, then the actuators, "
      "sensors and other parts. Angles are in radians and lengths in metres, whatever the file "
      "uses. Unnamed parts are called #<number>, which other tools accept.",
      args::object({{"project", args::project()},
                    {"file", file},
                    {"body", args::text("List only this body and its children.")},
                    {"maxBodies", args::integer("At most this many bodies (default 60).", 1)}}),
      [&sessions](const json& a) {
        auto& session = sessions.resolve(a);
        const auto compiled = session.model(a.value("file", session.project().mainFile()));
        const int root = a.contains("body") ? engine::findId(compiled->model.get(), mjOBJ_BODY,
                                                             a["body"].get<std::string>())
                                            : 0;
        return ToolResult::data(engine::treeJson(*compiled, root, a.value("maxBodies", 60)));
      },
      hints::kReads});

  tools.add(ToolDef{
      "model_element",
      "Show the compiled properties of one part, with the values it got from default classes, and "
      "the file and line where it is written.",
      args::object({{"project", args::project()},
                    {"file", file},
                    {"type", args::choice(engine::objectTypeNames(), "Kind of part.")},
                    {"name", args::text("Its name, or #<number> from model_tree.")}},
                   {"type", "name"}),
      [&sessions](const json& a) {
        auto& session = sessions.resolve(a);
        const auto compiled = session.model(a.value("file", session.project().mainFile()));
        return ToolResult::data(engine::elementJson(*compiled, a["type"].get<std::string>(),
                                                    a["name"].get<std::string>()));
      },
      hints::kReads});

  tools.add(ToolDef{
      "geometry_info",
      "Measure a model or one body with its children, in a given pose: size, mass, centre of mass, "
      "inertia, the position of every body, and parts that overlap.",
      args::object(
          {{"project", args::project()},
           {"file", file},
           {"body", args::text("Measure this body and its children. Default: everything.")},
           {"pose", engine::poseSchema("Pose to measure in. Default: the initial pose.")},
           {"maxBodies", args::integer("At most this many bodies (default 50).", 1)}}),
      [&sessions](const json& a) { return geometryInfo(sessions.resolve(a), a); }, hints::kReads});
}

}  // namespace mcp
