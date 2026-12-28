// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/EditTools.h"

#include <algorithm>
#include <filesystem>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/MeshInfo.h"
#include "agentic/engine/ModelInfo.h"
#include "agentic/engine/SourceEdit.h"
#include "agentic/engine/UrdfImport.h"
#include "agentic/tools/ToolArgs.h"

namespace mcp {

namespace {

ToolResult modelSet(EngineSession& session, const json& a) {
  const std::string file = a.value("file", session.project().mainFile());
  const auto before = session.compile(file);
  if (before->sources.empty()) throw before->error();  // nothing that could be edited
  std::vector<engine::Edit> edits;
  for (const auto& edit : a["edits"]) edits.push_back(engine::parseEdit(edit));
  const auto texts = engine::textsOf(before->sources);
  const auto result = engine::applyEdits(texts, edits);

  json changes = json::array();
  for (const auto& change : result.changes) changes.push_back(change.toJson());
  // nothing is saved unless the model works afterwards
  const auto after = engine::compileModel(session.project(), before->file, result.files);
  if (!after.ok()) {
    const ToolError problem = after.error();
    json data = problem.data();
    data["changes"] = changes;
    throw ToolError(std::string("Nothing was saved: with this change, ") + problem.what(), data);
  }
  json report{{"file", before->file}, {"changes", changes}, {"saved", !a.value("dryRun", false)}};
  if (before->ok()) {
    const double was = before->model->body_subtreemass[0], is = after.model->body_subtreemass[0];
    report["totalMassKg"] = json{{"before", engine::number(was)}, {"after", engine::number(is)}};
  }
  if (a.value("dryRun", false)) return ToolResult::data(report);

  // each file only if it is still the one that was read; all of them or none
  std::vector<FileChange> written;
  try {
    for (const auto& [path, text] : result.files) {
      written.push_back(session.files().write(path, text, FileStore::versionOf(texts.at(path))));
    }
  } catch (...) {
    for (const auto& change : written) session.files().write(change.path, change.previousContent);
    throw;
  }
  json files = json::array();
  for (const auto& change : written) {
    session.fileWritten(change);
    files.push_back(json{{"path", change.path}, {"version", change.version}});
  }
  report["files"] = files;
  return ToolResult::data(report);
}

ToolResult meshInfo(EngineSession& session, const json& a) {
  if (a.contains("path") == a.contains("mesh")) {
    throw ToolError("Give either `path`, a mesh file, or `mesh`, the name of a mesh in the model");
  }
  if (a.contains("path")) {
    return ToolResult::data(engine::meshFileJson(session.project(), a["path"].get<std::string>()));
  }
  const auto compiled = session.model(a.value("file", session.project().mainFile()));
  const mjModel* m = compiled->model.get();
  const int id = engine::findId(m, mjOBJ_MESH, a["mesh"].get<std::string>());
  json info = engine::meshJson(m, id);
  info["mesh"] = engine::nameOf(m, mjOBJ_MESH, id);
  // in a model the scale has been applied, so these are metres
  for (const auto& [name, unit] : std::map<std::string, std::string>{
           {"surfaceArea", "M2"}, {"volume", "M3"}, {"hullVolume", "M3"}}) {
    if (!info.contains(name)) continue;
    info[name + unit] = info[name];
    info.erase(name);
  }
  return ToolResult::data(info);
}

void refuseReplacing(EngineSession& session, const std::string& path, bool replace) {
  if (!replace && session.files().currentVersion(path)) {
    throw ToolError("'" + path + "' exists; pass replace: true to overwrite it");
  }
}

ToolResult urdfImport(EngineSession& session, const json& a) {
  const std::string from = a["path"].get<std::string>();
  const std::string to =
      a.value("output", std::filesystem::path(from).replace_extension(".xml").string());
  refuseReplacing(session, to, a.value("replace", false));
  const auto imported =
      engine::importUrdf(session.project(), from, to, a.value("floatingBase", false));
  const FileChange change = session.files().write(to, imported.mjcf);
  session.fileWritten(change);
  const mjModel* m = imported.compiled.model.get();
  json report{{"file", change.path},    {"notes", imported.notes},
              {"bodies", m->nbody - 1}, {"joints", m->njnt},
              {"geoms", m->ngeom},      {"totalMassKg", engine::number(m->body_subtreemass[0])}};
  return ToolResult::data(report);
}

std::string csvText(const std::string& text) {
  if (text.find_first_of(",\"\n") == std::string::npos) return text;
  std::string quoted = "\"";
  for (char c : text) quoted += c == '"' ? "\"\"" : std::string(1, c);
  return quoted + "\"";
}

std::string massTable(const mjModel* m) {
  std::string text =
      "body,parent,mass_kg,com_x_m,com_y_m,com_z_m,ixx_kgm2,iyy_kgm2,izz_kgm2,ixy_kgm2,ixz_kgm2,"
      "iyz_kgm2\n";
  for (int i = 1; i < m->nbody; ++i) {
    // inertia about the centre of mass, along the axes of the body
    mjtNum r[9];
    mju_quat2Mat(r, m->body_iquat + 4 * i);
    const auto inertia = [&](int row, int column) {
      double sum = 0;
      for (int k = 0; k < 3; ++k) {
        sum += r[3 * row + k] * m->body_inertia[3 * i + k] * r[3 * column + k];
      }
      return engine::attributeText(engine::number(sum));
    };
    text += csvText(engine::nameOf(m, mjOBJ_BODY, i)) + "," +
            csvText(engine::nameOf(m, mjOBJ_BODY, m->body_parentid[i])) + "," +
            engine::attributeText(engine::number(m->body_mass[i]));
    for (int k = 0; k < 3; ++k)
      text += "," + engine::attributeText(engine::number(m->body_ipos[3 * i + k]));
    for (const auto& [row, column] : {std::pair{0, 0}, {1, 1}, {2, 2}, {0, 1}, {0, 2}, {1, 2}}) {
      text += "," + inertia(row, column);
    }
    text += "\n";
  }
  return text;
}

ToolResult exportModel(EngineSession& session, const json& a) {
  const auto compiled = session.model(a.value("file", session.project().mainFile()));
  const std::string format = a["format"].get<std::string>(), to = a["path"].get<std::string>();
  std::filesystem::path path;
  try {
    path = session.project().resolve(to);
  } catch (const std::invalid_argument& e) {
    throw ToolError(e.what());
  }
  const std::string relative = session.project().relative(path);
  for (const auto& used : compiled->used) {
    if (used.path == relative) {
      throw ToolError("'" + relative + "' is a source file of this model; choose another name");
    }
  }
  refuseReplacing(session, relative, a.value("replace", false));
  std::string content;
  if (format == "mjcf") {
    content = engine::flattened(session.project(), *compiled, relative);
  } else if (format == "mjb") {
    const mjModel* m = compiled->model.get();
    content.resize(mj_sizeModel(m));
    mj_saveModel(m, nullptr, content.data(), static_cast<mjtSize>(content.size()));
  } else {
    content = massTable(compiled->model.get());
  }
  FileStore::writeAtomically(path, content);
  session.filesChanged("exported", relative, "from " + compiled->file);
  return ToolResult::data(json{{"path", relative}, {"format", format}, {"bytes", content.size()}});
}

}  // namespace

void registerEditTools(ToolRegistry& tools, SessionManager& sessions) {
  const json file = args::text("Model file. Default: the project's main model.");

  tools.add(ToolDef{
      "model_set",
      "Change attributes in the model's source files in place; comments, formatting and everything "
      "else stay as they are. All edits are applied together, and saved only if the model then "
      "compiles. Notes say when a change reaches further, for example to all users of a default "
      "class. To add or remove elements, use file_write.",
      args::object({{"project", args::project()},
                    {"file", file},
                    {"edits", args::list(engine::editSchema(), "Applied in order.", 1, 200)},
                    {"dryRun", args::flag("Check the edits and report them without saving.")}},
                   {"edits"}),
      [&sessions](const json& a) { return modelSet(sessions.resolve(a), a); }, hints::kEditsFiles});

  tools.add(ToolDef{
      "mesh_info",
      "Measure a mesh: size, volume, whether the surface is closed, and how much its convex hull, "
      "which MuJoCo collides with, differs from it. For a file, also guess its unit and the scale "
      "to give: CAD programs export millimetres, MuJoCo works in metres.",
      args::object({{"project", args::project()},
                    {"path", args::text("A .stl, .obj or .msh file of the project.")},
                    {"mesh", args::text("Or the name of a mesh in the model.")},
                    {"file", file}}),
      [&sessions](const json& a) { return meshInfo(sessions.resolve(a), a); }, hints::kReads});

  tools.add(ToolDef{
      "urdf_import",
      "Convert a URDF robot to a new MJCF file, which can then be edited and given motors, and "
      "report what was left out. The URDF stays as it is. package:// paths are looked up inside "
      "the project.",
      args::object({{"project", args::project()},
                    {"path", args::text("The URDF file.")},
                    {"output", args::text("New file. Default: the same name with .xml.")},
                    {"floatingBase", args::flag("Let the root link move freely, as for a mobile "
                                                "robot. Default: fixed to the world.")},
                    {"replace", args::flag("Overwrite the new file if it exists.")}},
                   {"path"}),
      [&sessions](const json& a) { return urdfImport(sessions.resolve(a), a); },
      hints::kReplacesFiles});

  tools.add(ToolDef{
      "export",
      "Write the compiled model to a file: `mjcf`, one flat file with includes and defaults "
      "resolved; `mjb`, MuJoCo's binary form for the same version; `masses`, a CSV table of mass, "
      "centre of mass and inertia of every body.",
      args::object({{"project", args::project()},
                    {"file", file},
                    {"format", args::choice({"mjcf", "mjb", "masses"}, "What to write.")},
                    {"path", args::text("New file.")},
                    {"replace", args::flag("Overwrite the file if it exists.")}},
                   {"format", "path"}),
      [&sessions](const json& a) { return exportModel(sessions.resolve(a), a); },
      hints::kReplacesFiles});
}

}  // namespace mcp
