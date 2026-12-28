// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/UrdfImport.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/MeshInfo.h"
#include "agentic/session/FileStore.h"

namespace fs = std::filesystem;

namespace mcp::engine {

namespace {

std::string savedText(const mjSpec* spec) {
  char error[1000] = "";
  int size = 0;
  guarded("writing the model",
          [&] { size = mj_saveXMLString(spec, nullptr, 0, error, sizeof(error)); });
  if (size <= 0) throw ToolError(std::string("MuJoCo cannot write this model: ") + error);
  std::string text(size + 1, '\0');
  int status = 0;
  char* buffer = text.data();
  guarded("writing the model",
          [&] { status = mj_saveXMLString(spec, buffer, size + 1, error, sizeof(error)); });
  if (status) throw ToolError(std::string("MuJoCo cannot write this model: ") + error);
  text.resize(text.find('\0'));
  return text;
}

// Just after the '>' that ends the start tag of an element.
size_t afterStartTag(const XmlSource& source, const XmlElement& element) {
  const size_t last =
      element.attributes.empty() ? element.tagEnd : element.attributes.back().valueEnd;
  return source.text().find('>', last) + 1;
}

std::string lowerExtension(const fs::path& path) {
  std::string text = path.extension().string();
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return text;
}

bool readable(const fs::path& path) {
  const std::string extension = lowerExtension(path);
  return extension == ".stl" || extension == ".obj" || extension == ".msh";
}

// Finds the mesh that a URDF names, inside the project only.
fs::path findMesh(const Project& project, const fs::path& folder, std::string name) {
  std::vector<fs::path> candidates;
  if (name.starts_with("file://")) name.erase(0, 7);
  if (name.starts_with("package://")) {
    const std::string rest = name.substr(10);  // PACKAGE/path
    const size_t slash = rest.find('/');
    const std::string inside = slash == std::string::npos ? rest : rest.substr(slash + 1);
    for (fs::path up = folder;; up = up.parent_path()) {
      candidates.push_back(up / rest);
      candidates.push_back(up / inside);
      if (up == project.root() || up == up.root_path()) break;
    }
  } else {
    candidates.push_back(folder / name);
  }
  // MuJoCo reads STL, OBJ and MSH; another format may have one of those beside it
  for (const auto& candidate : candidates) {
    std::vector<fs::path> forms{candidate};
    if (!readable(candidate)) {
      for (const char* extension : {".obj", ".stl", ".STL", ".OBJ", ".msh"}) {
        forms.push_back(fs::path(candidate).replace_extension(extension));
      }
    }
    for (const auto& form : forms) {
      if (!readable(form)) continue;
      fs::path path;
      try {
        path = project.resolve(form.string());
      } catch (const std::invalid_argument&) {
        continue;  // outside the project
      }
      if (fs::is_regular_file(path)) return path;
    }
  }
  return {};
}

}  // namespace

std::string flattened(const Project& project, const Compiled& compiled, const std::string& output) {
  const fs::path from = (project.root() / compiled.file).parent_path();
  const fs::path to = (project.root() / output).parent_path();
  mjSpec* spec = compiled.spec.get();
  std::string text = savedText(spec);
  if (from != to) {
    // paths in the text start from the folder of the original
    const XmlSource source(text);
    int compiler = -1;
    for (size_t i = 0; i < source.elements().size(); ++i) {
      if (source.elements()[i].tag == "compiler") compiler = static_cast<int>(i);
    }
    const std::pair<const char*, std::string> folders[] = {
        {"meshdir", mjs_getString(spec->compiler.meshdir)},
        {"texturedir", mjs_getString(spec->compiler.texturedir)}};
    for (const auto& [name, folder] : folders) {
      if (fs::path(folder).is_absolute()) continue;
      const std::string moved = (from / folder).lexically_normal().lexically_relative(to).string();
      if (compiler >= 0) {
        text = XmlSource(text).withAttribute(compiler, name, moved);
      } else {
        text.insert(afterStartTag(source, source.elements()[0]),
                    "\n  <compiler " + std::string(name) + "=" + xmlQuoted(moved) + "/>");
        compiler = 1;
      }
    }
  }
  const Compiled again = compileModel(project, output, {{output, text}});
  if (!again.ok()) {
    throw ToolError("The flattened model does not compile: " + again.messages.front().text +
                    ". Exporting it into the folder of the original may help.");
  }
  const mjModel *a = compiled.model.get(), *b = again.model.get();
  const double massA = a->body_subtreemass[0], massB = b->body_subtreemass[0];
  if (a->nq != b->nq || a->nu != b->nu || a->nbody != b->nbody || a->ngeom != b->ngeom ||
      std::abs(massA - massB) > 1e-6 * std::max(1.0, massA)) {
    throw ToolError("The flattened model differs from the original, so it was not saved");
  }
  return text;
}

UrdfResult importUrdf(const Project& project, const std::string& file, const std::string& output,
                      bool floatingBase) {
  UrdfResult result;
  fs::path path, target;
  try {
    path = project.resolve(file);
    target = project.resolve(output);
  } catch (const std::invalid_argument& e) {
    throw ToolError(e.what());
  }
  FileStore files(project);
  XmlSource source("<x/>");
  try {
    source = XmlSource(files.read(file).content);
  } catch (const XmlError& e) {
    throw ToolError("'" + file + "' is not well-formed XML: " + e.what());
  }
  if (source.elements()[0].tag != "robot") {
    throw ToolError("'" + file + "' is not a URDF file: its first element is <" +
                    source.elements()[0].tag + ">, not <robot>" +
                    (source.elements()[0].tag == "mujoco" ? ". MJCF needs no import." : ""));
  }

  // meshes: resolve packages, or leave out shapes that MuJoCo cannot read
  std::vector<std::pair<size_t, size_t>> removed;  // byte ranges
  std::vector<std::string> missing;
  std::set<std::string> links, children;
  const auto& all = source.elements();
  std::map<std::string, int> ignored;
  bool hasMujoco = false;
  for (size_t i = 0; i < all.size(); ++i) {
    const auto& element = all[i];
    if (element.parent == 0) {
      if (element.tag == "link") links.insert(element.value("name"));
      if (element.tag == "mujoco") hasMujoco = true;
      if (element.tag != "link" && element.tag != "joint" && element.tag != "material" &&
          element.tag != "mujoco") {
        ++ignored[element.tag];
      }
    }
    if (element.tag == "child") children.insert(element.value("link"));
    if (element.tag == "safety_controller" || element.tag == "calibration") ++ignored[element.tag];
    if (element.tag == "texture") ++ignored["texture"];
    if (element.tag != "mesh" || element.value("filename").empty()) continue;
    const std::string name = element.value("filename");
    const fs::path mesh = findMesh(project, path.parent_path(), name);
    if (mesh.empty()) {
      if (readable(name)) {
        missing.push_back(name);
        continue;
      }
      int shape = static_cast<int>(i);
      while (shape > 0 && all[shape].tag != "visual" && all[shape].tag != "collision") {
        shape = all[shape].parent;
      }
      if (shape > 0) {
        removed.emplace_back(all[shape].begin, all[shape].end);
        result.notes.push_back("Left out the " + all[shape].tag + " shape of link '" +
                               all[all[shape].parent].value("name") + "': MuJoCo cannot read '" +
                               name + "'. Convert it to STL or OBJ and import again.");
      }
    } else if (lowerExtension(mesh) != lowerExtension(name)) {
      result.notes.push_back("Used '" + project.relative(mesh) + "' for '" + name + "'.");
    }
  }
  if (!missing.empty()) {
    std::string text = "The project has no file for these meshes: ";
    for (size_t i = 0; i < missing.size() && i < 10; ++i) text += (i ? ", " : "") + missing[i];
    if (missing.size() > 10) text += ", ...";
    throw ToolError(text +
                    ". Paths are looked up from the folder of the URDF, and package:// in "
                    "every folder above it, up to the project.");
  }

  // apply the changes from the end, so that earlier positions stay right
  std::string text = source.text();
  for (size_t i = all.size(); i-- > 0;) {
    if (all[i].tag != "mesh" || all[i].value("filename").empty()) continue;
    const auto* attribute = all[i].find("filename");
    const fs::path mesh = findMesh(project, path.parent_path(), attribute->value);
    if (mesh.empty()) continue;
    std::string quoted = xmlQuoted(mesh.lexically_relative(target.parent_path()).string());
    if (attribute->quote == '\'') quoted = "\"" + quoted.substr(1);
    text.replace(attribute->valueBegin - 1, attribute->valueEnd - attribute->valueBegin + 2,
                 quoted);
  }
  if (!removed.empty()) {
    // positions have moved: find the shapes again by their order
    std::set<size_t> begins;
    for (const auto& range : removed) begins.insert(range.first);
    const XmlSource moved(text);
    for (size_t i = all.size(); i-- > 0;) {
      if (begins.contains(all[i].begin)) {
        text.erase(moved.elements()[i].begin, moved.elements()[i].end - moved.elements()[i].begin);
      }
    }
  }
  std::string added;
  if (!hasMujoco) {
    // keep links and visual shapes, which MuJoCo drops from URDF by default
    added +=
        "<mujoco><compiler strippath=\"false\" fusestatic=\"false\" discardvisual=\"false\" "
        "balanceinertia=\"true\"/></mujoco>";
  } else {
    const XmlSource now(text);
    for (size_t i = 0; i < now.elements().size(); ++i) {
      const auto& element = now.elements()[i];
      if (element.tag == "compiler" && !element.find("strippath")) {
        text = now.withAttribute(static_cast<int>(i), "strippath", "false");
        break;
      }
    }
  }
  if (floatingBase) {
    std::vector<std::string> roots;
    std::set_difference(links.begin(), links.end(), children.begin(), children.end(),
                        std::back_inserter(roots));
    if (roots.size() != 1 || roots[0] == "world") {
      throw ToolError("floatingBase needs exactly one root link that is not called 'world'");
    }
    added +=
        "<link name=\"world\"/><joint name=\"root\" type=\"floating\"><parent "
        "link=\"world\"/><child link=" +
        xmlQuoted(roots[0]) + "/></joint>";
  }
  const XmlSource prepared(text);
  text.insert(afterStartTag(prepared, prepared.elements()[0]), added);

  const std::string probe =
      project.relative(target.parent_path() / ("." + target.stem().string() + ".import.urdf"));
  Compiled compiled = compileModel(project, probe, {{probe, text}});
  if (!compiled.ok()) {
    for (auto& message : compiled.messages) {
      if (message.file == probe) message.file = file;
    }
    compiled.file = file;
    throw compiled.error();
  }
  for (const auto& message : compiled.messages) result.notes.push_back(message.text);
  for (const auto& [tag, count] : ignored) {
    result.notes.push_back("MuJoCo has no use for <" + tag + ">: " + std::to_string(count) +
                           " left out.");
  }
  if (!compiled.model->nu) {
    result.notes.push_back(
        "URDF describes no motors: add an <actuator> section to drive the joints. Joint effort "
        "limits were kept as actuatorfrcrange; velocity limits have no equivalent.");
  }
  if (!floatingBase) {
    result.notes.push_back(
        "The root link is fixed to the world. For a robot that moves around, "
        "import with floatingBase.");
  }
  result.mjcf = savedText(compiled.spec.get());
  result.compiled = compileModel(project, output, {{output, result.mjcf}});
  if (!result.compiled.ok()) throw result.compiled.error();
  return result;
}

}  // namespace mcp::engine
