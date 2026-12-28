// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/CompileEngine.h"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include "agentic/testing/TempDir.h"

namespace mcp::engine {
namespace {

namespace fs = std::filesystem;
using ::testing::HasSubstr;

class CompileEngine : public ::testing::Test {
 protected:
  void put(const fs::path& path, const std::string& text) {
    fs::create_directories(path.parent_path());
    std::ofstream(path, std::ios::binary) << text;
  }
  void write(const std::string& path, const std::string& text) { put(root / path, text); }
  Compiled compile(const std::string& file = "main.xml", Overlay overlay = {}) {
    return compileModel(Project(root), file, std::move(overlay));
  }
  static std::string readFile(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::stringstream text;
    text << in.rdbuf();
    return text.str();
  }
  static std::string allText(const Compiled& compiled) {
    std::string all;
    for (const auto& message : compiled.messages) all += message.text + "\n";
    return all;
  }

  testing::TempDir folder;
  fs::path root = folder.path / "project";
  fs::path outside = folder.path / "outside";
  void SetUp() override {
    fs::create_directories(root);
    fs::create_directories(outside);
  }
};

constexpr const char* kTetrahedron =
    "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n";

// For every file attribute of the schema: a model that uses it for FILE, and
// the contents of a file that it accepts.
struct Use {
  const char* model;
  std::string content;
};

std::map<std::string, Use> fileUses() {
  const fs::path models = fs::path(AGENTIC_SOURCE_ROOT) / "model";
  auto load = [](const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::stringstream text;
    text << in.rdbuf();
    return text.str();
  };
  const std::string png = load(models / "mug" / "mug.png");
  // rows, columns, then elevations
  std::string hfield(8 + 4 * sizeof(float), '\0');
  const int two = 2;
  std::memcpy(hfield.data(), &two, 4);
  std::memcpy(hfield.data() + 4, &two, 4);
  hfield[8 + 3] = 0x3f;
  // 4 counts, then vertices, texture coordinates, faces and bones
  // (one bone that moves all three vertices)
  std::string skin;
  const auto append = [&skin](const auto& value) {
    skin.append(reinterpret_cast<const char*>(&value), sizeof(value));
  };
  for (int count : {3, 0, 1, 1}) append(count);
  for (float x : {0, 0, 0, 1, 0, 0, 0, 1, 0}) append(x);
  for (int vertex : {0, 1, 2}) append(vertex);
  skin += std::string("b").append(39, '\0');
  for (float x : {0, 0, 0, 1, 0, 0, 0}) append(x);
  append(3);
  for (int vertex : {0, 1, 2}) append(vertex);
  for (float weight : {1, 1, 1}) append(weight);
  const std::string square = "<mujoco><asset><texture type='skybox' FACE='FILE'/></asset></mujoco>";
  static std::vector<std::string> faces;
  faces.clear();
  std::map<std::string, Use> uses{
      {"mesh.file",
       {"<mujoco><asset><mesh name='m' file='FILE'/></asset><worldbody><geom type='mesh' "
        "mesh='m'/></worldbody></mujoco>",
        kTetrahedron}},
      {"hfield.file",
       {"<mujoco><asset><hfield name='h' file='FILE' size='1 1 1 1'/></asset><worldbody><geom "
        "type='hfield' hfield='h'/></worldbody></mujoco>",
        hfield}},
      {"skin.file",
       {"<mujoco><asset><skin name='s' file='FILE'/></asset><worldbody><body name='b'/></worldbody>"
        "</mujoco>",
        skin}},
      {"texture.file",
       {"<mujoco><asset><texture type='2d' name='t' file='FILE'/></asset></mujoco>", png}},
      {"model.file",
       {"<mujoco><asset><model name='m' file='FILE'/></asset><worldbody><attach model='m' "
        "body='b' prefix='p'/></worldbody></mujoco>",
        "<mujoco><worldbody><body name='b'><geom size='1'/></body></worldbody></mujoco>"}},
      {"flexcomp.file",
       {"<mujoco><worldbody><flexcomp name='f' type='mesh' file='FILE' dim='2' "
        "mass='1'/></worldbody></mujoco>",
        kTetrahedron}},
  };
  faces.reserve(6);
  for (const char* face :
       {"fileright", "fileleft", "fileup", "filedown", "filefront", "fileback"}) {
    std::string model = square;
    model.replace(model.find("FACE"), 4, face);
    faces.push_back(model);
    uses[std::string("texture.") + face] = {faces.back().c_str(), png};
  }
  return uses;
}

std::string extensionFor(const std::string& use) {
  if (use.starts_with("texture")) return ".png";
  if (use.starts_with("hfield")) return ".hf";
  if (use.starts_with("skin")) return ".skn";
  if (use.starts_with("model")) return ".xml";
  return ".obj";
}

std::string with(std::string model, const std::string& file) {
  model.replace(model.find("FILE"), 4, file);
  return model;
}

TEST_F(CompileEngine, EveryFileAttributeOfTheSchemaIsCovered) {
  std::ifstream schema(fs::path(AGENTIC_SOURCE_ROOT) / "src/xml/mjcf.schema");
  ASSERT_TRUE(schema.is_open());
  const std::regex element(R"(^element (\w+))");
  const std::regex attribute(R"(^\s+(\w+)\s*:\s*(\w+))");
  const auto uses = fileUses();
  std::string line, current;
  int found = 0;
  while (std::getline(schema, line)) {
    std::smatch match;
    if (std::regex_search(line, match, element)) current = match[1];
    if (!std::regex_search(line, match, attribute)) continue;
    const std::string name = match[1];
    if (match[2] == "file") {
      ++found;
      EXPECT_TRUE(uses.contains(current + "." + name))
          << current << "." << name << " is new: add it to fileUses()";
      EXPECT_TRUE(isFileAttribute(name)) << name;
    }
    if (name.ends_with("dir") && match[2] == "string") EXPECT_TRUE(isFileAttribute(name));
  }
  EXPECT_EQ(found, static_cast<int>(uses.size()));
}

TEST_F(CompileEngine, OutsideFilesAreRefusedForEveryAttribute) {
  fs::create_directory_symlink(outside, root / "link");
  for (const auto& [name, use] : fileUses()) {
    const std::string file = "x" + extensionFor(name);
    put(outside / file, use.content);
    write(file, use.content);
    write("main.xml", with(use.model, file));
    ASSERT_TRUE(compile().ok()) << name << ": " << allText(compile());

    for (const std::string& path : {"../outside/" + file, (outside / file).string(), "link/" + file,
                                    "sub/../../outside/" + file, "..\\outside\\" + file}) {
      write("main.xml", with(use.model, path));
      const Compiled refused = compile();
      EXPECT_FALSE(refused.ok()) << name << " read " << path;
      for (const auto& used : refused.used) EXPECT_EQ(used.path, "main.xml") << path;
      if (path.find('\\') == std::string::npos) {
        EXPECT_THAT(allText(refused), HasSubstr("outside the project")) << name << " " << path;
      }
    }
  }
}

TEST_F(CompileEngine, OutsideFoldersIncludesAndOddPathsAreRefused) {
  put(outside / "x.obj", kTetrahedron);
  put(outside / "x.xml", "<mujoco><worldbody><geom size='1'/></worldbody></mujoco>");
  const std::string mesh =
      "<asset><mesh name='m' file='x.obj'/></asset><worldbody><geom type='mesh' "
      "mesh='m'/></worldbody></mujoco>";
  for (const std::string& model : {
           "<mujoco><compiler meshdir='../outside'/>" + mesh,
           "<mujoco><compiler assetdir='" + outside.string() + "'/>" + mesh,
           std::string("<mujoco><include file='../outside/x.xml'/></mujoco>"),
           "<mujoco><include file='" + (outside / "x.xml").string() + "'/></mujoco>",
           std::string("<mujoco><include file='C:/../../outside/x.xml'/></mujoco>"),
           std::string("<mujoco><include file='a:/../../../../../etc/passwd'/></mujoco>"),
           std::string("<mujoco><include file='mjdb:x.xml'/></mujoco>"),
           std::string("<mujoco><include file='/srv/a.zip/x.xml'/></mujoco>"),
           std::string("<mujoco><include file='/srv/a.&#x7a;ip/x.xml'/></mujoco>"),
           std::string("<mujoco><include file='notes.obj'/></mujoco>"),
           std::string("<mujoco><asset><texture type='2d' name='t' embed='false' "
                       "file='../outside/x.png'/></asset></mujoco>"),
       }) {
    write("main.xml", model);
    const Compiled refused = compile();
    EXPECT_FALSE(refused.ok()) << model;
    for (const auto& used : refused.used) EXPECT_EQ(used.path, "main.xml") << model;
  }
  // lenient parsing must not hide anything from the check
  write("main.xml", "junk <mujoco><include file='/srv/a.zip/x.xml'/></mujoco>");
  EXPECT_THAT(allText(compile()), HasSubstr("archives are not supported"));
  EXPECT_THROW(compile("../outside/x.xml"), ToolError);
}

TEST_F(CompileEngine, TexturesByReferenceAreEmbedded) {
  write("t.png", fileUses().at("texture.file").content);
  write("main.xml",
        "<mujoco><asset><texture type='2d' name='t' embed='false' file='t.png'/></asset></mujoco>");
  const Compiled compiled = compile();
  ASSERT_TRUE(compiled.ok()) << allText(compiled);
  EXPECT_GE(compiled.model->tex_adr[0], 0);
}

TEST_F(CompileEngine, ErrorsNameFileLineAndElement) {
  struct Case {
    const char *main, *part, *text, *file;
    int line;
    const char* element;
  };
  const char* include = "<mujoco>\n<include file='part.xml'/></mujoco>";
  const Case cases[] = {
      {"<mujoco><worldbody>\n<body name='b'>\n<joint name='j' stifness='1'/></body>"
       "</worldbody></mujoco>",
       "", "stifness", "main.xml", 3, "joint 'j'"},
      {"<mujoco>\n<actuator>\n<motor name='m' joint='elbow'/></actuator></mujoco>", "", "elbow",
       "main.xml", 3, "motor 'm'"},
      {"<mujoco>\n<worldbody>\n<bdy/></worldbody></mujoco>", "", "unrecognized element", "main.xml",
       3, "bdy"},
      {"<mujoco>\n<worldbody>\n</mujoco>", "", "", "main.xml", 3, ""},
      {"<mujoco>\n<worldbody>\n<body name='b'><joint/></body></worldbody></mujoco>", "", "mass",
       "main.xml", 3, "body 'b'"},
      {include, "<mujoco>\n\n<worldbody><geom name='q' sise='1'/></worldbody></mujoco>", "sise",
       "part.xml", 3, "geom 'q'"},
      {include,
       "<mujoco><worldbody>\n<body name='q'>\n<geom name='q' type='mesh'/></body></worldbody>"
       "</mujoco>",
       "mesh", "part.xml", 3, "geom 'q'"},
      {include, "<mujoco>\n<worldbody>", "", "part.xml", 2, ""},
      {"<mujoco>\n<include file='none.xml'/></mujoco>", "", "none.xml", "main.xml", 2, "include"},
  };
  for (const auto& c : cases) {
    write("main.xml", c.main);
    write("part.xml", c.part);
    const Compiled compiled = compile();
    ASSERT_FALSE(compiled.ok()) << c.main;
    const LogMessage& first = compiled.messages.front();
    EXPECT_THAT(first.text, HasSubstr(c.text));
    EXPECT_EQ(first.file, c.file) << first.text;
    EXPECT_EQ(first.line, c.line) << first.text;
    EXPECT_EQ(first.element, c.element) << first.text;
    EXPECT_THAT(allText(compiled), Not(HasSubstr(root.string())));
  }
}

TEST_F(CompileEngine, OverlaysReplaceFilesAndStalenessIsSeen) {
  write("main.xml", "<mujoco><include file='part.xml'/></mujoco>");
  write("part.xml", "<mujoco><worldbody><geom size='1'/></worldbody></mujoco>");
  const Compiled compiled = compile();
  ASSERT_TRUE(compiled.ok());
  const Compiled edited = compile(
      "main.xml", {{"part.xml", "<mujoco><worldbody><geom size='2'/></worldbody></mujoco>"}});
  ASSERT_TRUE(edited.ok());
  EXPECT_EQ(edited.model->geom_size[0], 2);
  const Project project(root);
  EXPECT_FALSE(compiled.isStale(project));
  fs::remove(root / "part.xml");
  EXPECT_TRUE(compiled.isStale(project));
}

TEST_F(CompileEngine, UpstreamModelsGiveTheSameModel) {
  const fs::path models = fs::path(AGENTIC_SOURCE_ROOT) / "model";
  const Project project(models);
  int same = 0, failed = 0;
  for (const auto& entry : fs::recursive_directory_iterator(models)) {
    if (entry.path().extension() != ".xml") continue;
    char error[1000] = "";
    const ModelPtr expected(mj_loadXML(entry.path().c_str(), nullptr, error, sizeof(error)));
    const Compiled actual = compileModel(project, entry.path().string());
    ASSERT_EQ(actual.ok(), expected != nullptr) << entry.path() << error << allText(actual);
    if (!expected) {
      ++failed;
      continue;
    }
    const mjtSize size = mj_sizeModel(expected.get());
    ASSERT_EQ(mj_sizeModel(actual.model.get()), size) << entry.path();
    std::vector<char> a(size), b(size);
    mj_saveModel(expected.get(), nullptr, a.data(), size);
    mj_saveModel(actual.model.get(), nullptr, b.data(), size);
    EXPECT_TRUE(a == b) << entry.path();
    ++same;
  }
  EXPECT_GT(same, 80);
  RecordProperty("failed", failed);
  std::cout << same << " equal, " << failed << " refused by both\n";
}

}  // namespace
}  // namespace mcp::engine
