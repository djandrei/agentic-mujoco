// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/session/Project.h"

#include "agentic/testing/Expect.h"
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "agentic/testing/TempDir.h"

namespace fs = std::filesystem;
using nlohmann::json;

TEST(Project, ProjectCreatesADefaultConfigFile) {
  mcp::testing::TempDir tmp;
  mcp::Project project(tmp.path);
  REQUIRE_FALSE(fs::exists(project.configPath()));
  project.loadOrCreate();
  REQUIRE(fs::exists(project.configPath()));
  REQUIRE(project.mainFile() == "main.xml");
  REQUIRE(project.mainPath() == project.root() / "main.xml");
  REQUIRE(project.name() == tmp.path.filename().string());
  json info = project.infoJson();
  REQUIRE(info["mainExists"] == false);
  REQUIRE(info["config"]["libraries"]["dir"] == "libraries");
}

TEST(Project, ProjectPreservesUnknownConfigKeysAndFillsDefaults) {
  mcp::testing::TempDir tmp;
  {
    std::ofstream out(tmp.path / mcp::Project::kConfigFileName);
    out << R"({"main": "part.xml", "custom": {"a": 1}})";
  }
  mcp::Project project(tmp.path);
  project.loadOrCreate();
  REQUIRE(project.mainFile() == "part.xml");
  REQUIRE(project.config()["custom"]["a"] == 1);
  project.save();

  mcp::Project reloaded(tmp.path);
  reloaded.loadOrCreate();
  REQUIRE(reloaded.config()["custom"]["a"] == 1);
}

TEST(Project, ProjectRejectsInvalidConfigAndMissingFolders) {
  mcp::testing::TempDir tmp;
  {
    std::ofstream out(tmp.path / mcp::Project::kConfigFileName);
    out << "[1, 2";
  }
  mcp::Project project(tmp.path);
  ASSERT_THROW(project.loadOrCreate(), std::runtime_error);
  ASSERT_THROW(mcp::Project(tmp.path / "does-not-exist"), std::invalid_argument);
}

TEST(Project, ProjectResolvesPathsInsideTheSandboxOnly) {
  mcp::testing::TempDir tmp;
  mcp::Project project(tmp.path);
  fs::create_directories(project.root() / "parts");

  REQUIRE(project.resolve("parts/bolt.xml") == project.root() / "parts" / "bolt.xml");
  REQUIRE(project.resolve("./main.xml") == project.root() / "main.xml");
  REQUIRE(project.resolve("parts/../main.xml") == project.root() / "main.xml");
  REQUIRE(project.resolve((project.root() / "main.xml").string()) == project.root() / "main.xml");
  REQUIRE(project.resolve(".") == project.root());
  REQUIRE(project.relative(project.root() / "parts" / "bolt.xml") == "parts/bolt.xml");

  ASSERT_THROW(project.resolve("../outside.xml"), std::invalid_argument);
  ASSERT_THROW(project.resolve("parts/../../outside.xml"), std::invalid_argument);
  ASSERT_THROW(project.resolve("/etc/passwd"), std::invalid_argument);
  ASSERT_THROW(project.resolve(""), std::invalid_argument);
}

TEST(Project, ProjectFollowsSymlinksWhenCheckingTheSandbox) {
  mcp::testing::TempDir tmp;
  mcp::testing::TempDir outside;
  mcp::Project project(tmp.path);
  std::error_code ec;
  fs::create_directory_symlink(outside.path, project.root() / "escape", ec);
  if (ec) {
    GTEST_SKIP() << "symlinks not supported here; skipping";
    return;
  }
  ASSERT_THROW(project.resolve("escape/secret.xml"), std::invalid_argument);
  ASSERT_THROW(project.resolve("escape"), std::invalid_argument);

  fs::create_directories(project.root() / "lib");
  fs::create_directory_symlink(project.root() / "lib", project.root() / "inside-link");
  REQUIRE(project.resolve("inside-link/x.xml") == project.root() / "lib" / "x.xml");
}

TEST(Project, ProjectSavesItsConfigByReplacingTheFileNotRewritingIt) {
  mcp::testing::TempDir tmp;
  mcp::Project project(tmp.path);
  project.loadOrCreate();
  // A hard link keeps the old file's content only if save() writes a new
  // file and renames it into place; an in-place rewrite would change both.
  const fs::path link = tmp.path / "config-before";
  fs::create_hard_link(project.configPath(), link);
  project.config()["main"] = "other.xml";
  project.save();

  REQUIRE(project.mainFile() == "other.xml");
  std::ifstream saved(project.configPath());
  REQUIRE(json::parse(saved)["main"] == "other.xml");
  std::ifstream before(link);
  REQUIRE(json::parse(before)["main"] == "main.xml");
  size_t entries = 0;
  for ([[maybe_unused]] const auto& entry : fs::directory_iterator(tmp.path)) ++entries;
  REQUIRE(entries == 2);  // the config and the link; no temporary file left
}
