// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/session/FileStore.h"

#include "agentic/testing/Expect.h"
#include <filesystem>
#include <fstream>
#include <string>

#include "agentic/testing/TempDir.h"

namespace fs = std::filesystem;
using nlohmann::json;

namespace {

struct Fixture {
  mcp::testing::TempDir tmp;
  mcp::Project project{tmp.path};
  mcp::FileStore files{project};
  Fixture() { project.loadOrCreate(); }
};

}  // namespace

TEST(FileStore, FileStoreWritesAtomicallyAndReportsVersions) {
  Fixture f;
  auto change = f.files.write("main.xml", "cube(10);\n");
  REQUIRE(change.created);
  REQUIRE(change.previousVersion.empty());
  REQUIRE(change.version == mcp::FileStore::versionOf("cube(10);\n"));
  REQUIRE(change.path == "main.xml");
  REQUIRE(change.hunk.has_value());
  REQUIRE(change.hunk->added.size() == 1);
  REQUIRE(fs::exists(f.project.root() / "main.xml"));
  json j = change.toJson();
  REQUIRE(j["lineCount"] == 1);
  REQUIRE(j["change"]["startLine"] == 1);

  // No temp files left behind
  size_t count = 0;
  for (const auto& entry : fs::directory_iterator(f.project.root())) {
    (void)entry;
    ++count;
  }
  REQUIRE(count == 2);  // config + main.xml

  auto second = f.files.write("parts/bolt.xml", "sphere(2);\n");
  REQUIRE(second.created);
  REQUIRE(fs::exists(f.project.root() / "parts" / "bolt.xml"));
}

TEST(FileStore, FileStoreEnforcesOptimisticVersions) {
  Fixture f;
  auto first = f.files.write("main.xml", "a\n");
  auto second = f.files.write("main.xml", "b\n", first.version);
  REQUIRE_FALSE(second.created);
  REQUIRE(second.previousVersion == first.version);
  ASSERT_THROW(f.files.write("main.xml", "c\n", first.version), mcp::ConflictError);
  try {
    f.files.write("main.xml", "c\n", first.version);
  } catch (const mcp::ConflictError& e) {
    REQUIRE(e.data()["currentVersion"] == second.version);
    REQUIRE(e.data()["path"] == "main.xml");
  }
  REQUIRE(f.files.read("main.xml").content == "b\n");
  // Creating a file with a stale base version is also a conflict
  ASSERT_THROW(f.files.write("new.xml", "x", std::string("deadbeef")), mcp::ConflictError);
  REQUIRE(f.files.currentVersion("missing.xml") == std::nullopt);
  REQUIRE(f.files.currentVersion("main.xml") == second.version);
}

TEST(FileStore, FileStoreAppliesExactEdits) {
  Fixture f;
  f.files.write("main.xml", "cube(10);\nsphere(5);\ncube(10);\n");
  ASSERT_THROW(f.files.patch("main.xml", {{"cube(10);", "cube(20);"}}),
               mcp::ToolError);                                                  // ambiguous
  ASSERT_THROW(f.files.patch("main.xml", {{"cylinder", "x"}}), mcp::ToolError);  // missing
  ASSERT_THROW(f.files.patch("main.xml", {{"", "x"}}), mcp::ToolError);          // empty

  auto change =
      f.files.patch("main.xml", {{"sphere(5);", "sphere(6);"}, {"cube(10);", "cube(20);", true}});
  REQUIRE(f.files.read("main.xml").content == "cube(20);\nsphere(6);\ncube(20);\n");
  REQUIRE(change.hunk->startLine == 1);
  REQUIRE(change.hunk->removed.size() == 3);
  REQUIRE(change.hunk->added.size() == 3);

  auto version = f.files.currentVersion("main.xml");
  ASSERT_THROW(f.files.patch("main.xml", {{"sphere(6);", "sphere(7);"}}, std::string("stale")),
               mcp::ConflictError);
  f.files.patch("main.xml", {{"sphere(6);", "sphere(7);"}}, version);
  REQUIRE(f.files.read("main.xml").content.find("sphere(7)") != std::string::npos);
}

TEST(FileStore, FileStoreReadsLineWindows) {
  Fixture f;
  f.files.write("main.xml", "l1\nl2\nl3\nl4\n");
  auto whole = f.files.read("main.xml");
  REQUIRE(whole.lineCount == 4);
  REQUIRE_FALSE(whole.truncated);
  auto window = f.files.read("main.xml", 2, 2);
  REQUIRE(window.content == "l2\nl3\n");
  REQUIRE(window.startLine == 2);
  REQUIRE(window.truncated);
  REQUIRE(window.version == whole.version);
  auto tail = f.files.read("main.xml", 4, 10);
  REQUIRE(tail.content == "l4\n");
  REQUIRE_FALSE(tail.truncated);
  REQUIRE(f.files.read("main.xml", 9).content.empty());
  ASSERT_THROW(f.files.read("missing.xml"), mcp::ToolError);
  ASSERT_THROW(f.files.read("../x"), mcp::ToolError);
}

TEST(FileStore, FileStoreListsRenamesAndDeletes) {
  Fixture f;
  f.files.write("main.xml", "a");
  f.files.write("parts/bolt.xml", "b");
  f.files.write(".hidden/secret.xml", "c");
  fs::create_directories(f.project.root() / "empty");

  auto entries = f.files.list();
  REQUIRE(entries.size() == 2);
  REQUIRE(entries[0].path == "main.xml");
  REQUIRE(entries[1].path == "parts/bolt.xml");
  REQUIRE(entries[0].version == mcp::FileStore::versionOf("a"));
  REQUIRE(entries[0].modified.size() == 20);

  auto withHidden = f.files.list(".", true, true);
  REQUIRE(withHidden.size() == 4);  // + config + .hidden/secret.xml
  auto flat = f.files.list(".", false);
  REQUIRE(flat.size() == 1);
  auto sub = f.files.list("parts");
  REQUIRE(sub.size() == 1);
  REQUIRE(sub[0].path == "parts/bolt.xml");
  ASSERT_THROW(f.files.list("nope"), mcp::ToolError);

  f.files.rename("parts/bolt.xml", "parts/screw.xml");
  REQUIRE(fs::exists(f.project.root() / "parts" / "screw.xml"));
  ASSERT_THROW(f.files.rename("parts/screw.xml", "main.xml"), mcp::ToolError);
  ASSERT_THROW(f.files.rename("parts/screw.xml", "../out.xml"), mcp::ToolError);

  f.files.remove("parts/screw.xml");
  REQUIRE_FALSE(fs::exists(f.project.root() / "parts" / "screw.xml"));
  ASSERT_THROW(f.files.remove("parts/screw.xml"), mcp::ToolError);
  ASSERT_THROW(f.files.remove(mcp::Project::kConfigFileName), mcp::ToolError);
  ASSERT_THROW(f.files.write(mcp::Project::kConfigFileName, "{}"), mcp::ToolError);
}
