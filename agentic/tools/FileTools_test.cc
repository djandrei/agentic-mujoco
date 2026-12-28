// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include <filesystem>
#include <string>
#include <vector>

#include "agentic/session/MessageLog.h"
#include "agentic/session/SessionObserver.h"
#include "agentic/testing/ToolFixture.h"

namespace mcp {
namespace {

using ::testing::HasSubstr;
using ProjectAndFiles = testing::ToolFixture;

TEST_F(ProjectAndFiles, OpenDescribeAndConfigure) {
  const json status = call("status");
  ASSERT_EQ(status["projects"].size(), 1u);
  EXPECT_EQ(status["current"], status["projects"][0]["id"]);
  EXPECT_FALSE(status["projects"][0].contains("config"));
  EXPECT_EQ(call("project_info")["config"]["main"], "main.xml");
  EXPECT_FALSE(call("project_info")["mainExists"].get<bool>());

  write("robots/arm.xml", "<mujoco/>");
  EXPECT_EQ(call("project_set", {{"main", "robots/../robots/arm.xml"}})["main"], "robots/arm.xml");
  EXPECT_TRUE(call("project_info")["mainExists"].get<bool>());
  EXPECT_THAT(failure("project_set", {{"main", "../x.xml"}}), HasSubstr("outside the project"));
  EXPECT_THAT(failure("project_open", {{"path", "/nonexistent"}}), HasSubstr("does not exist"));
  EXPECT_THAT(failure("project_info", {{"project", "/tmp"}}), HasSubstr("not open"));
}

TEST_F(ProjectAndFiles, ConflictingWritesAreRefused) {
  const json first = call("file_write", {{"path", "main.xml"}, {"content", "a\n"}});
  EXPECT_TRUE(first["created"].get<bool>());
  call("file_write", {{"path", "main.xml"}, {"content", "b\n"}, {"baseVersion", first["version"]}});
  const json late = result(
      "file_write", {{"path", "main.xml"}, {"content", "c\n"}, {"baseVersion", first["version"]}});
  EXPECT_TRUE(late["isError"].get<bool>());
  const json read = call("file_read", {{"path", "main.xml"}});
  EXPECT_EQ(read["content"], "b\n");
  EXPECT_EQ(late["structuredContent"]["currentVersion"], read["version"]);
  const json edit{{"old", "b"}, {"new", "B"}};
  call("file_write", {{"path", "main.xml"}, {"edits", json::array({edit})}});
  EXPECT_EQ(call("file_read", {{"path", "main.xml"}})["content"], "B\n");
  EXPECT_THAT(failure("file_write", {{"path", "main.xml"}}), HasSubstr("exactly one"));
}

TEST_F(ProjectAndFiles, PathsStayInsideTheProject) {
  std::filesystem::create_directory_symlink("/etc", folder.path / "link");
  for (const char* path : {"../x", "/etc/passwd", "link/passwd", "a/../../x"}) {
    EXPECT_THAT(failure("file_read", {{"path", path}}), HasSubstr("outside the project")) << path;
    EXPECT_THAT(failure("file_write", {{"path", path}, {"content", "x"}}), HasSubstr("outside"));
    EXPECT_THAT(failure("file_delete", {{"path", path}}), HasSubstr("outside"));
  }
}

TEST_F(ProjectAndFiles, ChangesAreListedAndObserved) {
  struct Observer : SessionObserver {
    std::vector<std::string> seen;
    void filesChanged(EngineSession&, const Change& change, const FileChange* content) override {
      seen.push_back(change.kind + " " + change.path + (content ? " +text" : ""));
    }
  } observer;
  sessions.setObserver(&observer);
  call("file_write", {{"path", "a.xml"}, {"content", "1\n2\n"}});
  call("file_write", {{"path", "a.xml"}, {"content", "1\n3\n"}});
  call("file_rename", {{"from", "a.xml"}, {"to", "b/c.xml"}});
  call("file_delete", {{"path", "b/c.xml"}});
  EXPECT_THAT(observer.seen, ::testing::ElementsAre("written a.xml +text", "written a.xml +text",
                                                    "renamed b/c.xml", "deleted b/c.xml"));
  const json changes = call("changes_get", {{"since", 1}, {"limit", 2}});
  ASSERT_EQ(changes["changes"].size(), 2u);
  EXPECT_EQ(changes["changes"][0]["detail"], "lines 2 (-1 +1)");
  EXPECT_EQ(changes["changes"][1]["detail"], "from a.xml");
  EXPECT_EQ(changes["nextSince"], 3);
  EXPECT_EQ(changes["lastSeq"], 4);
}

TEST_F(ProjectAndFiles, MessagesArePaged) {
  auto& log = MessageLog::instance();
  const auto start = log.lastSeq();
  for (int i = 0; i < 3; ++i) log.record({.text = "m" + std::to_string(i), .line = i});
  const json page = call("log_get", {{"since", start}, {"limit", 2}});
  ASSERT_EQ(page["messages"].size(), 2u);
  EXPECT_EQ(page["messages"][1]["text"], "m1");
  EXPECT_EQ(page["messages"][1]["line"], 1);
  EXPECT_EQ(call("log_get", {{"since", page["nextSince"]}})["messages"].size(), 1u);
}

}  // namespace
}  // namespace mcp
