// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/transport/TokenFile.h"

#include "agentic/testing/Expect.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include "agentic/testing/TempDir.h"

namespace fs = std::filesystem;

namespace {

std::string readFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

size_t entryCount(const fs::path& dir) {
  return static_cast<size_t>(std::distance(fs::directory_iterator(dir), fs::directory_iterator()));
}

}  // namespace

TEST(TokenFile, TokenFileIsWrittenOwnerOnlyReplacedInOneStepAndRemoved) {
  mcp::testing::TempDir dir;
  const fs::path path = dir.path / "token";
  std::string error;

  REQUIRE(mcp::writeTokenFile(path.string(), "first", &error));
  REQUIRE(readFile(path) == "first\n");
#ifndef _WIN32
  REQUIRE(fs::status(path).permissions() == (fs::perms::owner_read | fs::perms::owner_write));
#endif
  REQUIRE(entryCount(dir.path) == 1);  // no temporary file left behind

  // An existing file, even world-readable, is replaced rather than rewritten in place.
  fs::permissions(path, fs::perms::all, fs::perm_options::replace);
  REQUIRE(mcp::writeTokenFile(path.string(), "second", &error));
  REQUIRE(readFile(path) == "second\n");
#ifndef _WIN32
  REQUIRE(fs::status(path).permissions() == (fs::perms::owner_read | fs::perms::owner_write));
#endif
  REQUIRE(entryCount(dir.path) == 1);

  mcp::removeTokenFile(path.string());
  REQUIRE_FALSE(fs::exists(path));
  mcp::removeTokenFile(path.string());  // already gone: no error
}

TEST(TokenFile, TokenFileWriteFailsCleanlyWhenTheFolderIsMissing) {
  mcp::testing::TempDir dir;
  std::string error;
  REQUIRE_FALSE(mcp::writeTokenFile((dir.path / "missing" / "token").string(), "t", &error));
  REQUIRE_FALSE(error.empty());
  REQUIRE(entryCount(dir.path) == 0);
}

TEST(TokenFile, ClaudeCommandReadsTheTokenFromTheFile) {
  REQUIRE(mcp::claudeCommandWithTokenFile("http://127.0.0.1:7645/mcp", "/run/token") ==
          "claude mcp add --transport http mujoco http://127.0.0.1:7645/mcp"
          " --header \"Authorization: Bearer $(cat '/run/token')\"");
  REQUIRE(mcp::claudeCommandWithTokenFile("http://x/mcp", "/tmp/it's") ==
          "claude mcp add --transport http mujoco http://x/mcp"
          " --header \"Authorization: Bearer $(cat '/tmp/it'\\''s')\"");
}
