// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/EngineGuard.h"

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <filesystem>
#include <string>
#include <vector>

namespace mcp::engine {
namespace {

const char* const kModel =
    "<mujoco><worldbody><body><freejoint/><geom size='.1'/></body></worldbody></mujoco>";

TEST(EngineGuard, SurvivesRepeatedFatalErrors) {
  const auto folder = std::filesystem::temp_directory_path() / "agentic-guard-test";
  std::filesystem::remove_all(folder);
  std::filesystem::create_directories(folder);
  const auto previous = std::filesystem::current_path();
  std::filesystem::current_path(folder);
  std::vector<std::string> messages;
  installLogHandler([&](const EngineMessage& m) { messages.push_back(m.text); });
  for (int i = 0; i < 1000; ++i) {
    mjSpec* spec = nullptr;
    mjModel* model = nullptr;
    mjData* data = nullptr;
    char error[500] = "";
    guarded("loading", [&] {
      spec = mj_parseXMLString(kModel, nullptr, error, sizeof(error));
      model = mj_compile(spec, nullptr);
      data = mj_makeData(model);
    });
    ASSERT_NE(data, nullptr) << error;
    try {
      guarded("stepping", [&] {
        mj_step(model, data);
        mj_markStack(data);
        mj_stackAllocByte(data, size_t{1} << 40, 8);
      });
      FAIL() << "no error";
    } catch (const ToolError& e) {
      ASSERT_THAT(e.what(), ::testing::StartsWith("MuJoCo stopped while stepping: mj_stackAlloc"));
    }
    deleteData(data);
    mj_deleteModel(model);
    mj_deleteSpec(spec);
  }
  EXPECT_EQ(messages.size(), 1000u);
  EXPECT_TRUE(std::filesystem::is_empty(folder));
  std::filesystem::current_path(previous);
  std::filesystem::remove_all(folder);
  installLogHandler(nullptr);
}

TEST(EngineGuard, NestedGuardsReturnToTheInnermost) {
  installLogHandler(nullptr);
  bool innerCaught = false;
  guarded("outer", [&] {
    // Only the test nests like this; the exception never crosses C code.
    try {
      guarded("inner", [] { mju_error("one"); });
    } catch (const ToolError& e) {
      innerCaught = std::string(e.what()) == "MuJoCo stopped while inner: one";
    }
  });
  EXPECT_TRUE(innerCaught);
  EXPECT_THROW(guarded("again", [] { mju_error("two"); }), ToolError);
}

}  // namespace
}  // namespace mcp::engine
