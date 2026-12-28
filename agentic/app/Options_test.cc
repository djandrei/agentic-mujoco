// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/app/Options.h"

#include "agentic/testing/Expect.h"

namespace mcp {
namespace {

using ::testing::HasSubstr;

TEST(Options, ReadsBothForms) {
  const auto options = parseOptions({"--mcp-port=7700", "--mcp-headless", "--mcp-token-file",
                                     "/run/token", "--project", "/work/p=1"});
  EXPECT_EQ(options.port, 7700);
  EXPECT_TRUE(options.headless);
  EXPECT_TRUE(options.wantsHeadless());
  EXPECT_EQ(options.tokenFile, "/run/token");
  EXPECT_EQ(options.project, "/work/p=1");
  EXPECT_FALSE(parseOptions({}).wantsHeadless());
}

TEST(Options, RefusesBadPorts) {
  for (const char* port : {"0", "-1", "65536", "99999999999", "77x", "", " 80"}) {
    ASSERT_THROW(parseOptions({std::string("--mcp-port=") + port}), OptionsError) << port;
  }
}

TEST(Options, RefusesWhatItWouldIgnore) {
  ASSERT_THROWS_WITH(parseOptions({"--mcp-stdio", "--mcp-token", "x"}), HasSubstr("stdio"));
  ASSERT_THROWS_WITH(parseOptions({"--mcp-token-file=x", "--mcp-stdio"}), HasSubstr("stdio"));
  ASSERT_THROWS_WITH(parseOptions({"--mcp-stdio", "--mcp-port=1"}), HasSubstr("together"));
  ASSERT_THROWS_WITH(parseOptions({"--mcp-prt=1"}), HasSubstr("unknown option '--mcp-prt=1'"));
  ASSERT_THROWS_WITH(parseOptions({"model.xml"}), HasSubstr("unknown option"));
  ASSERT_THROWS_WITH(parseOptions({"--project"}), HasSubstr("needs a value"));
  ASSERT_THROWS_WITH(parseOptions({"--mcp-headless=no"}), HasSubstr("takes no value"));
}

}  // namespace
}  // namespace mcp
