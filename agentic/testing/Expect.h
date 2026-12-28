// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <exception>
#include <stdexcept>
#include <string>

namespace mcp::testing {

// Reports a failure and ends the test, also from functions that return a value.
inline void require(bool ok, const char* expression, const char* file, int line) {
  if (ok) return;
  ADD_FAILURE_AT(file, line) << expression;
  throw std::logic_error("requirement not met");
}

}  // namespace mcp::testing

#define REQUIRE(...) \
  ::mcp::testing::require(static_cast<bool>(__VA_ARGS__), #__VA_ARGS__, __FILE__, __LINE__)
#define REQUIRE_FALSE(...) \
  ::mcp::testing::require(!static_cast<bool>(__VA_ARGS__), #__VA_ARGS__, __FILE__, __LINE__)

// Expects `expression` to throw an exception whose message matches `matcher`.
#define ASSERT_THROWS_WITH(expression, matcher)    \
  do {                                             \
    try {                                          \
      static_cast<void>(expression);               \
      FAIL() << #expression << " did not throw";   \
    } catch (const std::exception& e) {            \
      ASSERT_THAT(std::string(e.what()), matcher); \
    }                                              \
  } while (false)
