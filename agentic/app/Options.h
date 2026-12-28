// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <stdexcept>
#include <string>
#include <vector>

namespace mcp {

// Command-line options, named as in the sibling forks.
struct Options {
  static constexpr int kDefaultPort = 7647;

  bool help = false;
  bool version = false;
  bool stdio = false;           // --mcp-stdio
  int port = 0;                 // --mcp-port; 0 when not given
  bool headless = false;        // --mcp-headless
  std::string token;            // --mcp-token
  std::string tokenFile;        // --mcp-token-file
  std::string project;          // --project
  bool requireCapture = false;  // --require-capture

  // True when the options ask for a server without a window.
  bool wantsHeadless() const { return stdio || headless; }
};

class OptionsError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Accepts "--name value" and "--name=value". Throws OptionsError for unknown
// options, missing values, and combinations that make no sense.
Options parseOptions(const std::vector<std::string>& arguments);

std::string usage();

}  // namespace mcp
