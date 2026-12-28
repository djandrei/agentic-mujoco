// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/app/Options.h"

#include <charconv>
#include <string>
#include <vector>

namespace mcp {

namespace {

int parsePort(const std::string& text) {
  int port = 0;
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), port);
  if (error != std::errc() || end != text.data() + text.size() || port < 1 || port > 65535) {
    throw OptionsError("--mcp-port must be a number from 1 to 65535, not '" + text + "'");
  }
  return port;
}

}  // namespace

Options parseOptions(const std::vector<std::string>& arguments) {
  Options options;
  bool tokenGiven = false;
  for (size_t i = 0; i < arguments.size(); ++i) {
    std::string name = arguments[i];
    std::string value;
    bool hasValue = false;
    const size_t equals = name.find('=');
    if (name.rfind("--", 0) == 0 && equals != std::string::npos) {
      value = name.substr(equals + 1);
      name.resize(equals);
      hasValue = true;
    }
    const auto flag = [&](bool& target) {
      if (hasValue) throw OptionsError(name + " takes no value");
      target = true;
    };
    const auto text = [&]() -> std::string {
      if (!hasValue) {
        if (i + 1 >= arguments.size()) throw OptionsError(name + " needs a value");
        value = arguments[++i];
      }
      if (value.empty()) throw OptionsError(name + " needs a value");
      return value;
    };
    if (name == "--help" || name == "-h") {
      flag(options.help);
    } else if (name == "--version") {
      flag(options.version);
    } else if (name == "--mcp-stdio") {
      flag(options.stdio);
    } else if (name == "--mcp-headless") {
      flag(options.headless);
    } else if (name == "--require-capture") {
      flag(options.requireCapture);
    } else if (name == "--mcp-port") {
      options.port = parsePort(text());
    } else if (name == "--mcp-token") {
      options.token = text();
      tokenGiven = true;
    } else if (name == "--mcp-token-file") {
      options.tokenFile = text();
      tokenGiven = true;
    } else if (name == "--project") {
      options.project = text();
    } else {
      throw OptionsError("unknown option '" + arguments[i] + "' (see --help)");
    }
  }
  if (options.stdio && tokenGiven) {
    throw OptionsError(
        "--mcp-token and --mcp-token-file apply to the HTTP server, not to --mcp-stdio");
  }
  if (options.stdio && options.port) {
    throw OptionsError("--mcp-stdio and --mcp-port cannot be used together");
  }
  return options;
}

std::string usage() {
  return "Usage: agentic-mujoco [options]\n"
         "\n"
         "Serves MuJoCo to AI agents through the Model Context Protocol (MCP).\n"
         "Without options it opens the viewer and serves over HTTP on 127.0.0.1:" +
         std::to_string(Options::kDefaultPort) +
         ".\n"
         "\n"
         "  --project DIR          open this project folder (it must exist)\n"
         "  --mcp-port PORT        HTTP port\n"
         "  --mcp-headless         serve over HTTP without a window\n"
         "  --mcp-stdio            serve over standard input and output, without a window\n"
         "  --mcp-token TOKEN      bearer token for HTTP (random when omitted)\n"
         "  --mcp-token-file FILE  write the token to FILE once the server listens,\n"
         "                         and remove it on exit\n"
         "  --require-capture      fail at startup when pictures cannot be drawn\n"
         "  --version, --help\n"
         "\n"
         "AGENTIC_CAPABILITIES_OFF=network switches off every tool that downloads.\n";
}

}  // namespace mcp
