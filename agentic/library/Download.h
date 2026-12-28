// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace mcp::library {

// The only code of the fork that connects to other computers.
//
// Fetches https:// URLs, one after the other over the same connection where
// the server allows it. TLS is checked against the system's certificates.
// Redirects are followed, up to 5, to https:// only. Uses the proxy named by
// https_proxy / HTTPS_PROXY (an http:// proxy without credentials) unless
// no_proxy / NO_PROXY lists the host. Refuses everything when the network
// capability is off.
class Downloader {
 public:
  Downloader();
  ~Downloader();

  // The body of the reply, which may have at most maxBytes. Throws ToolError,
  // also when the call is cancelled or nothing arrives for a while.
  std::string get(const std::string& url, std::uint64_t maxBytes);

  // How long to wait while nothing arrives.
  void setPatience(std::chrono::milliseconds patience);

 private:
  struct Connection;
  std::unique_ptr<Connection> connection_;
  std::chrono::milliseconds patience_{30000};
};

// The most that one install may download: AGENTIC_MUJOCO_MAX_DOWNLOAD_MB
// megabytes, 256 when unset. Throws ToolError for an invalid value.
std::uint64_t maxDownloadBytes();

// Lowercase hex SHA-256.
std::string sha256Hex(const std::string& data);

namespace testing {
// Lets downloads use http:// on 127.0.0.1, for tests with a local server.
void allowLocalHttp(bool allow);
}  // namespace testing

}  // namespace mcp::library
