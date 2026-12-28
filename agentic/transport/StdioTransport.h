// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <functional>
#include <iosfwd>
#include <mutex>

#include <nlohmann/json.hpp>
#include "agentic/protocol/Server.h"
#include "agentic/transport/Transport.h"

namespace mcp {

// MCP stdio transport: newline-delimited JSON-RPC messages on an input and an
// output stream. The process's stdout must carry nothing else while this runs;
// see app/Headless.cc.
// Input is read on its own thread, so that messages are received while a call
// runs; they are handled in order on the thread that called run().
class StdioTransport {
 public:
  StdioTransport(Server& server, std::istream& in, std::ostream& out,
                 Executor executor = directExecutor);

  // Handles messages until end of input, including those still waiting then.
  // When `stop` becomes true, the call that runs is finished and `onStop` is
  // called, which must end the process: the reading thread cannot be woken.
  // Returns 0.
  int run(const std::function<bool()>& stop = nullptr,
          const std::function<void()>& onStop = nullptr);

  // Writes one message; safe to call from any thread (used for notifications).
  void send(const nlohmann::json& message);

 private:
  Server& server_;
  std::istream& in_;
  std::ostream& out_;
  Executor executor_;
  std::mutex writeMutex_;
};

}  // namespace mcp
