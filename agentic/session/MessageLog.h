// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace mcp {

struct LogMessage {
  std::uint64_t seq = 0;
  std::string severity = "info";  // error | warning | info
  std::string source;             // engine | model | check | simulation | library
  std::string text;
  std::string code;     // stable name of a design warning, or empty
  std::string file;     // relative to the project, or empty
  int line = 0;         // 1-based, 0 when unknown
  std::string element;  // such as "joint 'shoulder'", or empty

  nlohmann::json toJson() const;
};

// Process-wide ring buffer of messages with increasing sequence numbers, so
// that log_get can page through them. Thread-safe: MuJoCo may report from its
// own threads.
class MessageLog {
 public:
  static constexpr size_t kCapacity = 5000;

  static MessageLog& instance();

  // Assigns the sequence number and returns the stored message.
  LogMessage record(LogMessage message);

  std::uint64_t lastSeq() const;
  // Messages with seq > since, oldest first, at most `limit` (0 = all).
  std::vector<LogMessage> since(std::uint64_t since, size_t limit = 0) const;

 private:
  mutable std::mutex mutex_;
  std::deque<LogMessage> buffer_;
  std::uint64_t seq_ = 0;
};

}  // namespace mcp
