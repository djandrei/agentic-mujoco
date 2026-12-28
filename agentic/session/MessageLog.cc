// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/session/MessageLog.h"

#include <mutex>
#include <utility>
#include <vector>

namespace mcp {

nlohmann::json LogMessage::toJson() const {
  nlohmann::json j{{"severity", severity}, {"text", text}};
  if (seq) j["seq"] = seq;
  if (!source.empty()) j["source"] = source;
  if (!code.empty()) j["code"] = code;
  if (!file.empty()) j["file"] = file;
  if (line > 0) j["line"] = line;
  if (!element.empty()) j["element"] = element;
  return j;
}

MessageLog& MessageLog::instance() {
  static MessageLog log;
  return log;
}

LogMessage MessageLog::record(LogMessage message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  message.seq = ++seq_;
  buffer_.push_back(message);
  while (buffer_.size() > kCapacity) buffer_.pop_front();
  return message;
}

std::uint64_t MessageLog::lastSeq() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return seq_;
}

std::vector<LogMessage> MessageLog::since(std::uint64_t since, size_t limit) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::vector<LogMessage> result;
  for (const auto& entry : buffer_) {
    if (entry.seq <= since) continue;
    if (limit && result.size() >= limit) break;
    result.push_back(entry);
  }
  return result;
}

}  // namespace mcp
