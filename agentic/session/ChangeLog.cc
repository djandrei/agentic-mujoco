// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/session/ChangeLog.h"

#include <ctime>
#include <string>
#include <utility>
#include <vector>

namespace mcp {

nlohmann::json Change::toJson() const {
  nlohmann::json j{{"seq", seq}, {"time", time}, {"kind", kind}, {"path", path}};
  if (!detail.empty()) j["detail"] = detail;
  return j;
}

const Change& ChangeLog::add(std::string kind, std::string path, std::string detail) {
  const std::time_t now = std::time(nullptr);
  std::tm utc{};
  gmtime_r(&now, &utc);
  char text[32];
  std::strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%SZ", &utc);
  changes_.push_back(Change{++seq_, text, std::move(kind), std::move(path), std::move(detail)});
  if (changes_.size() > kCapacity) changes_.pop_front();
  return changes_.back();
}

std::vector<Change> ChangeLog::since(std::uint64_t since, size_t limit) const {
  std::vector<Change> result;
  for (const auto& change : changes_) {
    if (change.seq <= since) continue;
    if (limit && result.size() >= limit) break;
    result.push_back(change);
  }
  return result;
}

}  // namespace mcp
