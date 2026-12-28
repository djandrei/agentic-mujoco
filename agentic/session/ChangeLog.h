// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace mcp {

struct Change {
  std::uint64_t seq = 0;
  std::string time;  // ISO-8601 UTC
  std::string kind;  // written | edited | renamed | deleted | exported | installed | removed
  std::string path;  // relative to the project
  std::string detail;

  nlohmann::json toJson() const;
};

// What the tools changed in one project since it was opened. For the thread
// that runs tools only.
class ChangeLog {
 public:
  static constexpr size_t kCapacity = 2000;

  const Change& add(std::string kind, std::string path, std::string detail = "");
  std::uint64_t lastSeq() const { return seq_; }
  std::vector<Change> since(std::uint64_t since, size_t limit = 0) const;

 private:
  std::deque<Change> changes_;
  std::uint64_t seq_ = 0;
};

}  // namespace mcp
