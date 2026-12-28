// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "agentic/docs/SearchIndex.h"

namespace mcp::docs {

using nlohmann::json;

// The documentation in the program: our own guides, and MuJoCo's manual and
// MJCF reference as made by make_manual.py. Read when it is first used.
class Manual {
 public:
  static const Manual& instance();

  const std::vector<Page>& pages() const { return pages_; }
  const SearchIndex& index() const { return *index_; }
  // A page by its id or by the name of any place in it, as links give it.
  // Throws ToolError that suggests others.
  const Page& page(const std::string& name) const;

  const json& elements() const { return elements_; }
  // The elements with this tag, such as "joint", or path, such as
  // "equality/joint"; the one that is usually meant comes first. Throws
  // ToolError that suggests others.
  std::vector<const json*> elementsNamed(const std::string& name) const;

 private:
  Manual();
  std::vector<Page> pages_;
  json anchors_, elements_;
  std::unique_ptr<SearchIndex> index_;
};

}  // namespace mcp::docs
