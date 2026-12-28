// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

namespace mcp::docs {

struct Page {
  std::string id;
  std::string title;
  std::string path;   // the headings above it
  std::string scope;  // guide | manual | reference
  std::string text;
  std::string keywords;  // more words to find it by
};

struct Hit {
  const Page* page = nullptr;
  double score = 0;
  std::string excerpt;
};

// Finds pages by words. Ranks them with BM25; words in a title or path count
// more, and so do names that are written like the identifier they are.
class SearchIndex {
 public:
  // The pages must stay where they are.
  explicit SearchIndex(const std::vector<Page>& pages);

  // Best first. An empty scope is every scope.
  std::vector<Hit> search(const std::string& query, const std::string& scope, size_t limit) const;

  // Lower case, without endings such as -s and -ing, and without words such as
  // "how" and "the".
  static std::vector<std::string> wordsOf(const std::string& text);

 private:
  const std::vector<Page>& pages_;
  std::map<std::string, std::map<size_t, double>> occurrences_;  // word to page to weight
  std::vector<double> lengths_;
  double meanLength_ = 1;
};

}  // namespace mcp::docs
