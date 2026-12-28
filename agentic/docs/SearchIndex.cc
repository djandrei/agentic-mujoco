// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/docs/SearchIndex.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace mcp::docs {

namespace {

std::string lower(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return text;
}

// Makes "motors", "gripping" and "stability" meet "motor", "grip" and "stable"
// halfway. Coarse, but the same for questions and pages.
std::string stem(std::string word) {
  static const char* const kEndings[] = {"ability", "ings", "ing", "able", "ies", "ed",
                                         "es",      "ly",   "s",   "y",    "e"};
  if (word.find('_') != std::string::npos) return word;
  for (const std::string ending : kEndings) {
    if (word.size() >= ending.size() + 3 && word.ends_with(ending)) {
      word.erase(word.size() - ending.size());
      break;
    }
  }
  const size_t n = word.size();
  if (n > 3 && word[n - 1] == word[n - 2]) word.pop_back();  // gripp(ing)
  return word;
}

// Part of a page around the first place where many of the words are.
std::string excerptOf(const std::string& text, const std::set<std::string>& wanted) {
  constexpr size_t kLength = 240;
  size_t best = 0, most = 0;
  for (size_t start = 0; start < text.size(); start += kLength / 2) {
    std::set<std::string> found;
    for (const auto& word : SearchIndex::wordsOf(text.substr(start, kLength))) {
      if (wanted.count(word)) found.insert(word);
    }
    if (found.size() > most) {
      most = found.size();
      best = start;
    }
  }
  // from word to word
  while (best > 0 && !std::isspace(static_cast<unsigned char>(text[best]))) ++best;
  size_t end = std::min(text.size(), best + kLength);
  while (end < text.size() && !std::isspace(static_cast<unsigned char>(text[end]))) ++end;
  std::string part;
  for (size_t i = best; i < end; ++i) {
    const bool space = std::isspace(static_cast<unsigned char>(text[i]));
    if (!space) {
      part += text[i];
    } else if (!part.empty() && part.back() != ' ') {
      part += ' ';
    }
  }
  return (best ? "... " : "") + part + (end < text.size() ? " ..." : "");
}

}  // namespace

std::vector<std::string> SearchIndex::wordsOf(const std::string& text) {
  static const std::set<std::string> kCommon{
      "a",     "add",    "an",   "and",  "are",   "as",    "at",    "be",   "by",    "can",
      "do",    "does",   "for",  "from", "get",   "have",  "how",   "i",    "if",    "in",
      "into",  "is",     "it",   "its",  "make",  "me",    "must",  "my",   "of",    "on",
      "or",    "should", "so",   "that", "the",   "their", "them",  "then", "there", "they",
      "this",  "to",     "use",  "used", "using", "want",  "was",   "what", "when",  "where",
      "which", "why",    "will", "with", "you",   "your",  "mujoco"};
  std::vector<std::string> words;
  std::string word;
  const auto finish = [&] {
    if (word.size() > 1 && !kCommon.count(word)) words.push_back(stem(word));
    word.clear();
  };
  for (const char c : lower(text)) {
    if (std::isalnum(static_cast<unsigned char>(c)) || c == '_') {
      word += c;
    } else {
      finish();
    }
  }
  finish();
  return words;
}

SearchIndex::SearchIndex(const std::vector<Page>& pages) : pages_(pages) {
  constexpr double kInTitle = 8, kInPath = 2;
  double total = 0;
  for (size_t i = 0; i < pages.size(); ++i) {
    double length = 0;
    for (const auto& word : wordsOf(pages[i].text)) {
      occurrences_[word][i] += 1;
      length += 1;
    }
    for (const auto& word : wordsOf(pages[i].title + " " + pages[i].id)) {
      occurrences_[word][i] += kInTitle;
    }
    for (const auto& word : wordsOf(pages[i].keywords)) occurrences_[word][i] += kInTitle;
    for (const auto& word : wordsOf(pages[i].path)) occurrences_[word][i] += kInPath;
    lengths_.push_back(length);
    total += length;
  }
  if (!pages.empty()) meanLength_ = std::max(1.0, total / static_cast<double>(pages.size()));
}

std::vector<Hit> SearchIndex::search(const std::string& query, const std::string& scope,
                                     size_t limit) const {
  const auto list = wordsOf(query);
  const std::set<std::string> words(list.begin(), list.end());
  std::map<size_t, double> scores;
  std::map<size_t, int> matches;
  const double count = static_cast<double>(pages_.size());
  for (const auto& word : words) {
    const auto found = occurrences_.find(word);
    if (found == occurrences_.end()) continue;
    const double pages = static_cast<double>(found->second.size());
    const double rarity = std::log(1 + (count - pages + 0.5) / (pages + 0.5));
    for (const auto& [page, weight] : found->second) {
      constexpr double kSaturation = 1.5, kLengthMatters = 0.6;
      const double norm = 1 - kLengthMatters + kLengthMatters * lengths_[page] / meanLength_;
      scores[page] += rarity * weight * (kSaturation + 1) / (weight + kSaturation * norm);
      ++matches[page];
    }
  }
  std::vector<Hit> hits;
  for (const auto& [page, score] : scores) {
    if (!scope.empty() && pages_[page].scope != scope) continue;
    // pages with all the words before those that repeat one of them
    const double share = static_cast<double>(matches[page]) / static_cast<double>(words.size());
    hits.push_back({&pages_[page], score * (0.4 + 0.6 * share), ""});
  }
  std::stable_sort(hits.begin(), hits.end(),
                   [](const Hit& a, const Hit& b) { return a.score > b.score; });
  if (hits.size() > limit) hits.resize(limit);
  for (Hit& hit : hits) hit.excerpt = excerptOf(hit.page->text, words);
  return hits;
}

}  // namespace mcp::docs
