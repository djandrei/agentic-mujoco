// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

// The text of one XML file with the exact position of every element and
// attribute, so that a value can be changed without touching any other byte.
// (tinyxml2, which MuJoCo parses with, keeps only line numbers.)
namespace mcp::engine {

class XmlError : public std::runtime_error {
 public:
  XmlError(const std::string& message, int line)
      : std::runtime_error(message + ", line " + std::to_string(line)), line_(line) {}
  int line() const { return line_; }

 private:
  int line_;
};

struct XmlAttribute {
  std::string name;
  std::string value;  // decoded
  size_t begin = 0;   // of the name
  size_t valueBegin = 0;
  size_t valueEnd = 0;  // of the raw text between the quotes
  char quote = '"';
};

struct XmlElement {
  std::string tag;
  int parent = -1;  // index into elements(); -1 for the root
  int line = 0;     // 1-based line of '<'
  size_t begin = 0;
  size_t tagEnd = 0;  // just after the tag name: where a first attribute goes
  size_t end = 0;     // just after the element
  std::vector<XmlAttribute> attributes;
  std::vector<int> children;

  const XmlAttribute* find(const std::string& name) const;
  // The value of an attribute, or "" when it is missing.
  std::string value(const std::string& name) const;
};

class XmlSource {
 public:
  // Throws XmlError when the text is not well-formed.
  explicit XmlSource(std::string text);

  const std::string& text() const { return text_; }
  // In document order; the root is first.
  const std::vector<XmlElement>& elements() const { return elements_; }
  int lineOf(size_t offset) const;

  // The text with one attribute set, or removed when `value` is nullopt. All
  // other bytes stay the same.
  std::string withAttribute(int element, const std::string& name,
                            const std::optional<std::string>& value) const;

 private:
  void parse();

  std::string text_;
  std::vector<XmlElement> elements_;
  std::vector<size_t> lineStarts_;
};

}  // namespace mcp::engine
