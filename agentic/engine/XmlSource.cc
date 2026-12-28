// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/XmlSource.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mcp::engine {

namespace {

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

bool isNameChar(char c) {
  const auto u = static_cast<unsigned char>(c);
  return std::isalnum(u) || u >= 128 || c == '_' || c == ':' || c == '-' || c == '.';
}

void appendUtf8(std::string& out, uint32_t code) {
  if (code < 0x80) {
    out += static_cast<char>(code);
  } else if (code < 0x800) {
    out += static_cast<char>(0xC0 | (code >> 6));
    out += static_cast<char>(0x80 | (code & 0x3F));
  } else if (code < 0x10000) {
    out += static_cast<char>(0xE0 | (code >> 12));
    out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
    out += static_cast<char>(0x80 | (code & 0x3F));
  } else {
    out += static_cast<char>(0xF0 | (code >> 18));
    out += static_cast<char>(0x80 | ((code >> 12) & 0x3F));
    out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
    out += static_cast<char>(0x80 | (code & 0x3F));
  }
}

// Decodes entities and line ends as tinyxml2 does; an unknown entity is kept.
std::string decode(std::string_view raw) {
  std::string out;
  out.reserve(raw.size());
  for (size_t i = 0; i < raw.size(); ++i) {
    if (raw[i] == '\r') {
      out += '\n';
      if (i + 1 < raw.size() && raw[i + 1] == '\n') ++i;
      continue;
    }
    if (raw[i] != '&') {
      out += raw[i];
      continue;
    }
    const size_t semicolon = raw.find(';', i);
    if (semicolon == std::string_view::npos) {
      out += '&';
      continue;
    }
    const std::string_view name = raw.substr(i + 1, semicolon - i - 1);
    if (name == "lt") {
      out += '<';
    } else if (name == "gt") {
      out += '>';
    } else if (name == "amp") {
      out += '&';
    } else if (name == "quot") {
      out += '"';
    } else if (name == "apos") {
      out += '\'';
    } else if (name.size() > 1 && name[0] == '#') {
      const bool hex = name[1] == 'x';
      const std::string digits(name.substr(hex ? 2 : 1));
      char* end = nullptr;
      const unsigned long code = std::strtoul(digits.c_str(), &end, hex ? 16 : 10);
      if (digits.empty() || *end || code == 0 || code > 0x10FFFF) {
        out += '&';
        continue;
      }
      appendUtf8(out, static_cast<uint32_t>(code));
    } else {
      out += '&';
      continue;
    }
    i = semicolon;
  }
  return out;
}

std::string encode(const std::string& value, char quote) {
  std::string out;
  for (const char c : value) {
    if (c == '&') {
      out += "&amp;";
    } else if (c == '<') {
      out += "&lt;";
    } else if (c == quote) {
      out += quote == '"' ? "&quot;" : "&apos;";
    } else if (static_cast<unsigned char>(c) < ' ') {
      out += "&#" + std::to_string(static_cast<int>(c)) + ";";  // keep line numbers as they are
    } else {
      out += c;
    }
  }
  return out;
}

}  // namespace

const XmlAttribute* XmlElement::find(const std::string& name) const {
  for (const auto& attribute : attributes) {
    if (attribute.name == name) return &attribute;
  }
  return nullptr;
}

std::string XmlElement::value(const std::string& name) const {
  const auto* attribute = find(name);
  return attribute ? attribute->value : "";
}

XmlSource::XmlSource(std::string text) : text_(std::move(text)) {
  lineStarts_.push_back(0);
  for (size_t i = 0; i < text_.size(); ++i) {
    if (text_[i] == '\n') lineStarts_.push_back(i + 1);
  }
  parse();
}

int XmlSource::lineOf(size_t offset) const {
  const auto next = std::upper_bound(lineStarts_.begin(), lineStarts_.end(), offset);
  return static_cast<int>(next - lineStarts_.begin());
}

void XmlSource::parse() {
  const std::string_view s = text_;
  size_t at = s.substr(0, 3) == "\xEF\xBB\xBF" ? 3 : 0;
  std::vector<int> open;
  const auto fail = [&](const std::string& message, size_t offset) {
    throw XmlError(message, lineOf(std::min(offset, s.size())));
  };
  const auto skipPast = [&](std::string_view closing, const char* what) {
    const size_t found = s.find(closing, at);
    if (found == std::string_view::npos) fail(std::string("unterminated ") + what, at);
    at = found + closing.size();
  };
  const auto skipSpace = [&] {
    while (at < s.size() && isSpace(s[at])) ++at;
  };
  const auto readName = [&] {
    const size_t begin = at;
    while (at < s.size() && isNameChar(s[at])) ++at;
    if (at == begin) fail("expected a name", at);
    return std::string(s.substr(begin, at - begin));
  };

  while (true) {
    at = s.find('<', at);
    if (at == std::string_view::npos) break;
    if (s.compare(at, 4, "<!--") == 0) {
      skipPast("-->", "comment");
    } else if (s.compare(at, 9, "<![CDATA[") == 0) {
      skipPast("]]>", "CDATA section");
    } else if (s.compare(at, 2, "<?") == 0) {
      skipPast("?>", "declaration");
    } else if (s.compare(at, 2, "<!") == 0) {
      skipPast(">", "declaration");
    } else if (s.compare(at, 2, "</") == 0) {
      const size_t begin = at;
      at += 2;
      const std::string tag = readName();
      skipSpace();
      if (at >= s.size() || s[at] != '>') fail("malformed closing tag '" + tag + "'", begin);
      ++at;
      if (open.empty() || elements_[open.back()].tag != tag) {
        fail("closing tag '" + tag + "' does not match", begin);
      }
      elements_[open.back()].end = at;
      open.pop_back();
    } else {
      XmlElement element;
      element.begin = at;
      element.line = lineOf(at);
      ++at;
      element.tag = readName();
      element.tagEnd = at;
      if (open.empty() && !elements_.empty()) fail("more than one root element", element.begin);
      bool closed = false;
      while (true) {
        skipSpace();
        if (at >= s.size()) fail("unterminated element '" + element.tag + "'", element.begin);
        if (s[at] == '>') {
          ++at;
          break;
        }
        if (s.compare(at, 2, "/>") == 0) {
          at += 2;
          closed = true;
          break;
        }
        XmlAttribute attribute;
        attribute.begin = at;
        attribute.name = readName();
        skipSpace();
        if (at >= s.size() || s[at] != '=') {
          fail("attribute '" + attribute.name + "' has no value", attribute.begin);
        }
        ++at;
        skipSpace();
        if (at >= s.size() || (s[at] != '"' && s[at] != '\'')) {
          fail("the value of '" + attribute.name + "' is not quoted", attribute.begin);
        }
        attribute.quote = s[at++];
        attribute.valueBegin = at;
        attribute.valueEnd = s.find(attribute.quote, at);
        if (attribute.valueEnd == std::string_view::npos) {
          fail("the value of '" + attribute.name + "' is not terminated", attribute.begin);
        }
        attribute.value =
            decode(s.substr(attribute.valueBegin, attribute.valueEnd - attribute.valueBegin));
        at = attribute.valueEnd + 1;
        if (element.find(attribute.name)) {
          fail("attribute '" + attribute.name + "' is given twice", attribute.begin);
        }
        element.attributes.push_back(std::move(attribute));
      }
      element.end = at;
      element.parent = open.empty() ? -1 : open.back();
      const int index = static_cast<int>(elements_.size());
      if (element.parent >= 0) elements_[element.parent].children.push_back(index);
      elements_.push_back(std::move(element));
      if (!closed) open.push_back(index);
    }
  }
  if (!open.empty()) {
    const auto& element = elements_[open.back()];
    fail("element '" + element.tag + "' is not closed", element.begin);
  }
  if (elements_.empty()) fail("no element found", 0);
}

std::string XmlSource::withAttribute(int index, const std::string& name,
                                     const std::optional<std::string>& value) const {
  const XmlElement& element = elements_.at(index);
  std::string result = text_;
  if (const auto* attribute = element.find(name)) {
    if (value) {
      return result.replace(attribute->valueBegin, attribute->valueEnd - attribute->valueBegin,
                            encode(*value, attribute->quote));
    }
    size_t begin = attribute->begin;
    while (begin > element.tagEnd && isSpace(text_[begin - 1])) --begin;
    return result.erase(begin, attribute->valueEnd + 1 - begin);
  }
  if (!value) return result;
  const size_t at =
      element.attributes.empty() ? element.tagEnd : element.attributes.back().valueEnd + 1;
  return result.insert(at, " " + name + "=\"" + encode(*value, '"') + "\"");
}

}  // namespace mcp::engine
