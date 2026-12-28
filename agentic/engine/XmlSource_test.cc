// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/XmlSource.h"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <string>

#include "tinyxml2.h"

namespace mcp::engine {
namespace {

namespace fs = std::filesystem;

// Walks both parsers' elements together and compares everything they share.
void compareWithTinyxml(const XmlSource& source, const tinyxml2::XMLElement* root) {
  size_t next = 0;
  std::function<void(const tinyxml2::XMLElement*)> walk = [&](const tinyxml2::XMLElement* e) {
    ASSERT_LT(next, source.elements().size());
    const XmlElement& mine = source.elements()[next++];
    ASSERT_EQ(mine.tag, e->Name());
    ASSERT_EQ(mine.line, e->GetLineNum()) << mine.tag;
    size_t count = 0;
    for (const auto* a = e->FirstAttribute(); a; a = a->Next(), ++count) {
      ASSERT_LT(count, mine.attributes.size());
      ASSERT_EQ(mine.attributes[count].name, a->Name());
      ASSERT_EQ(mine.attributes[count].value, a->Value());
    }
    ASSERT_EQ(count, mine.attributes.size());
    for (const auto* c = e->FirstChildElement(); c; c = c->NextSiblingElement()) {
      walk(c);
      if (::testing::Test::HasFatalFailure()) return;
    }
  };
  walk(root);
  ASSERT_EQ(next, source.elements().size());
}

TEST(XmlSource, AgreesWithTinyxmlOnEveryUpstreamFile) {
  int compared = 0;
  for (const char* folder : {"model", "test", "doc", "src"}) {
    for (const auto& entry :
         fs::recursive_directory_iterator(fs::path(AGENTIC_SOURCE_ROOT) / folder)) {
      if (entry.path().extension() != ".xml") continue;
      SCOPED_TRACE(entry.path().string());
      std::ifstream in(entry.path(), std::ios::binary);
      std::stringstream buffer;
      buffer << in.rdbuf();
      tinyxml2::XMLDocument document;
      if (document.Parse(buffer.str().c_str()) != tinyxml2::XML_SUCCESS) continue;
      const XmlSource source(buffer.str());
      compareWithTinyxml(source, document.RootElement());
      if (HasFatalFailure()) return;
      ++compared;
    }
  }
  EXPECT_GT(compared, 300);
}

const char* const kHard =
    "\xEF\xBB\xBF<?xml version='1.0'?>\r\n<!-- a <joint name=\"no\"/> comment -->\r\n"
    "<mujoco>\r\n\t<body name='a &amp; b'   pos = \"0 0\t1\" ><geom size='.1'/><geom/></body>\r\n"
    "<b><![CDATA[<geom size=\"9\"/>]]></b>\r\n</mujoco>\r\n";

TEST(XmlSource, HardFile) {
  const XmlSource source(kHard);
  ASSERT_EQ(source.elements().size(), 5u);
  const auto& body = source.elements()[1];
  EXPECT_EQ(body.value("name"), "a & b");
  EXPECT_EQ(body.value("pos"), "0 0\t1");
  EXPECT_EQ(body.line, 4);
  EXPECT_THAT(body.children, ::testing::ElementsAre(2, 3));
}

// Replaces the first `from` in the text: what an edit is expected to do.
std::string swapped(std::string text, const std::string& from, const std::string& to) {
  return text.replace(text.find(from), from.size(), to);
}

TEST(XmlSource, EditsTouchNothingElse) {
  const XmlSource source(kHard);
  EXPECT_EQ(source.withAttribute(1, "pos", "1 2 3"), swapped(kHard, "0 0\t1", "1 2 3"));
  EXPECT_EQ(source.withAttribute(1, "name", "it's <&"),
            swapped(kHard, "a &amp; b", "it&apos;s &lt;&amp;"));
  EXPECT_EQ(source.withAttribute(2, "mass", "\"2\""),
            swapped(kHard, "size='.1'", "size='.1' mass=\"&quot;2&quot;\""));
  EXPECT_EQ(source.withAttribute(3, "size", "1"), swapped(kHard, "<geom/>", "<geom size=\"1\"/>"));
  EXPECT_EQ(source.withAttribute(1, "pos", std::nullopt),
            swapped(kHard, "   pos = \"0 0\t1\"", ""));
  EXPECT_EQ(source.withAttribute(3, "size", std::nullopt), kHard);
}

TEST(XmlSource, BrokenTextNamesTheLine) {
  const auto message = [](const std::string& text) -> std::string {
    try {
      XmlSource source(text);
    } catch (const XmlError& e) {
      return e.what();
    }
    return "accepted";
  };
  EXPECT_THAT(message(""), ::testing::HasSubstr("no element"));
  EXPECT_EQ(message("<a>\n<b>\n</a>"), "closing tag 'a' does not match, line 3");
  EXPECT_EQ(message("<a>\n<b x=1/></a>"), "the value of 'x' is not quoted, line 2");
  EXPECT_EQ(message("<a>\n<b x='1' x='2'/></a>"), "attribute 'x' is given twice, line 2");
  EXPECT_EQ(message("<a>\n\n<b"), "unterminated element 'b', line 3");
  EXPECT_EQ(message("<a><!-- "), "unterminated comment, line 1");
  EXPECT_EQ(message("<a/>\n<b/>"), "more than one root element, line 2");
}

TEST(XmlSource, SurvivesEveryTruncation) {
  const std::string text = kHard;
  for (size_t n = 0; n < text.size(); ++n) {
    try {
      XmlSource source(text.substr(0, n));
    } catch (const XmlError&) {
    }
  }
}

}  // namespace
}  // namespace mcp::engine
