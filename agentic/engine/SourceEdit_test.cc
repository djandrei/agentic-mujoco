// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/SourceEdit.h"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

namespace mcp::engine {
namespace {

using ::testing::HasSubstr;

using Texts = std::map<std::string, std::string>;

EditResult edit(const Texts& texts, const json& edits) {
  std::vector<Edit> list;
  for (const auto& e : edits.is_array() ? edits : json::array({edits}))
    list.push_back(parseEdit(e));
  return applyEdits(texts, list);
}

std::string failure(const Texts& texts, const json& edits) {
  try {
    edit(texts, edits);
  } catch (const ToolError& e) {
    return e.what();
  }
  return "no failure";
}

// Every difficulty at once: comments, tabs, CRLF, both quotes, entities, several
// elements on a line, odd spacing, a byte order mark, no newline at the end.
const std::string kHard =
    "\xEF\xBB\xBF<?xml version='1.0'?>\r\n<!-- <joint name=\"a\"/> -->\r\n<mujoco model='q&amp;a'>"
    "\r\n\t<worldbody>\t<body name = 'b'><joint name=\"a\"  damping = '1' /><joint name='c'/>"
    "<geom size=\"1\"/>\r\n<geom\r\n\t\tsize='2'\r\n\t\trgba='1 0 0 1'/></body>\r\n\t</worldbody>"
    "<!-- end -->\r\n</mujoco>";

TEST(SourceEdit, OnlyTheEditedBytesChange) {
  const Texts texts{{"m.xml", kHard}};
  const auto expect = [&](const json& change, const std::string& from, const std::string& to) {
    std::string wanted = kHard;
    const size_t place = wanted.find(from);
    ASSERT_NE(place, std::string::npos);
    wanted.replace(place, from.size(), to);
    EXPECT_EQ(edit(texts, change).files.at("m.xml"), wanted) << change;
  };
  expect({{"target", "joint:a"}, {"set", {{"damping", 2.5}}}}, "damping = '1'", "damping = '2.5'");
  expect({{"target", "joint:c"}, {"set", {{"range", {-1, 0.1}}}}}, "name='c'",
         "name='c' range=\"-1 0.1\"");
  expect({{"target", "body:b > geom#2"}, {"set", {{"size", "3"}}}}, "size='2'", "size='3'");
  expect({{"target", "geom"}, {"line", 5}, {"set", {{"size", 9}}}}, "size='2'", "size='9'");
  expect({{"target", "geom#2"}, {"set", {{"rgba", nullptr}}}}, "\r\n\t\trgba='1 0 0 1'", "");
  expect({{"target", "mujoco"}, {"set", {{"model", "it's <x> & \"y\""}}}}, "'q&amp;a'",
         "'it&apos;s &lt;x> &amp; \"y\"'");
}

TEST(SourceEdit, AmbiguousAndUnknownTargetsAreRefused) {
  const Texts texts{{"m.xml", kHard}};
  EXPECT_THAT(
      failure(texts, {{"target", "geom"}, {"set", {{"size", 1}}}}),
      AllOf(HasSubstr("could mean 2 elements"), HasSubstr("m.xml:4"), HasSubstr("m.xml:5")));
  EXPECT_THAT(failure(texts, {{"target", "joint:x"}, {"set", {{"damping", 1}}}}),
              HasSubstr("There are: joint 'a' at m.xml:4, joint 'c' at m.xml:4"));
  EXPECT_THAT(failure(texts, {{"target", "geom#3"}, {"set", {{"size", 1}}}}),
              HasSubstr("only 2 matches"));
  EXPECT_THAT(failure(texts, {{"target", "joint:c"}, {"set", {{"damping", nullptr}}}}),
              HasSubstr("no attribute 'damping' to remove"));
  EXPECT_THAT(failure(texts, {{"target", ""}, {"set", {{"a", 1}}}}), HasSubstr("not understood"));
  EXPECT_THAT(failure(texts, {{"target", "joint:a"}, {"set", {{"x=\"1\" y", 1}}}}),
              HasSubstr("not an attribute name"));
  EXPECT_THAT(failure(texts, {{"target", "joint:a"}, {"file", "n.xml"}, {"set", {{"a", 1}}}}),
              HasSubstr("not a file of this model"));
}

TEST(SourceEdit, NotesSayWhatElseChanges) {
  const Texts texts{{"m.xml", R"(<mujoco>
    <default><joint damping="1"/>
      <default class="arm"><joint armature="2"/><default class="hand"/></default></default>
    <asset><model name="w" file="sub/wheel.xml"/></asset>
    <worldbody>
      <body name="b" childclass="hand"><joint name="j"/></body>
      <replicate count="3"><geom name="g" size="1"/></replicate>
    </worldbody>
    <actuator><position name="j" joint="j"/></actuator>
  </mujoco>)"},
                    {"sub/wheel.xml", "<mujoco><worldbody><geom name='w'/></worldbody></mujoco>"}};
  const auto notes = [&](const json& change) {
    std::string all;
    const EditResult result = edit(texts, change);
    for (const auto& note : result.changes.at(0).notes) all += note + "\n";
    return all;
  };
  EXPECT_THAT(notes({{"target", "joint:j"}, {"set", {{"armature", 1}}}}),
              HasSubstr("took the value \"2\" from the default class 'arm'"));
  EXPECT_THAT(notes({{"target", "joint:j"}, {"set", {{"damping", 1}}}}),
              HasSubstr("from the default class 'main'"));
  EXPECT_THAT(notes({{"target", "default:arm > joint"}, {"set", {{"armature", 1}}}}),
              HasSubstr("every element that uses the default class 'arm'"));
  EXPECT_THAT(notes({{"target", "geom:g"}, {"set", {{"size", 2}}}}), HasSubstr("every copy"));
  EXPECT_THAT(notes({{"target", "geom:w"}, {"set", {{"size", 2}}}}), HasSubstr("sub-model"));
  EXPECT_EQ(edit(texts, {{"target", "actuator:j"}, {"set", {{"kp", 5}}}}).changes[0].element,
            "position 'j'");
}

TEST(SourceEdit, NumbersKeepTheirPrecision) {
  EXPECT_EQ(attributeText(0.1), "0.1");
  EXPECT_EQ(attributeText(3.0), "3");
  EXPECT_EQ(attributeText(1.0 / 3), "0.3333333333333333");
  EXPECT_EQ(attributeText({1, 2.5, -1e-9}), "1 2.5 -1e-09");
  EXPECT_EQ(attributeText(true), "true");
  EXPECT_THROW(attributeText({"a"}), ToolError);
}

}  // namespace
}  // namespace mcp::engine
