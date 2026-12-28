// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/DocsTools.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <string>
#include <vector>

#include "agentic/docs/Manual.h"
#include "agentic/testing/ToolFixture.h"

namespace mcp {
namespace {

using docs::Manual;
using ::testing::HasSubstr;

class DocsToolsTest : public testing::ToolFixture {
 protected:
  static std::string readAll(const std::string& path) {
    std::ifstream file(path);
    return {std::istreambuf_iterator<char>(file), {}};
  }

  // The complete models among a guide's examples.
  static std::vector<std::string> examples(const std::string& text) {
    std::vector<std::string> found;
    for (size_t at = 0; (at = text.find("```xml\n", at)) != std::string::npos;) {
      const size_t start = at + 7, end = text.find("```", start);
      found.push_back(text.substr(start, end - start));
      at = end + 3;
    }
    return found;
  }
};

TEST_F(DocsToolsTest, QuestionsFindTheRightPage) {
  const struct {
    const char* question;
    std::set<std::string> pages;
  } kQuestions[] = {
      {"how do I start building a robot", {"guide/first-robot"}},
      {"how strong does my motor have to be", {"guide/choosing-motors"}},
      {"simulation unstable explodes", {"guide/fixing-instability", "Divergence"}},
      {"import STL from FreeCAD in millimetres", {"guide/cad-parts"}},
      {"balance a two-wheeled robot", {"guide/balancing"}},
      {"joint limits range", {"body-joint", "coLimit"}},
      {"what friction coefficients does a contact have",
       {"coContact", "body-geom", "contact-pair"}},
      {"object slips out of gripper", {"CSlippage", "guide/fixing-instability"}},
      {"solref solimp meaning", {"CSolver", "soParameters"}},
      {"which integrator should I choose", {"geIntegration", "option"}},
      {"default classes", {"CDefault", "default"}},
      {"closed loop four-bar linkage constraint", {"equality-connect", "coEquality", "equality"}},
      {"position servo kp damping ratio", {"actuator-position"}},
      {"attach another model to my robot", {"body-attach", "asset-model"}},
      {"convex hull mesh collision", {"coDistance", "asset-mesh", "Collision", "coPairwise"}},
      {"tendon wrapping around a cylinder",
       {"CWrap", "tendon-spatial", "spatial-geom", "CCapstan"}},
      {"measure contact force with a sensor", {"sensor-touch", "sensor-contact", "sensor-force"}},
      {"units of measurement", {"Units"}},
      {"repeat bodies in a pattern", {"replicate"}},
      {"exclude collisions between two bodies", {"contact-exclude", "coSelection"}},
  };
  static_assert(std::size(kQuestions) == 20);
  for (const auto& [question, pages] : kQuestions) {
    for (const auto& page : pages) EXPECT_NO_THROW(Manual::instance().page(page)) << page;
    const json results = call("docs_search", {{"query", question}, {"limit", 3}})["results"];
    bool found = false;
    std::string got;
    for (const auto& result : results) {
      const std::string page = result["page"].get<std::string>();
      found = found || pages.count(page);
      got += " " + page;
      EXPECT_FALSE(result["excerpt"].get<std::string>().empty()) << page;
    }
    EXPECT_TRUE(found) << question << ":" << got;
  }
  EXPECT_TRUE(call("docs_search", {{"query", "zzzqqq"}})["results"].empty());
  const json guides = call("docs_search", {{"query", "motor"}, {"scope", "guide"}});
  for (const auto& hit : guides["results"]) {
    EXPECT_EQ(hit["scope"], "guide");
  }
}

TEST_F(DocsToolsTest, EveryElementOfTheSchemaIsDescribed) {
  const std::string text = readAll(AGENTIC_SOURCE_ROOT "/src/xml/mjcf.schema");
  const std::regex declaration("(?:^|\n)element (\\w+)[^\\n{]*");
  int count = 0;
  for (std::sregex_iterator it(text.begin(), text.end(), declaration), end; it != end; ++it) {
    std::smatch renamed;
    const std::string line = it->str();
    const std::string tag = std::regex_search(line, renamed, std::regex("xml=(\\w+)"))
                                ? renamed[1].str()
                                : (*it)[1].str();
    const json element = call("docs_element", {{"element", tag}});
    EXPECT_EQ(element["tag"], tag);
    EXPECT_NO_THROW(Manual::instance().page(element["page"].get<std::string>())) << tag;
    ++count;
  }
  EXPECT_EQ(static_cast<size_t>(count), Manual::instance().elements().size());
  EXPECT_GT(count, 130);
}

TEST_F(DocsToolsTest, ElementsHaveTypesDefaultsAndUnits) {
  const auto attribute = [&](const char* element, const char* name) {
    return call("docs_element", {{"element", element}, {"attribute", name}})["attributes"][0];
  };
  const json type = attribute("joint", "type");
  EXPECT_EQ(type["default"], "hinge");
  EXPECT_EQ(type["values"], json({"free", "ball", "slide", "hinge"}));
  // the mistake that is made most often
  EXPECT_THAT(attribute("joint", "range")["unit"].get<std::string>(), HasSubstr("degrees"));
  EXPECT_EQ(attribute("geom", "mass")["unit"], "kg");
  EXPECT_THAT(attribute("actuator/position", "kp")["unit"].get<std::string>(),
              HasSubstr("N m rad^-1 (turning) or N m^-1 (sliding)"));
  EXPECT_THAT(attribute("motor", "forcerange")["text"].get<std::string>(), HasSubstr("force"));
  const json joint = call("docs_element", {{"element", "joint"}});
  EXPECT_EQ(joint["path"], "body/joint");
  EXPECT_THAT(joint["alsoNamed"].dump(), HasSubstr("equality/joint"));
  EXPECT_THAT(failure("docs_element", {{"element", "jointt"}}), HasSubstr("body/joint"));
  EXPECT_THAT(failure("docs_element", {{"element", "joint"}, {"attribute", "rnge"}}),
              HasSubstr("range"));
}

TEST_F(DocsToolsTest, PagesComeInPartsAndFollowLinks) {
  const json first = call("docs_page", {{"page", "body-geom-friction"}});  // a place in a page
  EXPECT_EQ(first["page"], "body-geom");
  std::string whole = first["text"];
  for (int part = 2; part <= first["parts"].get<int>(); ++part) {
    whole += call("docs_page", {{"page", "body-geom"}, {"part", part}})["text"];
  }
  EXPECT_EQ(whole, Manual::instance().page("body-geom").text);
  EXPECT_THAT(failure("docs_page", {{"page", "body-geom"}, {"part", 99}}), HasSubstr("parts"));
  EXPECT_THAT(failure("docs_page", {{"page", "friction"}}), HasSubstr("perhaps"));
  EXPECT_EQ(call("docs_status")["guides"].size(), 5u);
}

TEST_F(DocsToolsTest, EveryExampleInTheGuidesWorks) {
  std::filesystem::copy(AGENTIC_SOURCE_ROOT "/test/agentic/data/freecad_bracket.stl",
                        folder.path / "bracket.stl");
  int count = 0;
  for (const auto& page : Manual::instance().pages()) {
    if (page.scope != "guide") continue;
    const auto models = examples(page.text);
    EXPECT_FALSE(models.empty()) << page.id;
    for (const auto& model : models) {
      write("main.xml", model);
      const json check = call("model_check");
      EXPECT_TRUE(check["ok"]) << page.id << check.dump(1);
      EXPECT_TRUE(check["warnings"].empty()) << page.id << check.dump(1);
      EXPECT_TRUE(call("sim_run", {{"durationS", 1}})["stable"]) << page.id;
      ++count;
    }
  }
  EXPECT_GE(count, 6);
}

TEST_F(DocsToolsTest, TheBalancingGuideBalances) {
  write("main.xml", examples(Manual::instance().page("guide/balancing").text).at(0));
  call("controller_balance", {{"savePath", "balance.json"}});
  const json push{{"body", "chassis"}, {"forceN", {2, 0, 0}}, {"atS", 2}, {"durationS", 0.1}};
  const double half = 0.05;  // of the tilt, in radians
  call("sim_run",
       {{"durationS", 8},
        {"controllersFile", "balance.json"},
        {"start", {{"joints", {{"root", {0, 0, 0.05, std::cos(half), 0, std::sin(half), 0}}}}}},
        {"pushes", {push}}});
  const json tilt = call("sim_data", {{"signals", {"body:chassis.tilt"}}})["signals"][0];
  EXPECT_LT(tilt["max"], 0.5) << tilt.dump();
  EXPECT_LT(tilt["last"], 0.02) << tilt.dump();
}

TEST_F(DocsToolsTest, Prompts) {
  const json prompt = prompts.find("design-robot")->get({{"request", "a small crane"}});
  EXPECT_THAT(prompt["messages"][0]["content"]["text"].get<std::string>(),
              HasSubstr("a small crane"));
  EXPECT_NE(prompts.find("review-design"), nullptr);
}

}  // namespace
}  // namespace mcp
