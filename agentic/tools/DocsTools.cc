// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/DocsTools.h"

#include <algorithm>
#include <map>
#include <string>

#include "agentic/BuildInfo.h"
#include "agentic/docs/Manual.h"
#include "agentic/tools/ToolArgs.h"

namespace mcp {

using docs::Manual;
using docs::Page;

namespace {

constexpr size_t kPartLength = 12000;

ToolResult docsPage(const json& a) {
  const Page& page = Manual::instance().page(a["page"].get<std::string>());
  // parts end at the end of a line
  size_t start = 0, end = 0;
  int parts = 0;
  const int wanted = a.value("part", 1);
  std::string text;
  while (end < page.text.size()) {
    start = end;
    end = std::min(page.text.size(), start + kPartLength);
    if (end < page.text.size()) end = page.text.rfind('\n', end) + 1;
    if (end <= start) end = std::min(page.text.size(), start + kPartLength);
    if (++parts == wanted) text = page.text.substr(start, end - start);
  }
  if (wanted > std::max(parts, 1)) {
    throw ToolError("The page has " + std::to_string(parts) + " parts");
  }
  json reply{{"page", page.id}, {"title", page.title}, {"path", page.path}, {"text", text}};
  if (parts > 1) {
    reply["part"] = wanted;
    reply["parts"] = parts;
  }
  return ToolResult::data(reply);
}

ToolResult docsElement(const json& a) {
  const auto found = Manual::instance().elementsNamed(a["element"].get<std::string>());
  json reply = *found.front();
  if (a.contains("attribute")) {
    const std::string name = a["attribute"].get<std::string>();
    json chosen = json::array();
    std::string names;
    for (const json& attribute : reply["attributes"]) {
      if (attribute["name"] == name) chosen.push_back(attribute);
      names += " " + attribute["name"].get<std::string>();
    }
    if (chosen.empty()) {
      throw ToolError(reply["path"].get<std::string>() + " has no attribute '" + name +
                      "'; it has:" + names);
    }
    reply["attributes"] = chosen;
    reply.erase("children");
  } else {
    // an overview: the first sentence of each explanation
    for (json& attribute : reply["attributes"]) {
      if (!attribute.contains("text")) continue;
      std::string text = attribute["text"].get<std::string>();
      std::replace(text.begin(), text.end(), '\n', ' ');
      const auto stop = text.find(". ");
      if (stop != std::string::npos) text.erase(stop + 1);
      attribute["text"] = text;
    }
    reply["note"] = "Give `attribute` for its full explanation, or read the page.";
  }
  if (found.size() > 1) {
    json others = json::array();
    for (size_t i = 1; i < found.size(); ++i) others.push_back((*found[i])["path"]);
    reply["alsoNamed"] = others;
  }
  return ToolResult::data(reply);
}

json message(const std::string& description, const std::string& text) {
  return json{{"description", description},
              {"messages", {{{"role", "user"}, {"content", {{"type", "text"}, {"text", text}}}}}}};
}

}  // namespace

void registerDocsTools(ToolRegistry& tools, PromptRegistry& prompts) {
  const json scope = args::choice({"guide", "manual", "reference"},
                                  "guide: short instructions for these tools. manual: how MuJoCo "
                                  "works. reference: MJCF elements. Default: all.");
  tools.add(ToolDef{
      "docs_search",
      "Search the guides and MuJoCo's documentation for this version. Returns page names for "
      "docs_page.",
      args::object({{"query", args::text("Words or a question.")},
                    {"scope", scope},
                    {"limit", args::integer("Most results. Default 6.", 1, 30)}},
                   {"query"}),
      [](const json& a) {
        json list = json::array();
        for (const auto& hit : Manual::instance().index().search(
                 a["query"].get<std::string>(), a.value("scope", ""), a.value("limit", 6))) {
          list.push_back(json{{"page", hit.page->id},
                              {"title", hit.page->title},
                              {"path", hit.page->path},
                              {"scope", hit.page->scope},
                              {"excerpt", hit.excerpt}});
        }
        return ToolResult::data(json{{"results", list}});
      },
      hints::kReads});

  tools.add(ToolDef{
      "docs_page",
      "Read a page of the documentation. Names in [square brackets] in its text are pages too. "
      "Start with guide/first-robot, guide/choosing-motors, guide/fixing-instability, "
      "guide/cad-parts or guide/balancing.",
      args::object({{"page", args::text("Name from docs_search or from a link.")},
                    {"part", args::integer("Long pages come in parts. Default 1.", 1)}},
                   {"page"}),
      docsPage, hints::kReads});

  tools.add(ToolDef{
      "docs_element",
      "Describe an MJCF element: where it goes, what it may contain, and every attribute with its "
      "type, default, unit and allowed keywords.",
      args::object({{"element", args::text("Its tag, such as geom, or with the one around it, such "
                                           "as actuator/position or equality/joint.")},
                    {"attribute", args::text("Explain only this attribute, in full.")}},
                   {"element"}),
      docsElement, hints::kReads});

  tools.add(ToolDef{"docs_status", "Report which documentation is built in, and list the guides.",
                    args::object({}),
                    [](const json&) {
                      const Manual& manual = Manual::instance();
                      std::map<std::string, int> counts;
                      json guides = json::array();
                      for (const Page& page : manual.pages()) {
                        ++counts[page.scope];
                        if (page.scope == "guide") {
                          guides.push_back(json{{"page", page.id}, {"title", page.title}});
                        }
                      }
                      return ToolResult::data(json{{"mujoco", mujocoVersion()},
                                                   {"pages", counts},
                                                   {"elements", manual.elements().size()},
                                                   {"guides", guides}});
                    },
                    hints::kReads});

  prompts.add(PromptDef{
      "design-robot", "Design a robot or mechanism from a description, and prove that it works",
      json::array({{{"name", "request"},
                    {"description", "What to design and what it must be able to do"},
                    {"required", true}}}),
      [](const json& a) {
        return message(
            "Design with Agentic-MuJoCo",
            "Design this with the agentic-mujoco tools:\n\n" + a["request"].get<std::string>() +
                "\n\nRead docs_page guide/first-robot first. State what you assume where the "
                "request leaves something open. Turn every requirement into a measurement, and "
                "show the measured results at the end, with the margin of each. Look at pictures "
                "of the design and of its movement. Do not call it done while a requirement is "
                "not met or not measured.");
      }});
  prompts.add(PromptDef{
      "review-design", "Check an existing model and report what is weak or unrealistic",
      json::array(), [](const json&) {
        return message("Review a design",
                       "Review the current project's model with the agentic-mujoco tools. Check it "
                       "with model_check, look at it, and simulate it. Look for wrong masses and "
                       "units, missing limits, overlaps, motors that are too weak or have no "
                       "limits, collisions in the working range, and poor stability. Report what "
                       "you measured, the most serious first. Change nothing.");
      }});
}

}  // namespace mcp
