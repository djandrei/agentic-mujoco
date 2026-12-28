// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/docs/Manual.h"

#include <algorithm>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "agentic/Embedded.h"
#include "agentic/protocol/Registry.h"

namespace mcp::docs {

namespace {

// A guide starts with its title: "# A first robot".
Page guide(const std::string& name, std::string_view text, const std::string& keywords) {
  const auto end = text.find('\n');
  return Page{"guide/" + name, std::string(text.substr(2, end - 2)), "Guides",
              "guide",         std::string(text.substr(end + 1)),    ""};
}

}  // namespace

const Manual& Manual::instance() {
  static const Manual manual;
  return manual;
}

Manual::Manual() {
  pages_ = {
      guide("first-robot", embedded::guideFirstRobot(), "start begin build tutorial example arm"),
      guide("choosing-motors", embedded::guideChoosingMotors(),
            "strong weak torque size power gearbox servo actuator"),
      guide("fixing-instability", embedded::guideFixingInstability(),
            "unstable explode shake jitter diverge nan slip"),
      guide("cad-parts", embedded::guideCadParts(),
            "stl obj import freecad openscad urdf mesh millimetres"),
      guide("balancing", embedded::guideBalancing(),
            "upright inverted pendulum wheeled segway fall")};
  const json manual = json::parse(embedded::manual());
  for (const auto& page : manual["pages"]) {
    pages_.push_back({page["id"].get<std::string>(), page["title"].get<std::string>(),
                      page["path"].get<std::string>(), page["scope"].get<std::string>(),
                      page["text"].get<std::string>(), page.value("keywords", "")});
  }
  anchors_ = manual["anchors"];
  elements_ = manual["elements"];
  index_ = std::make_unique<SearchIndex>(pages_);
}

const Page& Manual::page(const std::string& name) const {
  const std::string id = anchors_.value(name, name);
  for (const Page& page : pages_) {
    if (page.id == id) return page;
  }
  std::string similar;
  for (const Hit& hit : index_->search(name, "", 3)) similar += " " + hit.page->id;
  throw ToolError("There is no page '" + name + "'" +
                  (similar.empty() ? "" : "; perhaps one of:" + similar));
}

std::vector<const json*> Manual::elementsNamed(const std::string& name) const {
  std::vector<const json*> found;
  for (const json& element : elements_) {
    if (element["path"] == name) return {&element};
    if (element["tag"] == name) found.push_back(&element);
  }
  // what is in a body before what only refers to it, as in equality/joint
  std::stable_partition(found.begin(), found.end(),
                        [](const json* element) { return (*element)["in"] == "body"; });
  if (!found.empty()) return found;
  std::string similar;
  for (const json& element : elements_) {
    const std::string path = element["path"].get<std::string>();
    if (path.find(name.substr(0, 4)) != std::string::npos) similar += " " + path;
  }
  throw ToolError("MJCF has no element '" + name + "'" +
                  (similar.empty() ? "" : "; similar:" + similar));
}

}  // namespace mcp::docs
