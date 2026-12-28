// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/library/Catalogue.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

#include "agentic/Embedded.h"
#include "agentic/engine/ModelInfo.h"
#include "agentic/library/Download.h"
#include "agentic/protocol/Registry.h"
#include "agentic/tools/CoreTools.h"

namespace mcp::library {

namespace {

std::string lower(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return text;
}

// Whether a path stays below its folder and is not hidden.
bool isSafe(const std::string& path) {
  std::stringstream parts(path);
  std::string part;
  if (path.empty() || path.back() == '/') return false;
  while (std::getline(parts, part, '/')) {
    if (part.empty() || part.front() == '.') return false;
  }
  return std::none_of(path.begin(), path.end(),
                      [](unsigned char c) { return c < ' ' || c == 127 || c == '\\' || c == ':'; });
}

}  // namespace

std::uint64_t CatalogueModel::size() const {
  std::uint64_t total = 0;
  for (const auto& file : files) total += file.size;
  return total;
}

std::vector<std::string> CatalogueModel::mainFiles() const {
  std::vector<std::string> list;
  for (const auto& file : files) {
    if (file.path.find('/') == std::string::npos && file.path.ends_with(".xml")) {
      list.push_back(file.path);
    }
  }
  return list;
}

json CatalogueModel::toJson() const {
  return json{{"name", name},
              {"title", title},
              {"category", category},
              {"dofs", dofs},
              {"license", license},
              {"files", files.size()},
              {"sizeMB", engine::number(static_cast<double>(size()) / 1e6)},
              {"models", mainFiles()}};
}

Catalogue Catalogue::parse(const std::string& text) {
  Catalogue catalogue;
  try {
    const json j = json::parse(text);
    catalogue.source = j.at("source").get<std::string>();
    catalogue.commit = j.at("commit").get<std::string>();
    catalogue.url = j.at("url").get<std::string>();
    for (const auto& item : j.at("models")) {
      CatalogueModel model;
      model.name = item.at("name").get<std::string>();
      model.title = item.at("title").get<std::string>();
      model.category = item.at("category").get<std::string>();
      model.dofs = item.at("dofs").get<std::string>();
      model.license = item.at("license").get<std::string>();
      if (!isSafe(model.name) || model.name.find('/') != std::string::npos) {
        throw ToolError("The catalogue has the unsafe name '" + model.name + "'");
      }
      for (const auto& file : item.at("files")) {
        model.files.push_back({file.at(0).get<std::string>(), file.at(1).get<std::uint64_t>(),
                               file.at(2).get<std::string>()});
        if (!isSafe(model.files.back().path)) {
          throw ToolError("The catalogue has the unsafe path '" + model.files.back().path + "'");
        }
      }
      catalogue.models.push_back(std::move(model));
    }
  } catch (const json::exception& error) {
    throw ToolError(std::string("Not a catalogue: ") + error.what());
  }
  return catalogue;
}

const Catalogue& Catalogue::instance() {
  static const Catalogue catalogue = [] {
    const char* path = testHooksEnabled() ? std::getenv("AGENTIC_TEST_CATALOGUE") : nullptr;
    if (!path) return parse(std::string(embedded::menagerie()));
    testing::allowLocalHttp(true);
    std::ifstream file(path, std::ios::binary);
    return parse({std::istreambuf_iterator<char>(file), {}});
  }();
  return catalogue;
}

const CatalogueModel& Catalogue::find(const std::string& name) const {
  for (const auto& model : models) {
    if (model.name == name) return model;
  }
  std::string similar;
  for (const auto* model : search(name)) {
    similar += (similar.empty() ? "; similar: " : ", ") + model->name;
  }
  throw ToolError("There is no '" + name + "' in the catalogue" + similar +
                  ". library_catalog lists all");
}

std::vector<const CatalogueModel*> Catalogue::search(const std::string& query) const {
  std::vector<const CatalogueModel*> found;
  for (const auto& model : models) {
    const std::string text =
        lower(model.name + " " + model.title + " " + model.category + " " + model.license);
    std::stringstream words(lower(query));
    std::string word;
    bool all = true;
    while (words >> word) all = all && text.find(word) != std::string::npos;
    if (all) found.push_back(&model);
  }
  return found;
}

}  // namespace mcp::library
