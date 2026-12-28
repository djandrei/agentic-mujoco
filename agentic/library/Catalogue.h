// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace mcp::library {

using nlohmann::json;

struct CatalogueFile {
  std::string path;  // relative to the model's folder
  std::uint64_t size = 0;
  std::string sha256;
};

struct CatalogueModel {
  std::string name;  // also the folder in the source and in the project
  std::string title, category, dofs, license;
  std::vector<CatalogueFile> files;

  std::uint64_t size() const;
  // The model files at the top of its folder, which are meant to be opened.
  std::vector<std::string> mainFiles() const;
  json toJson() const;
};

// The robots that can be installed, with everything needed to check them.
// Made by scripts/agentic/make_catalogue.py.
struct Catalogue {
  std::string source, commit;
  std::string url;  // of the folder that holds the models' folders
  std::vector<CatalogueModel> models;

  // Throws ToolError for text that is not a catalogue or has unsafe paths.
  static Catalogue parse(const std::string& text);
  // The one in the program, or, in tests, the file AGENTIC_TEST_CATALOGUE.
  static const Catalogue& instance();

  // Throws ToolError that names similar ones.
  const CatalogueModel& find(const std::string& name) const;
  // Those in which every word of the query occurs; all for an empty one.
  std::vector<const CatalogueModel*> search(const std::string& query) const;
};

}  // namespace mcp::library
