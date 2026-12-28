// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <filesystem>
#include <string>

#include <nlohmann/json.hpp>

#include "agentic/library/Catalogue.h"
#include "agentic/session/Project.h"

namespace mcp::library {

// The robots installed in one project: a folder for each in libraries/, and a
// note of each in the project's configuration.
class Library {
 public:
  explicit Library(Project& project) : project_(project) {}

  // Downloads a model and checks every file against the catalogue. The folder
  // appears only when all are right; otherwise nothing is left behind. An
  // existing folder is an error unless `replace` is set, and then stays until
  // the new one is complete.
  json install(const Catalogue& catalogue, const std::string& name, bool replace);
  json installed() const;
  // Deletes the folder of an installed model, with changes made in it.
  void remove(const std::string& name);
  // The folder of an installed model, relative to the project.
  std::string folderOf(const std::string& name) const;

 private:
  std::filesystem::path root() const;  // libraries/, checked to be inside the project
  json& notes();
  Project& project_;
};

}  // namespace mcp::library
