// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/library/Library.h"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <system_error>

#include "agentic/library/Download.h"
#include "agentic/protocol/CallContext.h"
#include "agentic/protocol/Registry.h"
#include "agentic/transport/HttpTransport.h"

namespace mcp::library {

namespace {

namespace fs = std::filesystem;

std::string today() {
  const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm parts{};
  gmtime_r(&now, &parts);
  char text[16];
  std::strftime(text, sizeof(text), "%Y-%m-%d", &parts);
  return text;
}

// A path as part of a URL.
std::string escaped(const std::string& path) {
  constexpr char kHex[] = "0123456789ABCDEF";
  std::string result;
  for (unsigned char c : path) {
    if (std::isalnum(c) || c == '/' || c == '-' || c == '_' || c == '.' || c == '~') {
      result += static_cast<char>(c);
    } else {
      result += {'%', kHex[c >> 4], kHex[c & 15]};
    }
  }
  return result;
}

void writeFile(const fs::path& path, const std::string& data) {
  std::error_code error;
  fs::create_directories(path.parent_path(), error);
  std::ofstream file(path, std::ios::binary);
  file.write(data.data(), static_cast<std::streamsize>(data.size()));
  file.close();
  if (error || !file) {
    throw ToolError("Cannot write " + path.filename().string() + ": is the disk full?");
  }
}

// Runs a function when the scope ends.
struct AtEnd {
  std::function<void()> run;
  ~AtEnd() { run(); }
};

}  // namespace

fs::path Library::root() const {
  const std::string dir =
      project_.config().value("libraries", json::object()).value("dir", "libraries");
  try {
    return project_.resolve(dir);
  } catch (const std::invalid_argument& error) {
    throw ToolError(error.what());
  }
}

json& Library::notes() {
  json& libraries = project_.config()["libraries"];
  if (!libraries.is_object()) libraries = json::object();
  json& installed = libraries["installed"];
  if (!installed.is_object()) installed = json::object();
  return installed;
}

json Library::install(const Catalogue& catalogue, const std::string& name, bool replace) {
  const CatalogueModel& model = catalogue.find(name);
  const fs::path folder = root(), target = folder / model.name;
  const std::uint64_t total = model.size(), limit = maxDownloadBytes();
  if (total > limit) {
    throw ToolError(name + " has " + std::to_string(total >> 20) + " MB; the limit is " +
                    std::to_string(limit >> 20) + " MB (AGENTIC_MUJOCO_MAX_DOWNLOAD_MB)");
  }
  std::error_code error;
  const bool exists = fs::exists(fs::symlink_status(target, error));
  if (exists && !replace) {
    throw ToolError(project_.relative(target) +
                    " exists already; set replace to install it again and lose changes made in it");
  }

  const bool hadFolder = fs::exists(folder, error);
  fs::create_directories(folder, error);
  if (error) throw ToolError("Cannot create " + folder.string() + ": " + error.message());
  const std::string mark = "." + model.name + ".agentic-";
  // left behind when an earlier install was killed
  for (const auto& entry : fs::directory_iterator(folder, error)) {
    if (entry.path().filename().string().starts_with(mark + "tmp-")) {
      std::error_code ignored;
      fs::remove_all(entry.path(), ignored);
    }
  }
  const std::string token = generateToken(4);
  const fs::path temporary = folder / (mark + "tmp-" + token),
                 old = folder / (mark + "old-" + token);
  const AtEnd clean{[&] {
    std::error_code ignored;
    fs::remove_all(temporary, ignored);
    if (!hadFolder) fs::remove(folder, ignored);  // only if it is empty
  }};
  const auto space = fs::space(folder, error);
  if (!error && space.available < total) {
    throw ToolError("Not enough space on the disk: " + name + " needs " +
                    std::to_string(total >> 20) + " MB");
  }

  Downloader downloader;
  std::uint64_t done = 0;
  for (const CatalogueFile& file : model.files) {
    if (CallContext::isCancelled()) throw ToolError("Cancelled");
    const std::string data =
        downloader.get(catalogue.url + escaped(model.name + "/" + file.path), file.size);
    if (data.size() != file.size || sha256Hex(data) != file.sha256) {
      throw ToolError("Nothing was installed: " + file.path +
                      " is not the file that the catalogue "
                      "describes (size or SHA-256 differ)");
    }
    writeFile(temporary / file.path, data);
    done += file.size;
    CallContext::reportProgress(static_cast<double>(done), static_cast<double>(total));
  }

  if (exists) fs::rename(target, old, error);
  if (!error) {
    fs::rename(temporary, target, error);
    std::error_code ignored;
    if (error && exists) fs::rename(old, target, ignored);
  }
  if (error) throw ToolError("Cannot put " + name + " in place: " + error.message());
  if (exists) fs::remove_all(old, error);

  notes()[model.name] = {{"source", catalogue.source},
                         {"commit", catalogue.commit},
                         {"title", model.title},
                         {"license", model.license},
                         {"installedOn", today()}};
  project_.save();

  const std::string relative = project_.relative(target);
  json models = json::array();
  for (const auto& file : model.mainFiles()) models.push_back(relative + "/" + file);
  return json{{"name", model.name},          {"folder", relative},
              {"files", model.files.size()}, {"models", models},
              {"license", model.license},    {"licenseFile", relative + "/LICENSE"},
              {"commit", catalogue.commit}};
}

json Library::installed() const {
  const json installed =
      project_.config().value("libraries", json::object()).value("installed", json::object());
  json list = json::array();
  for (const auto& [name, note] : installed.items()) {
    json entry = note;
    entry["name"] = name;
    entry["folder"] = project_.relative(root() / name);
    std::error_code error;
    entry["present"] = fs::is_directory(root() / name, error);
    list.push_back(entry);
  }
  return list;
}

std::string Library::folderOf(const std::string& name) const {
  const json installed =
      project_.config().value("libraries", json::object()).value("installed", json::object());
  // names come from the catalogue, so a known one is a plain folder name
  // unless somebody edited the configuration
  if (!installed.contains(name) || name.empty() || name.front() == '.' ||
      name.find('/') != std::string::npos) {
    throw ToolError("'" + name + "' is not installed; library_installed lists what is");
  }
  return project_.relative(root() / name);
}

void Library::remove(const std::string& name) {
  const fs::path target = project_.root() / folderOf(name);
  std::error_code error;
  fs::remove_all(target, error);  // of a symbolic link only the link
  if (error) throw ToolError("Cannot delete " + target.string() + ": " + error.message());
  notes().erase(name);
  project_.save();
}

}  // namespace mcp::library
