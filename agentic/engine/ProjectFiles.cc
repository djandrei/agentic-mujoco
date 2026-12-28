// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/ProjectFiles.h"

#include <sys/stat.h>

#include <algorithm>
#include <cctype>
#include <climits>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace mcp::engine {

struct ProjectFiles::Open {
  ProjectFiles* owner;
  std::string content;
};

namespace {

// Thrown when the problem is already in the list.
struct Reported {};

std::string lower(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return text;
}

// Files that MuJoCo never parses as XML, whatever they contain.
bool isAsset(const std::string& path) {
  static const std::vector<std::string> kExtensions{".obj", ".stl", ".msh", ".png", ".ktx",
                                                    ".hf",  ".skn", ".bin", ".mtl"};
  const std::string extension = lower(fs::path(path).extension().string());
  return std::find(kExtensions.begin(), kExtensions.end(), extension) != kExtensions.end();
}

}  // namespace

bool isFileAttribute(const std::string& name) {
  return name.starts_with("file") || name.ends_with("dir") || name == "content_type";
}

std::string ProjectFiles::stampOf(const fs::path& file) {
  struct stat info;
  if (::stat(file.c_str(), &info) != 0 || !S_ISREG(info.st_mode)) return "";
  char text[128];
  std::snprintf(text, sizeof(text), "%lld.%09ld:%lld:%llu",
                static_cast<long long>(info.st_mtim.tv_sec), info.st_mtim.tv_nsec,
                static_cast<long long>(info.st_size), static_cast<unsigned long long>(info.st_ino));
  return text;
}

ProjectFiles::ProjectFiles(const Project& project, Overlay overlay)
    : project_(project), overlay_(std::move(overlay)) {
  mj_defaultVFS(&vfs_);
  mjp_defaultProvider(&provider_);
  provider_.data = this;
  provider_.open = &ProjectFiles::open;
  provider_.read = &ProjectFiles::read;
  provider_.close = &ProjectFiles::close;
  // MuJoCo hands the data of the mount to every file opened under it
  provider_.mount = [](mjResource* resource) {
    resource->data = resource->provider->data;
    return 1;
  };
  provider_.unmount = [](mjResource* resource) {
    resource->data = nullptr;
    return 1;
  };
  // lets MuJoCo keep processed meshes between compiles
  provider_.modified = [](const mjResource* resource, const char* stamp) {
    return std::string(resource->timestamp) == stamp ? 0 : 1;
  };
  for (const auto& entry : fs::directory_iterator("/")) {
    mj_mountVFS(&vfs_, entry.path().c_str(), &provider_);
  }
  mj_mountVFS(&vfs_, "mjdb", &provider_);  // MuJoCo's own scheme for a model database
}

ProjectFiles::~ProjectFiles() { mj_deleteVFS(&vfs_); }

std::vector<UsedFile> ProjectFiles::used() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return used_;
}

int ProjectFiles::open(mjResource* resource) {
  auto* self = static_cast<ProjectFiles*>(resource->data);
  try {
    return self->openFile(resource);
  } catch (const Reported&) {
    return 0;
  } catch (const std::exception& e) {
    const std::lock_guard<std::mutex> lock(self->mutex_);
    self->problems_.push_back({e.what(), "", 0});
    return 0;
  }
}

int ProjectFiles::openFile(mjResource* resource) {
  const std::string name = resource->name;
  if (!name.starts_with("/")) {
    throw std::invalid_argument("'" + name + "' is not a file of the project");
  }
  const fs::path path = project_.resolve(name);  // throws when outside
  const std::string relative = project_.relative(path);

  auto opened = std::make_unique<Open>();
  opened->owner = this;
  std::string stamp;
  if (const auto edited = overlay_.find(relative); edited != overlay_.end()) {
    opened->content = edited->second;
    stamp = "edited:" + std::to_string(std::hash<std::string>{}(edited->second)) + ":" +
            std::to_string(edited->second.size());
  } else {
    stamp = stampOf(path);
    if (stamp.empty()) {
      // not always an error: MuJoCo tries two folders for an include
      return 0;
    }
    std::ifstream in(path, std::ios::binary);
    opened->content.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    if (in.bad() || !in.is_open()) throw std::runtime_error("Cannot read '" + relative + "'");
  }
  if (opened->content.size() > INT_MAX) {
    throw std::runtime_error("'" + relative + "' is larger than 2 GB");
  }
  if (!isAsset(relative)) checkXml(relative, opened->content);

  std::snprintf(resource->timestamp, sizeof(resource->timestamp), "%s", stamp.c_str());
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    const bool known = std::any_of(used_.begin(), used_.end(),
                                   [&](const UsedFile& file) { return file.path == relative; });
    if (!known) used_.push_back({relative, stamp});
  }
  resource->data = opened.release();
  return 1;
}

int ProjectFiles::read(mjResource* resource, const void** buffer) {
  const auto* opened = static_cast<const Open*>(resource->data);
  *buffer = opened->content.data();
  return static_cast<int>(opened->content.size());
}

void ProjectFiles::close(mjResource* resource) {
  delete static_cast<Open*>(resource->data);
  resource->data = nullptr;
}

void ProjectFiles::checkXml(const std::string& path, const std::string& content) {
  if (content.empty()) return;  // MuJoCo reports it
  std::unique_ptr<XmlSource> source;
  try {
    source = std::make_unique<XmlSource>(content);
  } catch (const XmlError& e) {
    const std::lock_guard<std::mutex> lock(mutex_);
    problems_.push_back({e.what(), path, e.line()});
    // MuJoCo's parser is more lenient; do not let it read what was not checked
    throw Reported();
  }
  for (const auto& element : source->elements()) {
    for (const auto& attribute : element.attributes) {
      if (!isFileAttribute(attribute.name)) continue;
      const std::string value = lower(attribute.value);
      std::string reason;
      if (value.find(".zip") != std::string::npos || value.find("mjz") != std::string::npos) {
        reason = "archives are not supported; unpack it into the project";
      } else if ((value.find(":/") != std::string::npos ||
                  value.find(":\\") != std::string::npos) &&
                 !(value.starts_with("package://") && value.find("..") == std::string::npos)) {
        reason = "only paths inside the project are allowed";
      } else if ((element.tag == "include" || element.tag == "model") && isAsset(attribute.value)) {
        reason = "this is not a model file";
      }
      if (reason.empty()) continue;
      const std::lock_guard<std::mutex> lock(mutex_);
      problems_.push_back({attribute.name + "=\"" + attribute.value + "\": " + reason, path,
                           source->lineOf(attribute.begin)});
      throw Reported();
    }
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  sources_[path] = std::move(source);
}

}  // namespace mcp::engine
