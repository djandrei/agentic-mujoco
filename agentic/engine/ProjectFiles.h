// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/XmlSource.h"
#include "agentic/session/Project.h"

namespace mcp::engine {

// Texts that replace files of the project while a model is compiled, by path
// relative to the project. Used to try an edit before saving it.
using Overlay = std::map<std::string, std::string>;

// A file that was read for a model, and how to notice that it changed.
struct UsedFile {
  std::string path;  // relative to the project
  std::string stamp;
};

// The only way MuJoCo reads files here. A model file can name any other file
// (includes, meshes, textures, ...), so every file MuJoCo opens goes through
// this object, which refuses those outside the project after following symbolic
// links. It does so by mounting itself, in a mjVFS, over every folder of the
// file system. MuJoCo looks paths up in the mjVFS after resolving them, so there
// is no need to predict how it combines them.
//
// Two kinds of path do not reach a mounted folder: archives, which MuJoCo opens
// by itself, and paths such as "C:/x" or "scheme:/x", which it takes as
// absolute. Both are refused by looking at each XML file before MuJoCo gets it.
class ProjectFiles {
 public:
  explicit ProjectFiles(const Project& project, Overlay overlay = {});
  ~ProjectFiles();
  ProjectFiles(const ProjectFiles&) = delete;
  ProjectFiles& operator=(const ProjectFiles&) = delete;

  const mjVFS* vfs() const { return &vfs_; }

  // What was read, in the order of the first read.
  std::vector<UsedFile> used() const;
  // The XML files among them, by path; the model itself is `used().front()`.
  const std::map<std::string, std::unique_ptr<XmlSource>>& sources() const { return sources_; }
  std::map<std::string, std::unique_ptr<XmlSource>> takeSources() { return std::move(sources_); }
  // Why reading failed: refused, missing or malformed files.
  struct Problem {
    std::string text;
    std::string file;
    int line = 0;
  };
  const std::vector<Problem>& problems() const { return problems_; }

  // The current stamp of a file, "" when it is missing.
  static std::string stampOf(const std::filesystem::path& file);

 private:
  struct Open;
  static int open(mjResource* resource);
  static int read(mjResource* resource, const void** buffer);
  static void close(mjResource* resource);

  int openFile(mjResource* resource);
  void checkXml(const std::string& path, const std::string& content);

  const Project& project_;
  Overlay overlay_;
  mjVFS vfs_;
  mjpResourceProvider provider_;
  mutable std::mutex mutex_;  // MuJoCo loads assets on several threads
  std::vector<UsedFile> used_;
  std::map<std::string, std::unique_ptr<XmlSource>> sources_;
  std::vector<Problem> problems_;
};

// Whether the attribute of a model file names a file or a folder.
bool isFileAttribute(const std::string& name);

}  // namespace mcp::engine
