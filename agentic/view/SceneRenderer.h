// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <string>
#include <vector>

#include "agentic/engine/CompileEngine.h"
#include "agentic/view/View.h"

namespace mcp {

struct Image {
  int width = 0;
  int height = 0;
  std::vector<unsigned char> rgb;  // rows from the top

  std::string png() const;
};

// MuJoCo's renderer for one OpenGL context and one model at a time. The context
// must be current in every call, unload() and the destructor included. Used for
// pictures and by the viewer's window, each with its own context.
class SceneRenderer {
 public:
  enum class Target { kWindow, kOffscreen };

  explicit SceneRenderer(Target target) : target_(target) {}
  ~SceneRenderer() { unload(); }
  SceneRenderer(const SceneRenderer&) = delete;
  SceneRenderer& operator=(const SceneRenderer&) = delete;

  // Does nothing when this model is loaded already.
  void load(const std::shared_ptr<const engine::Compiled>& compiled);
  void unload();

  // `data` belongs to the loaded model, or to a copy of it. `caption` is written
  // in the top left corner.
  void render(mjData* data, const View& view, Placement placement, const mjrRect& area,
              const std::string& caption = "");

  // Makes the offscreen buffer at least this large.
  void reserve(int width, int height);
  Image read(const mjrRect& area);

  const mjrContext& context() const { return context_; }

 private:
  Target target_;
  std::shared_ptr<const engine::Compiled> loaded_;
  mjvScene scene_;
  mjrContext context_;
};

}  // namespace mcp
