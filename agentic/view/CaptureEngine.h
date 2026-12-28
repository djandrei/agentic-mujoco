// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "agentic/engine/CompileEngine.h"
#include "agentic/view/GlContext.h"
#include "agentic/view/View.h"

namespace mcp {

struct Image {
  int width = 0;
  int height = 0;
  std::vector<unsigned char> rgb;  // rows from the top

  std::string png() const;
};

// Draws models off screen. There is one, made when the first picture is needed,
// for the thread that runs the tools.
class CaptureEngine {
 public:
  static constexpr int kMinSize = 64;
  static constexpr int kMaxSize = 2048;

  // Throws ToolError when this computer cannot draw.
  static CaptureEngine& instance();
  // Why it cannot draw, or "".
  static std::string problem();

  const GlContext& context() const { return gl_; }

  // `compiled` must stay the owner of the model that `data` belongs to.
  // `within` is the space to fit; by default, what is shown now. `caption` is
  // written in the top left corner.
  Image draw(const std::shared_ptr<const engine::Compiled>& compiled, mjData* data,
             const View& view, int width, int height,
             const std::optional<engine::Bounds>& within = std::nullopt,
             const std::string& caption = "");
  // Draws figures below each other.
  Image drawFigures(const std::shared_ptr<const engine::Compiled>& compiled,
                    const std::vector<std::unique_ptr<mjvFigure>>& figures, int width, int height);

 private:
  CaptureEngine() = default;
  void load(const std::shared_ptr<const engine::Compiled>& compiled);
  void resize(int width, int height);
  Image readImage(int width, int height);
  void unload();

  GlContext gl_;
  std::shared_ptr<const engine::Compiled> loaded_;
  mjvScene scene_;
  mjrContext context_;
};

// Leaves out the shapes of bodies that are not shown. Also used by the viewer.
void hideBodies(const mjModel* m, const std::vector<bool>& shown, mjvScene* scene);

}  // namespace mcp
