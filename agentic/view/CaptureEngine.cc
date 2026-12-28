// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/view/CaptureEngine.h"

#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "agentic/engine/EngineGuard.h"

namespace mcp {

namespace {

struct Instance {
  std::unique_ptr<CaptureEngine> engine;
  std::string problem;
};

Instance& state() {
  static Instance* const kState = new Instance;  // never destroyed: drivers may be gone by then
  return *kState;
}

}  // namespace

std::string CaptureEngine::problem() {
  Instance& s = state();
  if (!s.engine && s.problem.empty()) {
    try {
      s.engine.reset(new CaptureEngine);
    } catch (const std::exception& e) {
      s.problem = e.what();
    }
  }
  return s.problem;
}

CaptureEngine& CaptureEngine::instance() {
  const std::string reason = problem();
  if (!reason.empty()) throw ToolError("This computer cannot draw pictures: " + reason);
  return *state().engine;
}

void CaptureEngine::releaseContext() {
  if (state().engine) state().engine->gl_.release();
}

Image CaptureEngine::draw(const std::shared_ptr<const engine::Compiled>& compiled, mjData* data,
                          const View& view, int width, int height,
                          const std::optional<engine::Bounds>& within, const std::string& caption) {
  const mjModel* m = compiled->model.get();
  const Placement placement = placeCamera(m, within ? *within : shownBounds(m, data, view), view,
                                          static_cast<double>(width) / static_cast<double>(height));
  gl_.makeCurrent();
  renderer_.load(compiled);
  renderer_.reserve(width, height);
  const mjrRect area{0, 0, width, height};
  renderer_.render(data, view, placement, area, caption);
  return renderer_.read(area);
}

Image CaptureEngine::drawFigures(const std::shared_ptr<const engine::Compiled>& compiled,
                                 const std::vector<std::unique_ptr<mjvFigure>>& figures, int width,
                                 int height) {
  gl_.makeCurrent();
  renderer_.load(compiled);  // for its fonts
  renderer_.reserve(width, height);
  const mjrContext* context = &renderer_.context();
  const int count = static_cast<int>(figures.size());
  for (int i = 0; i < count; ++i) {
    const int top = height - height * i / count, bottom = height - height * (i + 1) / count;
    const mjrRect area{0, bottom, width, top - bottom};
    mjvFigure* figure = figures[i].get();
    engine::guarded("drawing the plot", [&] { mjr_figure(area, figure, context); });
  }
  return renderer_.read(mjrRect{0, 0, width, height});
}

}  // namespace mcp
