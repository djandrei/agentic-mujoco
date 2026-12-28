// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/view/CaptureEngine.h"

#include <algorithm>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include "agentic/engine/EngineGuard.h"
#include "lodepng.h"

namespace mcp {

namespace {

constexpr int kSpareGeoms = 2000;  // for contacts, labels, arrows

struct Instance {
  std::unique_ptr<CaptureEngine> engine;
  std::string problem;
};

int bodyOf(const mjModel* m, const mjvGeom& geom) {
  if (geom.objid < 0) return -1;
  switch (geom.objtype) {
    case mjOBJ_GEOM:
      return m->geom_bodyid[geom.objid];
    case mjOBJ_SITE:
      return m->site_bodyid[geom.objid];
    case mjOBJ_JOINT:
      return m->jnt_bodyid[geom.objid];
    case mjOBJ_BODY:
    case mjOBJ_XBODY:
      return geom.objid;
    default:
      return -1;
  }
}

}  // namespace

std::string Image::png() const {
  std::vector<unsigned char> file;
  const unsigned error = lodepng::encode(file, rgb, static_cast<unsigned>(width),
                                         static_cast<unsigned>(height), LCT_RGB);
  if (error) throw std::runtime_error(std::string("PNG: ") + lodepng_error_text(error));
  return {file.begin(), file.end()};
}

void hideBodies(const mjModel* m, const std::vector<bool>& shown, mjvScene* scene) {
  if (std::find(shown.begin(), shown.end(), false) == shown.end()) return;
  int kept = 0;
  for (int i = 0; i < scene->ngeom; ++i) {
    const int body = bodyOf(m, scene->geoms[i]);
    if (body < 0 || shown[body]) scene->geoms[kept++] = scene->geoms[i];
  }
  scene->ngeom = kept;
}

namespace {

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

void CaptureEngine::unload() {
  if (!loaded_) return;
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);
  loaded_.reset();
}

void CaptureEngine::load(const std::shared_ptr<const engine::Compiled>& compiled) {
  if (loaded_ == compiled) return;
  unload();
  const mjModel* m = compiled->model.get();
  mjv_defaultScene(&scene_);
  mjr_defaultContext(&context_);
  engine::guarded("preparing to draw the model", [&] {
    mjv_makeScene(m, &scene_, m->ngeom + kSpareGeoms);
    mjr_makeContext(m, &context_, mjFONTSCALE_100);
    mjr_setBuffer(mjFB_OFFSCREEN, &context_);
  });
  loaded_ = compiled;
}

void CaptureEngine::resize(int width, int height) {
  if (context_.offWidth >= width && context_.offHeight >= height) return;
  engine::guarded("preparing the picture", [&] {
    mjr_resizeOffscreen(std::max(width, context_.offWidth), std::max(height, context_.offHeight),
                        &context_);
    mjr_setBuffer(mjFB_OFFSCREEN, &context_);
  });
}

Image CaptureEngine::readImage(int width, int height) {
  Image image{width, height, std::vector<unsigned char>(3 * width * height)};
  unsigned char* pixels = image.rgb.data();
  const mjrRect area{0, 0, width, height};
  engine::guarded("reading the picture", [&] { mjr_readPixels(pixels, nullptr, area, &context_); });
  if (const int error = mjr_getError()) {
    throw ToolError("OpenGL error " + std::to_string(error) + " while drawing");
  }
  // OpenGL starts at the bottom
  const size_t row = 3 * static_cast<size_t>(width);
  for (int y = 0; y < height / 2; ++y) {
    std::swap_ranges(pixels + y * row, pixels + (y + 1) * row, pixels + (height - 1 - y) * row);
  }
  return image;
}

Image CaptureEngine::draw(const std::shared_ptr<const engine::Compiled>& compiled, mjData* data,
                          const View& view, int width, int height,
                          const std::optional<engine::Bounds>& within, const std::string& caption) {
  const mjModel* m = compiled->model.get();
  const std::vector<bool> shown = view.options.shownBodies(m);
  Placement placement = placeCamera(m, within ? *within : shownBounds(m, data, view), view,
                                    static_cast<double>(width) / static_cast<double>(height));
  gl_.makeCurrent();
  load(compiled);
  resize(width, height);

  mjvOption option;
  view.options.apply(&option, scene_.flags);
  engine::guarded("preparing the picture", [&] {
    // MuJoCo centres endless planes on the camera that the scene had before
    mjv_updateCamera(m, data, &placement.camera, &scene_);
    mjv_updateScene(m, data, &option, nullptr, &placement.camera, mjCAT_ALL, &scene_);
  });
  hideBodies(m, shown, &scene_);
  if (placement.orthographicHalfHeight > 0) {
    for (mjvGLCamera& camera : scene_.camera) {
      camera.frustum_top = static_cast<float>(placement.orthographicHalfHeight);
      camera.frustum_bottom = -camera.frustum_top;
    }
  }
  const mjrRect area{0, 0, width, height};
  const char* text = caption.empty() ? nullptr : caption.c_str();
  engine::guarded("drawing the picture", [&] {
    mjr_render(area, &scene_, &context_);
    if (text) mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, area, text, nullptr, &context_);
  });
  return readImage(width, height);
}

Image CaptureEngine::drawFigures(const std::shared_ptr<const engine::Compiled>& compiled,
                                 const std::vector<std::unique_ptr<mjvFigure>>& figures, int width,
                                 int height) {
  gl_.makeCurrent();
  load(compiled);  // for its fonts
  resize(width, height);
  const int count = static_cast<int>(figures.size());
  const mjrRect all{0, 0, width, height};
  engine::guarded("drawing the plot", [&] { mjr_rectangle(all, 1, 1, 1, 1); });
  for (int i = 0; i < count; ++i) {
    const int top = height - height * i / count, bottom = height - height * (i + 1) / count;
    const mjrRect area{0, bottom, width, top - bottom};
    mjvFigure* figure = figures[i].get();
    engine::guarded("drawing the plot", [&] { mjr_figure(area, figure, &context_); });
  }
  return readImage(width, height);
}

}  // namespace mcp
