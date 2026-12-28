// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/view/SceneRenderer.h"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include "agentic/engine/EngineGuard.h"
#include "lodepng.h"

namespace mcp {

namespace {

constexpr int kSpareGeoms = 2000;  // for contacts, labels, arrows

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

// Leaves out the shapes of bodies that are not shown.
void hideBodies(const mjModel* m, const std::vector<bool>& shown, mjvScene* scene) {
  if (std::find(shown.begin(), shown.end(), false) == shown.end()) return;
  int kept = 0;
  for (int i = 0; i < scene->ngeom; ++i) {
    const int body = bodyOf(m, scene->geoms[i]);
    if (body < 0 || shown[body]) scene->geoms[kept++] = scene->geoms[i];
  }
  scene->ngeom = kept;
}

}  // namespace

std::string Image::png() const {
  std::vector<unsigned char> file;
  const unsigned error = lodepng::encode(file, rgb, static_cast<unsigned>(width),
                                         static_cast<unsigned>(height), LCT_RGB);
  if (error) throw std::runtime_error(std::string("PNG: ") + lodepng_error_text(error));
  return {file.begin(), file.end()};
}

void SceneRenderer::unload() {
  if (!loaded_) return;
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);
  loaded_.reset();
}

void SceneRenderer::load(const std::shared_ptr<const engine::Compiled>& compiled) {
  if (loaded_ == compiled) return;
  unload();
  const mjModel* m = compiled->model.get();
  const int buffer = target_ == Target::kWindow ? mjFB_WINDOW : mjFB_OFFSCREEN;
  mjv_defaultScene(&scene_);
  mjr_defaultContext(&context_);
  engine::guarded("preparing to draw the model", [&] {
    mjv_makeScene(m, &scene_, m->ngeom + kSpareGeoms);
    mjr_makeContext(m, &context_, mjFONTSCALE_100);
    mjr_setBuffer(buffer, &context_);
  });
  loaded_ = compiled;
}

void SceneRenderer::reserve(int width, int height) {
  if (context_.offWidth >= width && context_.offHeight >= height) return;
  engine::guarded("preparing the picture", [&] {
    mjr_resizeOffscreen(std::max(width, context_.offWidth), std::max(height, context_.offHeight),
                        &context_);
    mjr_setBuffer(mjFB_OFFSCREEN, &context_);
  });
}

void SceneRenderer::render(mjData* data, const View& view, Placement placement, const mjrRect& area,
                           const std::string& caption, int highlight) {
  const mjModel* m = loaded_->model.get();
  const std::vector<bool> shown = view.options.shownBodies(m);
  mjvOption option;
  view.options.apply(&option, scene_.flags);
  mjvPerturb selection;
  mjv_defaultPerturb(&selection);
  selection.select = highlight;
  engine::guarded("preparing the picture", [&] {
    // MuJoCo centres endless planes on the camera that the scene had before
    mjv_updateCamera(m, data, &placement.camera, &scene_);
    mjv_updateScene(m, data, &option, &selection, &placement.camera, mjCAT_ALL, &scene_);
  });
  hideBodies(m, shown, &scene_);
  if (placement.orthographicHalfHeight > 0) {
    for (mjvGLCamera& camera : scene_.camera) {
      camera.frustum_top = static_cast<float>(placement.orthographicHalfHeight);
      camera.frustum_bottom = -camera.frustum_top;
    }
  }
  const char* text = caption.empty() ? nullptr : caption.c_str();
  engine::guarded("drawing the picture", [&] {
    mjr_render(area, &scene_, &context_);
    if (text) mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, area, text, nullptr, &context_);
  });
}

int SceneRenderer::bodyAt(const mjData* data, const View& view, double aspect, double x,
                          double y) const {
  const mjModel* m = loaded_->model.get();
  mjvOption option;
  mjtByte flags[mjNRNDFLAG];
  view.options.apply(&option, flags);
  int body = 0;
  engine::guarded("finding the part", [&] {
    mjtNum point[3];
    int geom = -1, flex = -1, skin = -1;
    body = mjv_select(m, data, &option, aspect, x, y, &scene_, point, &geom, &flex, &skin);
  });
  return body > 0 && view.options.shownBodies(m)[body] ? body : 0;
}

Image SceneRenderer::read(const mjrRect& area) {
  if (!loaded_) throw std::logic_error("there is nothing to read without a model");
  Image image{area.width, area.height, {}};
  const size_t row = 3 * static_cast<size_t>(area.width);
  image.rgb.resize(row * static_cast<size_t>(area.height));
  unsigned char* pixels = image.rgb.data();
  engine::guarded("reading the picture", [&] { mjr_readPixels(pixels, nullptr, area, &context_); });
  if (const int error = mjr_getError()) {
    throw ToolError("OpenGL error " + std::to_string(error) + " while drawing");
  }
  // OpenGL starts at the bottom
  for (int y = 0; y < area.height / 2; ++y) {
    std::swap_ranges(pixels + y * row, pixels + (y + 1) * row,
                     pixels + (area.height - 1 - y) * row);
  }
  return image;
}

}  // namespace mcp
