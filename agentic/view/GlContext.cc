// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/view/GlContext.h"

#include <dlfcn.h>

#include <stdexcept>
#include <string>

namespace mcp {

namespace {

// The few declarations of EGL that are needed, so that building does not depend
// on its headers.
using Display = void*;
using Config = void*;
using Context = void*;
using Surface = void*;
constexpr unsigned kPlatformSurfaceless = 0x31DD;
constexpr unsigned kPlatformDevice = 0x313F;
constexpr unsigned kOpenGlApi = 0x30A2;
constexpr int kSurfaceType = 0x3033, kPbufferBit = 0x0001;
constexpr int kRenderableType = 0x3040, kOpenGlBit = 0x0008;
constexpr int kRedSize = 0x3024, kDepthSize = 0x3025, kStencilSize = 0x3026;
constexpr int kWidth = 0x3057, kHeight = 0x3056, kNone = 0x3038;
constexpr unsigned kGlRenderer = 0x1F01;

}  // namespace

struct GlContext::Egl {
  void* library = nullptr;
  void* (*getProcAddress)(const char*) = nullptr;
  Display (*getDisplay)(void*) = nullptr;
  unsigned (*initialize)(Display, int*, int*) = nullptr;
  unsigned (*chooseConfig)(Display, const int*, Config*, int, int*) = nullptr;
  unsigned (*bindApi)(unsigned) = nullptr;
  Context (*createContext)(Display, Config, Context, const int*) = nullptr;
  Surface (*createPbuffer)(Display, Config, const int*) = nullptr;
  unsigned (*makeCurrent)(Display, Surface, Surface, Context) = nullptr;
  unsigned (*destroyContext)(Display, Context) = nullptr;
  int (*getError)() = nullptr;

  Display display = nullptr;
  Context context = nullptr;
  Surface surface = nullptr;

  template <typename Function>
  void load(Function& function, const char* name) {
    function = reinterpret_cast<Function>(dlsym(library, name));
    if (!function) throw std::runtime_error(std::string("libEGL has no ") + name);
  }

  // Returns "" on success, or why it failed.
  std::string tryDisplay(Display candidate) {
    if (!candidate) return "not available";
    int major = 0, minor = 0;
    if (!initialize(candidate, &major, &minor)) return "cannot be initialised";
    const int wanted[] = {kSurfaceType, kPbufferBit, kRenderableType, kOpenGlBit, kRedSize, 8,
                          kDepthSize,   24,          kStencilSize,    8,          kNone};
    Config config = nullptr;
    int count = 0;
    chooseConfig(candidate, wanted, &config, 1, &count);
    if (!count) config = nullptr;
    if (!bindApi(kOpenGlApi)) return "has no OpenGL";
    Context made = createContext(candidate, config, nullptr, nullptr);
    if (!made) return "cannot make an OpenGL context";
    if (makeCurrent(candidate, nullptr, nullptr, made)) {
      display = candidate;
      context = made;
      return "";
    }
    // drivers without surfaceless contexts need something to draw on
    const int size[] = {kWidth, 16, kHeight, 16, kNone};
    Surface pbuffer = count ? createPbuffer(candidate, config, size) : nullptr;
    if (pbuffer && makeCurrent(candidate, pbuffer, pbuffer, made)) {
      display = candidate;
      context = made;
      surface = pbuffer;
      return "";
    }
    destroyContext(candidate, made);
    return "cannot use its OpenGL context";
  }
};

GlContext::GlContext() : egl_(std::make_unique<Egl>()) {
  Egl& egl = *egl_;
  egl.library = dlopen("libEGL.so.1", RTLD_NOW | RTLD_GLOBAL);
  if (!egl.library) {
    throw std::runtime_error(
        "libEGL.so.1 is not installed (Debian and Ubuntu: libegl1 and libegl-mesa0; Fedora: "
        "mesa-libEGL)");
  }
  egl.load(egl.getProcAddress, "eglGetProcAddress");
  egl.load(egl.getDisplay, "eglGetDisplay");
  egl.load(egl.initialize, "eglInitialize");
  egl.load(egl.chooseConfig, "eglChooseConfig");
  egl.load(egl.bindApi, "eglBindAPI");
  egl.load(egl.createContext, "eglCreateContext");
  egl.load(egl.createPbuffer, "eglCreatePbufferSurface");
  egl.load(egl.makeCurrent, "eglMakeCurrent");
  egl.load(egl.destroyContext, "eglDestroyContext");
  egl.load(egl.getError, "eglGetError");

  const auto platformDisplay = reinterpret_cast<Display (*)(unsigned, void*, const int*)>(
      egl.getProcAddress("eglGetPlatformDisplayEXT"));
  const auto queryDevices =
      reinterpret_cast<unsigned (*)(int, void**, int*)>(egl.getProcAddress("eglQueryDevicesEXT"));
  std::string tried;
  const auto attempt = [&](const std::string& name, Display display) {
    const std::string problem = egl.tryDisplay(display);
    if (problem.empty()) return true;
    tried += (tried.empty() ? "" : "; ") + name + " " + problem;
    return false;
  };
  bool ready = platformDisplay &&
               attempt("EGL surfaceless", platformDisplay(kPlatformSurfaceless, nullptr, nullptr));
  if (!ready && platformDisplay && queryDevices) {
    void* devices[8];
    int count = 0;
    if (!queryDevices(8, devices, &count)) count = 0;
    for (int i = 0; i < count && !ready; ++i) {
      ready = attempt("EGL device " + std::to_string(i),
                      platformDisplay(kPlatformDevice, devices[i], nullptr));
    }
  }
  if (!ready) ready = attempt("EGL default display", egl.getDisplay(nullptr));
  if (!ready) throw std::runtime_error("no OpenGL: " + tried);

  const auto getString =
      reinterpret_cast<const unsigned char* (*)(unsigned)>(egl.getProcAddress("glGetString"));
  const unsigned char* name = getString ? getString(kGlRenderer) : nullptr;
  renderer_ = name ? reinterpret_cast<const char*>(name) : "unknown";
}

GlContext::~GlContext() {
  // The library stays loaded: Mesa does not support being unloaded.
  if (!egl_->context) return;
  egl_->makeCurrent(egl_->display, nullptr, nullptr, nullptr);
  egl_->destroyContext(egl_->display, egl_->context);
}

void GlContext::makeCurrent() {
  if (!egl_->makeCurrent(egl_->display, egl_->surface, egl_->surface, egl_->context)) {
    throw std::runtime_error("cannot switch to the OpenGL context for pictures");
  }
}

void GlContext::release() { egl_->makeCurrent(egl_->display, nullptr, nullptr, nullptr); }

bool GlContext::isSoftware() const {
  return renderer_.find("llvmpipe") != std::string::npos ||
         renderer_.find("softpipe") != std::string::npos ||
         renderer_.find("swrast") != std::string::npos;
}

}  // namespace mcp
