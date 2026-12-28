// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>

namespace mcp {

// An OpenGL context without a window, made with EGL. It needs no display server
// and no GPU: Mesa then draws on the processor. libEGL is loaded at run time, so
// that the program starts without it and can say what is missing.
class GlContext {
 public:
  // Throws std::runtime_error with every way that was tried.
  GlContext();
  ~GlContext();
  GlContext(const GlContext&) = delete;
  GlContext& operator=(const GlContext&) = delete;

  void makeCurrent();
  // Leaves the thread without a context. With Mesa a thread cannot have an EGL
  // context and one of the window system at once.
  void release();
  // Such as "llvmpipe (LLVM 20.1, 256 bits)".
  const std::string& renderer() const { return renderer_; }
  // Whether pictures are drawn by the processor.
  bool isSoftware() const;

 private:
  struct Egl;
  std::unique_ptr<Egl> egl_;
  std::string renderer_;
};

}  // namespace mcp
