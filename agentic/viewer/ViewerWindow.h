// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "agentic/view/SceneRenderer.h"
#include "agentic/viewer/ViewerModel.h"

struct GLFWwindow;

namespace mcp {

// The window: draws a ViewerModel with MuJoCo's renderer and Dear ImGui, and
// turns the mouse and keyboard into changes of it. For the main thread. Its
// OpenGL context is current only inside frame(), because tools draw pictures
// with another one on the same thread.
class ViewerWindow {
 public:
  // Throws std::runtime_error when no window can be opened.
  explicit ViewerWindow(ViewerModel& model);
  ~ViewerWindow();
  ViewerWindow(const ViewerWindow&) = delete;
  ViewerWindow& operator=(const ViewerWindow&) = delete;

  // Handles input and draws. May be called while a tool runs, but not from
  // within a frame.
  void frame();
  // frame(), unless the last one was less than 16 ms ago; then false.
  bool frameIfDue();
  // Waits for input or wake(), at most this long. Returns false when nothing came.
  bool wait(double seconds);
  // From any thread.
  static void wake();
  bool closed() const;

  void setServerText(const std::string& text) { serverText_ = text; }

  // For tests: input as if from the person, the places of the buttons, and what
  // is on the screen. `input` is a list of {"move": [x, y]}, {"down": button},
  // {"up": button}, {"wheel": steps} and {"key": "F11"}.
  void play(const nlohmann::json& input);
  nlohmann::json toJson() const;
  Image screenshot();

 private:
  void draw();
  void drawScene(const mjrRect& area);
  void drawStatusBar();
  void moveCamera(float width, float height);
  // An ImGui button whose place is kept for the tests.
  bool button(const char* label);
  void remember(const char* label);

  ViewerModel& model_;
  GLFWwindow* window_ = nullptr;
  std::unique_ptr<SceneRenderer> renderer_;
  std::string serverText_;
  std::string problem_;  // why the scene could not be drawn
  double lastFrame_ = 0;
  long frames_ = 0;
  Placement shown_;  // the camera of the last frame
  std::map<std::string, std::array<float, 4>> places_;
  std::function<void()> input_;  // given to ImGui in the next frame
  Image* screenshot_ = nullptr;  // filled by the next frame
};

}  // namespace mcp
