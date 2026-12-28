// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "agentic/view/SceneRenderer.h"
#include "agentic/viewer/Panels.h"
#include "agentic/viewer/Places.h"
#include "agentic/viewer/TokenWindow.h"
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
  // For long work: frame(), but not so often that drawing slows it down much.
  void turn();
  // Waits for input or wake(), at most this long. Returns false when nothing came.
  bool wait(double seconds);
  // From any thread.
  static void wake();
  bool closed() const;

  void setServer(const std::string& url, std::shared_ptr<TokenStore> tokens) {
    tokens_.setServer(url, std::move(tokens));
  }
  // Whether something on screen changes with time alone.
  bool wantsRefresh() const { return tokens_.isOpen(); }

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
  void moveCamera(const std::array<float, 4>& area);

  ViewerModel& model_;
  GLFWwindow* window_ = nullptr;
  std::unique_ptr<SceneRenderer> renderer_;
  std::string settingsFile_;  // where ImGui keeps the layout
  std::string problem_;       // why the scene could not be drawn
  double lastFrame_ = 0;      // when it began
  double frameSeconds_ = 0;   // how long it took
  long frames_ = 0;
  Placement shown_;  // the camera of the last frame
  Places places_;
  std::unique_ptr<Panels> panels_;
  TokenWindow tokens_{places_};
  std::function<void()> input_;  // given to ImGui in the next frame
  Image* screenshot_ = nullptr;  // filled by the next frame
};

}  // namespace mcp
