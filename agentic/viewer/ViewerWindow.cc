// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/ViewerWindow.h"

#include <GLFW/glfw3.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <stdexcept>
#include <string>

#include "agentic/engine/ModelInfo.h"
#include "agentic/view/CaptureEngine.h"

namespace mcp {

namespace {

constexpr double kFrameSeconds = 0.016;

std::string g_glfwProblem;

// Made with its folder; "" when that is impossible, and then nothing is kept.
std::string settingsFile() {
  const char* config = std::getenv("XDG_CONFIG_HOME");
  const char* home = std::getenv("HOME");
  std::filesystem::path folder;
  if (config && *config) {
    folder = config;
  } else if (home && *home) {
    folder = std::filesystem::path(home) / ".config";
  } else {
    return "";
  }
  folder /= "agentic-mujoco";
  std::error_code error;
  std::filesystem::create_directories(folder, error);
  return error ? "" : (folder / "viewer.ini").string();
}

// Makes the window's OpenGL context current for the time of one frame.
class CurrentContext {
 public:
  explicit CurrentContext(GLFWwindow* window) {
    CaptureEngine::releaseContext();
    glfwMakeContextCurrent(window);
  }
  ~CurrentContext() { glfwMakeContextCurrent(nullptr); }
};

}  // namespace

ViewerWindow::ViewerWindow(ViewerModel& model) : model_(model) {
  glfwSetErrorCallback([](int, const char* text) { g_glfwProblem = text; });
  if (!glfwInit()) throw std::runtime_error("no window: " + g_glfwProblem);
  glfwWindowHint(GLFW_SAMPLES, 4);
  glfwWindowHint(GLFW_DEPTH_BITS, 24);
  glfwWindowHint(GLFW_STENCIL_BITS, 8);
  window_ = glfwCreateWindow(1400, 860, "Agentic MuJoCo", nullptr, nullptr);
  if (!window_) {
    glfwTerminate();
    throw std::runtime_error("no window: " + g_glfwProblem);
  }
  const CurrentContext current(window_);
  // Waiting for the screen could block for as long as the window is hidden, and
  // the agent with it.
  glfwSwapInterval(0);
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  settingsFile_ = settingsFile();
  io.IniFilename = settingsFile_.empty() ? nullptr : settingsFile_.c_str();
  io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
  io.Fonts->AddFontDefaultVector();
  ImGui::StyleColorsDark();
  ImGui::GetStyle().FontSizeBase = 15;
  ImGui_ImplGlfw_InitForOpenGL(window_, true);
  ImGui_ImplOpenGL3_Init("#version 130");
  panels_ = std::make_unique<Panels>(model_, places_);
  renderer_ = std::make_unique<SceneRenderer>(SceneRenderer::Target::kWindow);
}

ViewerWindow::~ViewerWindow() {
  {
    const CurrentContext current(window_);
    renderer_.reset();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
  }
  glfwDestroyWindow(window_);
  glfwTerminate();
}

bool ViewerWindow::closed() const { return glfwWindowShouldClose(window_); }

void ViewerWindow::wake() { glfwPostEmptyEvent(); }

bool ViewerWindow::wait(double seconds) {
  const double start = glfwGetTime();
  glfwWaitEventsTimeout(seconds);
  // GLFW may return a little before the time is up
  return glfwGetTime() - start < 0.8 * seconds;
}

bool ViewerWindow::frameIfDue() {
  if (glfwGetTime() - lastFrame_ < kFrameSeconds) return false;
  frame();
  return true;
}

void ViewerWindow::turn() {
  if (glfwGetTime() - lastFrame_ > std::max(kFrameSeconds, 5 * frameSeconds_)) frame();
}

void ViewerWindow::frame() {
  glfwPollEvents();
  const CurrentContext current(window_);
  ImGui_ImplOpenGL3_NewFrame();
  ImGui_ImplGlfw_NewFrame();
  if (input_) input_();
  ImGui::NewFrame();
  places_.clear();
  const double now = glfwGetTime();
  // not more: the time in which nothing was drawn is no time of the replay
  model_.advance(std::min(now - lastFrame_, 0.2));
  draw();
  ImGui::Render();
  ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
  if (screenshot_) {
    int width = 0, height = 0;
    glfwGetFramebufferSize(window_, &width, &height);
    *screenshot_ = renderer_->read(mjrRect{0, 0, width, height});
    screenshot_ = nullptr;
  }
  glfwSwapBuffers(window_);
  lastFrame_ = now;
  frameSeconds_ = glfwGetTime() - now;
  ++frames_;
}

void ViewerWindow::draw() {
  const ImGuiViewport* viewport = ImGui::GetMainViewport();
  const float bar = ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().WindowPadding.y;
  const float width = viewport->Size.x, height = std::max(1.0f, viewport->Size.y - bar);
  auto free = panels_->draw(width, height);
  if (model_.playback().run) {
    free[3] = std::max(1.0f, free[3] - bar);
    panels_->playback({free[0], free[1] + free[3], free[2], bar});
  }

  // the 3D view, in pixels from the bottom
  const float scale = ImGui::GetIO().DisplayFramebufferScale.x;
  const auto pixels = [scale](float points) { return static_cast<int>(points * scale); };
  drawScene(mjrRect{pixels(free[0]), pixels(viewport->Size.y - free[1] - free[3]), pixels(free[2]),
                    pixels(free[3])});
  moveCamera(free);
  places_.set("view", free);

  ImGui::SetNextWindowPos({viewport->Pos.x, viewport->Pos.y + height});
  ImGui::SetNextWindowSize({width, bar});
  ImGui::Begin("Status", nullptr,
               ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                   ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoSavedSettings);
  drawStatusBar();
  ImGui::End();
  tokens_.draw();
  if (ImGui::IsKeyPressed(ImGuiKey_F11, false)) panels_->setViewOnly(!panels_->viewOnly());
}

void ViewerWindow::drawScene(const mjrRect& area) {
  if (!model_.compiled()) {
    // by ImGui: MuJoCo loads OpenGL with the first model
    ImDrawList* canvas = ImGui::GetBackgroundDrawList();
    canvas->AddRectFilled({0, 0}, ImGui::GetIO().DisplaySize, IM_COL32(26, 26, 31, 255));
    canvas->AddText({20, 20}, IM_COL32(200, 200, 200, 255),
                    model_.session() ? "The agent has not made a model yet."
                                     : "The agent has not opened a "
                                       "project yet.");
    return;
  }
  try {
    const mjModel* m = model_.compiled()->model.get();
    const View view = model_.view();
    renderer_->load(model_.compiled());
    shown_ = model_.ownCamera()
                 ? *model_.ownCamera()
                 : placeCamera(m, shownBounds(m, model_.data(), view), view,
                               static_cast<double>(area.width) / std::max(1, area.height));
    renderer_->render(model_.data(), view, shown_, area, "",
                      model_.selection() ? model_.selection()->body : 0);
    problem_.clear();
  } catch (const std::exception& e) {
    // for example a body to show that this model does not have
    problem_ = e.what();
  }
}

// Left button turns, right button moves, wheel and middle button zoom.
void ViewerWindow::moveCamera(const std::array<float, 4>& area) {
  const ImGuiIO& io = ImGui::GetIO();
  const float width = area[2], height = area[3];
  if (io.WantCaptureMouse || !model_.compiled() || width < 1 || height < 1) return;
  constexpr float kClick = 4;  // points that the mouse may move in a click
  if (ImGui::IsMouseReleased(ImGuiMouseButton_Left) &&
      io.MouseDragMaxDistanceSqr[0] < kClick * kClick) {
    const int body = renderer_->bodyAt(model_.data(), model_.view(), width / height,
                                       (io.MousePos.x - area[0]) / width,
                                       1 - (io.MousePos.y - area[1]) / height);
    if (body) {
      model_.select("body", engine::nameOf(model_.compiled()->model.get(), mjOBJ_BODY, body));
    } else {
      model_.deselect();
    }
    return;
  }
  int action = mjMOUSE_NONE;
  double nearer = 1;  // factor for the distance
  if (io.MouseWheel != 0) {
    nearer = std::exp(-0.1 * io.MouseWheel);
  } else if (io.MouseDelta.x == 0 && io.MouseDelta.y == 0) {
    return;
  } else if (ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
    action = mjMOUSE_ROTATE_V;
  } else if (ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
    action = mjMOUSE_MOVE_V;
  } else if (ImGui::IsMouseDown(ImGuiMouseButton_Middle)) {
    nearer = std::exp(2 * io.MouseDelta.y / height);
  } else {
    return;
  }
  Placement placement = shown_;
  if (placement.camera.type == mjCAMERA_FIXED) {
    // a camera of the model cannot be moved: start from the view that fits all
    View view = model_.view();
    view.camera = Camera();
    const mjModel* m = model_.compiled()->model.get();
    placement = placeCamera(m, shownBounds(m, model_.data(), view), view, width / height);
  }
  if (action == mjMOUSE_NONE) {
    placement.camera.distance *= nearer;
    placement.orthographicHalfHeight *= nearer;
  } else {
    mjv_moveCamera(model_.compiled()->model.get(), action, io.MouseDelta.x / height,
                   io.MouseDelta.y / height, &placement.camera);
  }
  model_.ownCamera() = placement;
}

void ViewerWindow::drawStatusBar() {
  ImGui::AlignTextToFramePadding();
  if (model_.paused) {
    ImGui::PushStyleColor(ImGuiCol_Button, IM_COL32(170, 90, 20, 255));
    if (places_.button("Resume agent")) model_.paused = false;
    ImGui::PopStyleColor();
  } else if (places_.button("Pause agent")) {
    model_.paused = true;
  }
  ImGui::SameLine();
  if (model_.session()) {
    ImGui::TextUnformatted(model_.session()->project().root().filename().string().c_str());
    if (model_.compiled()) {
      ImGui::SameLine();
      ImGui::TextDisabled("%s", model_.compiled()->file.c_str());
    }
    ImGui::SameLine();
  }
  panels_->buttons();
  ImGui::SameLine(0, 10);
  if (places_.button("View only")) panels_->setViewOnly(!panels_->viewOnly());
  ImGui::SameLine();
  if (model_.ownCamera()) {
    if (places_.button("Agent's view")) model_.ownCamera().reset();
    ImGui::SameLine();
  }
  if (!problem_.empty()) {
    ImGui::TextColored({1, 0.5f, 0.4f, 1}, "%s", problem_.c_str());
    ImGui::SameLine();
  }
  tokens_.drawStatus();
}

void ViewerWindow::play(const nlohmann::json& input) {
  for (const auto& event : input) {
    input_ = [&event] {
      ImGuiIO& io = ImGui::GetIO();
      if (event.contains("move")) {
        io.AddMousePosEvent(event["move"][0].get<float>(), event["move"][1].get<float>());
      } else if (event.contains("down")) {
        io.AddMouseButtonEvent(event["down"].get<int>(), true);
      } else if (event.contains("up")) {
        io.AddMouseButtonEvent(event["up"].get<int>(), false);
      } else if (event.contains("wheel")) {
        io.AddMouseWheelEvent(0, event["wheel"].get<float>());
      } else if (event.contains("text")) {
        io.AddInputCharactersUTF8(event["text"].get<std::string>().c_str());
      } else if (event.value("key", "") == "F11") {
        io.AddKeyEvent(ImGuiKey_F11, true);
        io.AddKeyEvent(ImGuiKey_F11, false);
      }
    };
    frame();
    input_ = nullptr;
    frame();
  }
}

nlohmann::json ViewerWindow::toJson() const {
  int width = 0, height = 0;
  glfwGetWindowSize(window_, &width, &height);
  return {{"window", {width, height}},
          {"frames", frames_},
          {"places", places_.all()},
          {"problem", problem_},
          {"panels", panels_->toJson()},
          {"viewOnly", panels_->viewOnly()},
          {"clipboard", ImGui::GetClipboardText() ? ImGui::GetClipboardText() : ""}};
}

Image ViewerWindow::screenshot() {
  Image image;
  screenshot_ = &image;
  frame();
  return image;
}

}  // namespace mcp
