// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/viewer/ViewerApp.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "agentic/app/Application.h"
#include "agentic/app/MainThreadQueue.h"
#include "agentic/protocol/CallContext.h"
#include "agentic/tools/CoreTools.h"
#include "agentic/tools/ToolArgs.h"
#include "agentic/transport/TokenFile.h"
#include "agentic/view/Base64.h"
#include "agentic/viewer/ViewerModel.h"
#include "agentic/viewer/ViewerWindow.h"

namespace mcp {

namespace {

// For the end-to-end test: plays input and describes the whole window.
void addViewerState(ToolRegistry& tools, ViewerModel& model, ViewerWindow& window) {
  tools.add(ToolDef{"viewer_state", "Test only: play input, then describe the viewer.",
                    args::object({{"input", args::list(json{{"type", "object"}}, "")},
                                  {"screenshot", args::flag("")}}),
                    [&model, &window](const json& a) {
                      window.play(a.value("input", json::array()));
                      window.frame();
                      json state = model.toJson();
                      state.update(window.toJson());
                      ToolResult result = ToolResult::data(state);
                      if (a.value("screenshot", false)) {
                        result.content.push_back(
                            imageContent(base64Encode(window.screenshot().png()), "image/png"));
                      }
                      return result;
                    },
                    hints::kReads});
}

}  // namespace

bool hasDisplay() {
#ifdef __linux__
  const auto set = [](const char* name) {
    const char* value = std::getenv(name);
    return value && *value;
  };
  return set("DISPLAY") || set("WAYLAND_DISPLAY");
#else
  return true;
#endif
}

int runViewer(const Options& options) {
  ViewerModel model;
  Options withoutProject = options;
  withoutProject.project.clear();
  Application application("viewer", withoutProject);
  ViewerWindow window(model);
  installSignalHandlers();
  if (testHooksEnabled()) addViewerState(application.tools(), model, window);

  model.setTurn([&window] { window.turn(); });
  application.sessions().setObserver(&model);
  application.sessions().setCurrentChanged(
      [&model](EngineSession* session) { model.follow(session); });
  if (!options.project.empty()) application.sessions().open(options.project);

  application.server().setToolGate([&model, &window](const std::string& tool) {
    if (auto refusal = model.refusal(tool)) return refusal;
    if (tool != "viewer_state") {
      model.callStarted(tool);
      window.frameIfDue();  // so that a long compile shows what is going on
    }
    return std::optional<std::string>();
  });
  application.server().setToolObserver([&model](const std::string& tool, const json& arguments,
                                                const ToolResult& result, double millis) {
    if (tool != "viewer_state") model.callFinished(tool, arguments, result, millis);
  });

  MainThreadQueue queue(ViewerWindow::wake);
  HttpOptions http;
  http.port = static_cast<unsigned short>(options.port ? options.port : Options::kDefaultPort);
  const std::string token = options.token.empty() ? generateToken() : options.token;
  http.tokens = std::make_shared<TokenStore>();
  http.tokens->addValue(token, "startup");
  HttpTransport transport(application.server(), http,
                          [&queue](const std::function<void()>& fn) { queue.execute(fn); });
  window.frame();
  startHttp(transport, options, token);
  window.setServer(transport.url(), http.tokens);

  // Draws only after something happened, a few frames because ImGui needs them
  // to react to an event. An idle window costs nothing.
  constexpr int kFramesPerEvent = 4;
  int wanted = kFramesPerEvent;
  while (!CallContext::stopRequested() && !window.closed()) {
    if (model.animating()) wanted = std::max(wanted, 1);
    if (window.wait(wanted ? 0.005 : 0.5)) wanted = kFramesPerEvent;
    while (queue.runOne(std::chrono::milliseconds(0))) window.frameIfDue();
    if (window.wantsRefresh()) wanted = std::max(wanted, 1);
    if (wanted && window.frameIfDue()) --wanted;
  }
  queue.shutdown();
  transport.stop();
  if (!options.tokenFile.empty()) removeTokenFile(options.tokenFile);
  application.sessions().setCurrentChanged(nullptr);
  application.sessions().setObserver(nullptr);
  return 0;
}

}  // namespace mcp
