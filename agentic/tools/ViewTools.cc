// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/ViewTools.h"

#include <string>

#include "agentic/engine/ModelInfo.h"
#include "agentic/tools/ToolArgs.h"
#include "agentic/view/Base64.h"
#include "agentic/view/CaptureEngine.h"

namespace mcp {

namespace {

json withProject(json properties) {
  properties["project"] = args::project();
  return properties;
}

ToolResult viewCapture(EngineSession& session, const json& a) {
  const auto compiled = session.model(a.value("file", session.project().mainFile()));
  const mjModel* m = compiled->model.get();
  View view = session.view();
  if (a.contains("camera")) view.camera.update(a["camera"]);
  if (a.contains("options")) view.options.update(a["options"]);
  const auto data = engine::makeData(m);
  engine::setPose(m, data.get(), a.value("pose", json()));
  const int width = a.value("width", 640), height = a.value("height", 480);
  const Image image = CaptureEngine::instance().draw(compiled, data.get(), view, width, height);
  ToolResult result = ToolResult::data(json{{"file", compiled->file},
                                            {"width", width},
                                            {"height", height},
                                            {"camera", view.camera.toJson()}});
  const std::string png = image.png();
  result.content.insert(result.content.begin(), imageContent(base64Encode(png), "image/png"));
  return result;
}

}  // namespace

void registerViewTools(ToolRegistry& tools, SessionManager& sessions) {
  tools.add(ToolDef{"camera_get", "Show the camera and the display options that pictures use.",
                    args::object({{"project", args::project()}}),
                    [&sessions](const json& a) {
                      const View& view = sessions.resolve(a).view();
                      return ToolResult::data(json{{"camera", view.camera.toJson()},
                                                   {"options", view.options.toJson()}});
                    },
                    hints::kReads});

  tools.add(ToolDef{
      "camera_set",
      "Set the camera for the pictures that follow. Unless a point and distance are given, it is "
      "placed so that everything shown fits. Fields left out keep their value.",
      args::object(withProject(Camera::properties())),
      [&sessions](const json& a) {
        auto& session = sessions.resolve(a);
        View view = session.view();
        view.camera.update(a);
        session.setView(view);
        return ToolResult::data(json{{"camera", view.camera.toJson()}});
      },
      hints::kChangesState});

  tools.add(ToolDef{
      "view_options",
      "Set what the pictures that follow show: joint axes, centres of mass, contacts, labels, only "
      "some bodies, and so on. Fields left out keep their value.",
      args::object(withProject(ViewOptions::properties())),
      [&sessions](const json& a) {
        auto& session = sessions.resolve(a);
        View view = session.view();
        view.options.update(a);
        session.setView(view);
        return ToolResult::data(json{{"options", view.options.toJson()}});
      },
      hints::kChangesState});

  const auto size = [](const char* what) {
    return args::integer(what, CaptureEngine::kMinSize, CaptureEngine::kMaxSize);
  };
  tools.add(ToolDef{
      "view_capture",
      "Take a picture of a model in a given pose. `camera` and `options` apply to this picture "
      "only. Use numbers from geometry_info to confirm what a picture seems to show.",
      args::object(
          {{"project", args::project()},
           {"file", args::text("Model file. Default: the project's main model.")},
           {"pose", engine::poseSchema("Pose to draw. Default: the initial pose.")},
           {"width", size("Pixels (default 640).")},
           {"height", size("Pixels (default 480).")},
           {"camera", args::describe(args::object(Camera::properties()), "As for camera_set.")},
           {"options",
            args::describe(args::object(ViewOptions::properties()), "As for view_options.")}}),
      [&sessions](const json& a) { return viewCapture(sessions.resolve(a), a); }, hints::kReads});
}

}  // namespace mcp
