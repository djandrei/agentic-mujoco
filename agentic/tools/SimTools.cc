// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/SimTools.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/Balance.h"
#include "agentic/engine/Controllers.h"
#include "agentic/engine/ModelInfo.h"
#include "agentic/engine/Signals.h"
#include "agentic/tools/Saving.h"
#include "agentic/tools/ToolArgs.h"
#include "agentic/view/CaptureEngine.h"

namespace mcp {

std::string mostStepsText() {
  return " A run can take at most " + std::to_string(engine::kMostSteps / 1'000'000) +
         " million time steps, so with a step of 0.001 s at most " +
         std::to_string(engine::kMostSteps / 1000) + " s.";
}

json velocitySchema() {
  return json{{"type", "object"},
              {"description",
               "Joint name to starting speed: rad/s for a hinge, m/s for a slide, 3 numbers for a "
               "ball, 6 for a free joint (linear, then angular)."},
              {"additionalProperties", {{"type", json::array({"number", "array"})}}}};
}

namespace {

const std::string kRunFile = "Model file. Default: the project's main model.";

json startSchema() {
  json schema = engine::poseSchema(
      "Where to start: a keyframe, joint values and speeds, or the end of the last run. Default: "
      "the model's initial pose, at rest.");
  schema["properties"]["velocities"] = velocitySchema();
  schema["properties"]["last"] = args::flag("Continue from the end of the last run.");
  return schema;
}

// Says so when the files have changed since the run.
void noteStale(EngineSession& session, const engine::Run& run, json* reply) {
  if (run.compiled->isStale(session.project())) {
    (*reply)["note"] =
        "The model's files have changed since this run; run it again to see the "
        "effect.";
  }
}

ToolResult simRun(EngineSession& session, const json& a) {
  const auto compiled = session.model(a.value("file", session.project().mainFile()));
  engine::RunOptions options;
  options.duration = a["durationS"].get<double>();
  options.sampleHz = a.value("sampleHz", 100.0);
  options.timestep = a.value("timestepS", 0.0);
  options.wallSeconds = a.value("timeoutSeconds", 120.0);
  options.controllers = controllersOf(session, a);
  options.pushes = a.value("pushes", json::array());
  json start = a.value("start", json::object());
  if (start.value("last", false)) {
    if (start.contains("key") || start.contains("joints")) {
      throw ToolError("`last` continues from the last run; leave out key and joints");
    }
    options.after = lastRun(session);
  }
  options.velocity = start.value("velocities", json());
  start.erase("velocities");
  start.erase("last");
  options.pose = start;
  // names are checked before the run, which may be long
  const auto signals = a.contains("signals")
                           ? engine::parseSignals(compiled->model.get(), a["signals"])
                           : std::vector<engine::SignalReader>();
  const auto run = engine::simulate(compiled, options,
                                    [&session](const engine::Run& so_far, const mjData* data) {
                                      session.runAdvanced(so_far, data);
                                    });
  session.setRun(run);
  json reply = run->summary;
  reply["file"] = compiled->file;
  if (run->end == engine::RunEnd::kTimeout) {
    reply["notes"].push_back(
        "Stopped by timeoutSeconds (" + engine::number(options.wallSeconds).dump() +
        ") after simulating " + reply["simulatedS"].dump() + " of " +
        engine::number(options.duration).dump() +
        " s. Allow more real time with timeoutSeconds, at most 3600, or continue from here with "
        "start: {last: true}; the new run's time starts at 0 again.");
  }
  if (!signals.empty()) {
    const auto table = engine::readSignals(*run, signals, 0, run->times.back());
    json list = json::array();
    for (size_t i = 0; i < signals.size(); ++i) {
      list.push_back(engine::statistics(signals[i], table, i));
    }
    reply["signals"] = list;
  }
  return ToolResult::data(reply);
}

ToolResult simState(EngineSession& session, const json& a) {
  const auto run = lastRun(session);
  const mjModel* m = run->model();
  std::vector<int> bodies;
  for (const auto& name : a.value("bodies", json::array())) {
    bodies.push_back(engine::findId(m, mjOBJ_BODY, name.get<std::string>()));
  }
  const auto data = engine::makeData(m);
  run->restore(data.get(), run->nearest(a.value("timeS", run->times.back())));
  json reply = engine::stateJson(m, data.get(), bodies, 100);
  reply["file"] = run->compiled->file;
  noteStale(session, *run, &reply);
  return ToolResult::data(reply);
}

std::string csvOf(const std::vector<engine::SignalReader>& signals,
                  const engine::SignalTable& table) {
  std::string text = "time_s";
  for (const auto& signal : signals) {
    text += "," + csvText(signal.name + (signal.unit.empty() ? "" : " [" + signal.unit + "]"));
  }
  text += "\n";
  char buffer[32];
  for (size_t row = 0; row < table.times.size(); ++row) {
    std::snprintf(buffer, sizeof(buffer), "%.9g", table.times[row]);
    text += buffer;
    for (const auto& column : table.values) {
      std::snprintf(buffer, sizeof(buffer), ",%.9g", column[row]);
      text += buffer;
    }
    text += "\n";
  }
  return text;
}

ToolResult simData(EngineSession& session, const json& a) {
  const auto run = lastRun(session);
  const auto signals = engine::parseSignals(run->model(), a.value("signals", json()));
  if (a.contains("csvPath")) {
    refuseReplacing(session, a["csvPath"].get<std::string>(), a.value("replace", false));
  }
  const auto table =
      engine::readSignals(*run, signals, a.value("fromS", 0.0), a.value("toS", run->times.back()));
  json list = json::array();
  for (size_t i = 0; i < signals.size(); ++i) {
    list.push_back(engine::statistics(signals[i], table, i));
  }
  if (a.contains("crossings")) {
    for (size_t i = 0; i < signals.size(); ++i) {
      list[i]["crossings"] =
          engine::crossings(table, i, a["crossings"].get<double>(), a.value("maxRows", 50));
    }
  }
  json reply{{"signals", list}, {"samples", table.times.size()}};
  if (a.contains("csvPath")) {
    const FileChange change =
        session.files().write(a["csvPath"].get<std::string>(), csvOf(signals, table));
    session.fileWritten(change);
    reply["csvPath"] = change.path;
  } else {
    // evenly spaced rows, with the first and the last
    const size_t count = table.times.size();
    const size_t rows = std::min<size_t>(count, a.value("maxRows", 50));
    json times = json::array();
    for (size_t i = 0; i < rows; ++i) {
      const size_t row = rows < 2 ? 0 : i * (count - 1) / (rows - 1);
      times.push_back(engine::number(table.times[row]));
      for (size_t k = 0; k < signals.size(); ++k) {
        reply["signals"][k]["values"].push_back(engine::number(table.values[k][row]));
      }
    }
    reply["timesS"] = times;
  }
  noteStale(session, *run, &reply);
  return ToolResult::data(reply);
}

// One figure for each unit, because a scale can only have one.
std::vector<std::unique_ptr<mjvFigure>> figuresOf(const std::vector<engine::SignalReader>& signals,
                                                  const engine::SignalTable& table) {
  static constexpr float kColors[][3] = {
      {0.40f, 0.70f, 1.00f}, {1.00f, 0.60f, 0.25f}, {0.40f, 0.85f, 0.45f}, {0.80f, 0.55f, 1.00f},
      {0.95f, 0.85f, 0.30f}, {0.30f, 0.85f, 0.85f}, {1.00f, 0.45f, 0.60f}, {0.80f, 0.80f, 0.80f}};
  static constexpr int kMostLines = 8;
  std::vector<std::pair<std::string, std::vector<size_t>>> groups;
  for (size_t i = 0; i < signals.size(); ++i) {
    auto group = std::find_if(groups.begin(), groups.end(), [&](const auto& g) {
      return g.first == signals[i].unit && g.second.size() < kMostLines;
    });
    if (group == groups.end()) group = groups.insert(group, {signals[i].unit, {}});
    group->second.push_back(i);
  }
  constexpr size_t kMostFigures = 4;
  if (groups.size() > kMostFigures) {
    throw ToolError("These signals need " + std::to_string(groups.size()) +
                    " plots, one for each unit; plot at most " + std::to_string(kMostFigures) +
                    " at once");
  }

  std::vector<std::unique_ptr<mjvFigure>> figures;
  for (const auto& [unit, members] : groups) {
    auto figure = std::make_unique<mjvFigure>();
    mjv_defaultFigure(figure.get());
    figure->flg_legend = 1;
    figure->flg_ticklabel[0] = figure->flg_ticklabel[1] = 1;
    figure->flg_extend = 1;
    figure->linewidth = 2;
    figure->gridsize[0] = 6;
    figure->gridsize[1] = 5;
    // dark, because MuJoCo draws the legend with a black outline
    const float background[4] = {0.10f, 0.10f, 0.12f, 1};
    std::copy_n(background, 4, figure->figurergba);
    std::copy_n(background, 4, figure->panergba);
    std::copy_n(background, 4, figure->legendrgba);
    std::fill_n(figure->textrgb, 3, 0.9f);
    std::fill_n(figure->gridrgb, 3, 0.3f);
    std::snprintf(figure->xformat, sizeof(figure->xformat), "%%.4g");
    std::snprintf(figure->yformat, sizeof(figure->yformat), "%%.4g");
    std::snprintf(figure->minwidth, sizeof(figure->minwidth), "-0.00001");
    std::snprintf(figure->xlabel, sizeof(figure->xlabel), "time, s");
    std::snprintf(figure->title, sizeof(figure->title), "%s", unit.c_str());
    const double end = std::max(table.times.back(), table.times.front() + 1e-6);
    figure->range[0][0] = static_cast<float>(table.times.front());
    figure->range[0][1] = static_cast<float>(end);
    double low = INFINITY, high = -INFINITY;
    for (size_t line = 0; line < members.size(); ++line) {
      const auto& values = table.values[members[line]];
      std::snprintf(figure->linename[line], sizeof(figure->linename[line]), "%s",
                    signals[members[line]].name.c_str());
      std::copy_n(kColors[line], 3, figure->linergb[line]);
      const size_t count = values.size(), points = std::min<size_t>(count, mjMAXLINEPNT);
      figure->linepnt[line] = static_cast<int>(points);
      for (size_t i = 0; i < points; ++i) {
        const size_t at = points < 2 ? 0 : i * (count - 1) / (points - 1);
        figure->linedata[line][2 * i] = static_cast<float>(table.times[at]);
        figure->linedata[line][2 * i + 1] = static_cast<float>(values[at]);
        low = std::min(low, values[at]);
        high = std::max(high, values[at]);
      }
    }
    // some room, and never a scale that magnifies rounding errors
    const double room = std::max(0.05 * (high - low), 1e-3 * std::max({1e-3, -low, high}));
    figure->range[1][0] = static_cast<float>(low - room);
    figure->range[1][1] = static_cast<float>(high + room);
    figures.push_back(std::move(figure));
  }
  return figures;
}

ToolResult simPlot(EngineSession& session, const json& a) {
  const auto run = lastRun(session);
  const auto signals = engine::parseSignals(run->model(), a.value("signals", json()));
  const auto table =
      engine::readSignals(*run, signals, a.value("fromS", 0.0), a.value("toS", run->times.back()));
  const auto figures = figuresOf(signals, table);
  const int width = a.value("width", 800);
  const int height = a.value("height", std::min(300 * static_cast<int>(figures.size()) + 100,
                                                static_cast<int>(CaptureEngine::kMaxSize)));
  // below this, the titles and scales leave no room for the lines
  constexpr int kSmallestPlot = 100;
  const int needed = kSmallestPlot * static_cast<int>(figures.size());
  if (width < kSmallestPlot || height < needed) {
    throw ToolError("The picture is too small for " + std::to_string(figures.size()) +
                    " plot(s), one for each unit: it needs at least " +
                    std::to_string(kSmallestPlot) + " x " + std::to_string(needed) + " pixels");
  }
  const Image image = CaptureEngine::instance().drawFigures(run->compiled, figures, width, height);
  json list = json::array();
  for (size_t i = 0; i < signals.size(); ++i) {
    list.push_back(engine::statistics(signals[i], table, i));
  }
  json reply{{"signals", list}};
  noteStale(session, *run, &reply);
  return pictureResult(session, a, reply, image);
}

ToolResult viewSequence(EngineSession& session, const json& a) {
  const auto run = lastRun(session);
  const mjModel* m = run->model();
  View view = session.view();
  if (a.contains("camera")) view.camera.update(a["camera"]);
  if (a.contains("options")) view.options.update(a["options"]);

  std::vector<size_t> samples;
  if (a.contains("timesS")) {
    for (const auto& t : a["timesS"]) samples.push_back(run->nearest(t.get<double>()));
  } else {
    const double from = a.value("fromS", 0.0), to = a.value("toS", run->times.back());
    if (to < from) throw ToolError("`toS` must not be before `fromS`");
    const int count = a.value("count", 6);
    for (int i = 0; i < count; ++i) {
      samples.push_back(run->nearest(count == 1 ? to : from + (to - from) * i / (count - 1)));
    }
  }
  samples.erase(std::unique(samples.begin(), samples.end()), samples.end());

  // the same camera for all, so that movement shows as movement
  const auto data = engine::makeData(m);
  engine::Bounds bounds;
  for (size_t sample : samples) {
    run->restore(data.get(), sample);
    bounds.add(shownBounds(m, data.get(), view));
  }
  const int count = static_cast<int>(samples.size());
  const int columns = std::min(count, a.value("columns", count <= 4 ? 2 : 3));
  const int rows = (count + columns - 1) / columns;
  const int width = a.value("width", 400), height = a.value("height", 300);
  constexpr int kMostPixels = 2 * CaptureEngine::kMaxSize;
  if (columns * width > kMostPixels || rows * height > kMostPixels) {
    const std::string most = std::to_string(kMostPixels);
    throw ToolError("The picture would be too large: " + std::to_string(columns * width) + " x " +
                    std::to_string(rows * height) + " pixels, and the most is " + most + " x " +
                    most + "; use fewer moments or smaller ones");
  }
  Image sheet{columns * width, rows * height, {}};
  sheet.rgb.assign(3 * static_cast<size_t>(sheet.width) * sheet.height, 255);
  json times = json::array();
  for (int i = 0; i < count; ++i) {
    run->restore(data.get(), samples[i]);
    char caption[32];
    std::snprintf(caption, sizeof(caption), "%.3g s", run->times[samples[i]]);
    const Image image = CaptureEngine::instance().draw(run->compiled, data.get(), view, width,
                                                       height, bounds, caption);
    const size_t row = 3 * static_cast<size_t>(width);
    for (int y = 0; y < height; ++y) {
      const size_t to = 3 * (static_cast<size_t>(i / columns * height + y) * sheet.width +
                             static_cast<size_t>(i % columns) * width);
      std::copy_n(image.rgb.begin() + y * row, row, sheet.rgb.begin() + to);
    }
    times.push_back(engine::number(run->times[samples[i]]));
  }
  json reply{{"timesS", times}, {"columns", columns}, {"camera", view.camera.toJson()}};
  noteStale(session, *run, &reply);
  return pictureResult(session, a, reply, sheet);
}

ToolResult controllerCheck(EngineSession& session, const json& a) {
  const auto compiled = session.model(a.value("file", session.project().mainFile()));
  const mjModel* m = compiled->model.get();
  const auto data = engine::makeData(m);
  engine::setPose(m, data.get(), a.value("pose", json()));
  engine::ControllerSet controllers(m, data.get(), controllersOf(session, a));
  controllers.apply(m, data.get());
  json first = json::object();
  for (int i = 0; i < m->nactuator; ++i) {
    first[engine::nameOf(m, mjOBJ_ACTUATOR, i)] =
        engine::number(data->ctrl[engine::controlOf(m, i)]);
  }
  return ToolResult::data(json{{"ok", true},
                               {"file", compiled->file},
                               {"controllers", controllers.describe()},
                               {"controlAtStart", first},
                               {"notes", controllers.notes()}});
}

ToolResult controllerBalance(EngineSession& session, const json& a) {
  const auto compiled = session.model(a.value("file", session.project().mainFile()));
  const std::string path = a.value("savePath", "");
  if (!path.empty()) refuseReplacing(session, path, a.value("replace", false));
  engine::BalanceOptions options;
  options.pose = a.value("pose", json());
  options.actuators = a.value("actuators", std::vector<std::string>());
  options.stiffness = a.value("stiffness", 1.0);
  json reply = engine::balance(*compiled, options);
  reply["file"] = compiled->file;
  if (!path.empty()) {
    const json saved{{"controllers", json::array({reply["controller"]})}};
    const FileChange change = session.files().write(path, saved.dump(1) + "\n");
    session.fileWritten(change);
    reply["savedTo"] = change.path;
    reply.erase("controller");  // the file has it
  }
  return ToolResult::data(reply);
}

}  // namespace

std::shared_ptr<const engine::Run> lastRun(EngineSession& session) {
  if (!session.run()) throw ToolError("Nothing has been simulated yet; call sim_run first");
  return session.run();
}

json controllersOf(EngineSession& session, const json& a) {
  json list = a.value("controllers", json::array());
  if (a.contains("controllersFile")) {
    const std::string path = a["controllersFile"].get<std::string>();
    json file = json::parse(session.files().read(path).content, nullptr, false);
    if (file.is_object() && file.contains("controllers")) file = json(file["controllers"]);
    if (!file.is_array()) {
      throw ToolError("'" + path +
                      "' must hold a JSON list of controllers, or {\"controllers\": "
                      "[...]}");
    }
    // those of the call come last, so that they win
    file.insert(file.end(), list.begin(), list.end());
    list = std::move(file);
  }
  return list;
}

Moment momentOf(EngineSession& session, const json& a) {
  const json pose = a.value("pose", json::object());
  Moment moment;
  if (pose.contains("runTimeS")) {
    if (pose.size() > 1) throw ToolError("`runTimeS` cannot be combined with key or joints");
    moment.run = lastRun(session);
    moment.compiled = moment.run->compiled;
    if (a.contains("file") && a["file"] != moment.compiled->file) {
      throw ToolError("The last run was of '" + moment.compiled->file + "'");
    }
    moment.data = engine::makeData(moment.model());
    moment.run->restore(moment.data.get(), moment.run->nearest(pose["runTimeS"].get<double>()));
    return moment;
  }
  moment.compiled = session.model(a.value("file", session.project().mainFile()));
  moment.data = engine::makeData(moment.model());
  engine::setPose(moment.model(), moment.data.get(), pose);
  return moment;
}

json momentSchema(const std::string& description) {
  json schema = engine::poseSchema(description);
  schema["properties"]["runTimeS"] = args::number("A time in the last sim_run, instead.", 0);
  return schema;
}

void registerSimTools(ToolRegistry& tools, SessionManager& sessions) {
  const json file = args::text(kRunFile);
  const json controllersFile = args::text(
      "A JSON file in the project with a list of controllers, used before those in "
      "`controllers`.");
  const json from = args::number("Start of the part to read (default 0).", 0);
  const json to = args::number("End of the part to read. Default: the end of the run.", 0);
  const auto size = [](const char* what) {
    return args::integer(what, CaptureEngine::kMinSize, CaptureEngine::kMaxSize);
  };

  tools.add(ToolDef{
      "sim_run",
      "Simulate a model and report what happened: how it ended, the final joint values, the range "
      "and top speed of each joint, the largest force of each actuator, contacts and energy. An "
      "unstable simulation stops at once and says where and probably why. The run is kept, until "
      "the next one, for sim_state, sim_data, sim_plot and view_sequence. The same input always "
      "gives the same result.",
      args::object(
          {{"project", args::project()},
           {"file", file},
           {"durationS", args::number("Simulated seconds." + mostStepsText(), 1e-6, 100000)},
           {"start", startSchema()},
           {"controllers", engine::controllersSchema()},
           {"controllersFile", controllersFile},
           {"pushes", engine::pushesSchema()},
           {"signals", engine::signalsSchema("Also report the range of these signals.")},
           {"sampleHz", args::number("How often the state is kept (default 100).", 0.01, 100000)},
           {"timestepS", args::number("Use this time step instead of the model's.", 1e-6, 1)},
           {"timeoutSeconds",
            args::number("Stop after this much real time (default 120) and report what there is.",
                         0.1, 3600)}},
          {"durationS"}),
      [&sessions](const json& a) { return simRun(sessions.resolve(a), a); }, hints::kChangesState});

  tools.add(ToolDef{
      "sim_state",
      "Show the state at one time of the last run: joint positions and speeds, contacts with their "
      "forces and, for the bodies named, position and velocity.",
      args::object({{"project", args::project()},
                    {"timeS", args::number("Default: the end of the run.", 0)},
                    {"bodies", args::list(args::text(""), "Bodies to report.", 0, 100)}}),
      [&sessions](const json& a) { return simState(sessions.resolve(a), a); }, hints::kReads});

  tools.add(ToolDef{
      "sim_data",
      "Read signals over the last run: their range and mean, and either some evenly spaced values "
      "or a CSV file in the project with every sample. With `crossings`, also when they pass a "
      "value "
      "and the period.",
      args::object({{"project", args::project()},
                    {"signals", engine::signalsSchema("Default: the joint positions.")},
                    {"fromS", from},
                    {"toS", to},
                    {"maxRows", args::integer("Values to return (default 50).", 1, 1000)},
                    {"crossings",
                     args::number("Also give the times at which each signal rises and falls "
                                  "through this value, interpolated, and the mean time between two "
                                  "in the same direction, periodS. For an oscillation use its "
                                  "middle. Lists at most maxRows times in each direction.")},
                    {"csvPath", args::text("Write every sample to this file instead.")},
                    {"replace", args::flag("Overwrite the file if it exists.")}}),
      [&sessions](const json& a) { return simData(sessions.resolve(a), a); },
      hints::kChangesState});

  tools.add(ToolDef{
      "sim_plot", "Plot signals over the last run as a picture, with one plot for each unit.",
      args::object(withPicturePath(
          {{"project", args::project()},
           {"signals", engine::signalsSchema("Default: the joint positions.")},
           {"fromS", from},
           {"toS", to},
           {"width", size("Pixels, at least 100 (default 800).")},
           {"height",
            size("Pixels, at least 100 for each plot. Default: by the number of plots.")}})),
      [&sessions](const json& a) { return simPlot(sessions.resolve(a), a); },
      hints::kReplacesFiles});

  tools.add(ToolDef{
      "view_sequence",
      "Show several moments of the last run in one picture, all from the same camera.",
      args::object(withPicturePath(
          {{"project", args::project()},
           {"timesS", args::list(json{{"type", "number"}, {"minimum", 0}}, "The moments.", 1, 25)},
           {"count", args::integer("Or this many, evenly spaced (default 6).", 1, 25)},
           {"fromS", from},
           {"toS", to},
           {"columns", args::integer("Pictures in a row.", 1, 25)},
           {"width", size("Pixels of each picture (default 400).")},
           {"height", size("Pixels of each picture (default 300).")},
           {"camera", args::describe(args::object(Camera::properties()), "As for camera_set.")},
           {"options",
            args::describe(args::object(ViewOptions::properties()), "As for view_options.")}})),
      [&sessions](const json& a) { return viewSequence(sessions.resolve(a), a); },
      hints::kReplacesFiles});

  tools.add(ToolDef{
      "controller_check",
      "Check controllers without simulating: names, values against the actuators' ranges, the "
      "gains that will be used, and the control values at the start.",
      args::object({{"project", args::project()},
                    {"file", file},
                    {"pose", engine::poseSchema("Start pose. Default: the initial pose.")},
                    {"controllers", engine::controllersSchema()},
                    {"controllersFile", controllersFile}}),
      [&sessions](const json& a) { return controllerCheck(sessions.resolve(a), a); },
      hints::kReads});

  tools.add(ToolDef{
      "controller_balance",
      "Compute a controller that keeps the model balanced in a pose, such as an upright pendulum "
      "or a two-wheeled robot. It measures every joint exactly, which a real robot cannot, and "
      "works near the pose only: test it with sim_run, tilted and pushed. Fails, and says why, "
      "when the motors cannot hold the pose.",
      args::object(
          {{"project", args::project()},
           {"file", file},
           {"pose", engine::poseSchema("The pose to keep. Default: the initial pose.")},
           {"actuators", args::list(args::text(""), "Actuators to use. Default: all.", 0, 80)},
           {"stiffness",
            args::number("Above 1 reacts faster with more force; below 1, gentler (default 1).",
                         0.01, 100)},
           {"savePath", args::text("Save it to this JSON file, for `controllersFile`.")},
           {"replace", args::flag("Overwrite the file if it exists.")}}),
      [&sessions](const json& a) { return controllerBalance(sessions.resolve(a), a); },
      hints::kEditsFiles});
}

}  // namespace mcp
