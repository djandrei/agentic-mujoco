// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/CheckTools.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "agentic/engine/DesignChecks.h"
#include "agentic/engine/ModelInfo.h"
#include "agentic/engine/Signals.h"
#include "agentic/engine/SourceEdit.h"
#include "agentic/tools/SimTools.h"
#include "agentic/tools/ToolArgs.h"

namespace mcp {

namespace {

constexpr size_t kMostVariants = 200;
constexpr int kMostPoses = 100000;

ToolResult checkClearance(EngineSession& session, const json& a) {
  const bool overRun = a.value("lastRun", false);
  if (overRun && (a.contains("ranges") || a.contains("pose") || a.contains("file"))) {
    throw ToolError(
        "`lastRun` uses the model and the motion of the last run: send only `a`, `b`, `minimumM` "
        "and `lastRun`");
  }
  if (a.contains("ranges")) {
    double poses = 1;
    for (size_t i = 0; i < a["ranges"].size(); ++i) poses *= a.value("steps", 20) + 1;
    if (poses > kMostPoses) {
      throw ToolError("That is too many poses; use fewer `steps` or `ranges`");
    }
  }
  if (overRun) {
    const auto run = lastRun(session);
    const auto data = engine::makeData(run->model());
    return ToolResult::data(engine::checkClearance(run->model(), data.get(), run.get(), a));
  }
  const Moment moment = momentOf(session, a);
  return ToolResult::data(engine::checkClearance(moment.model(), moment.data.get(), nullptr, a));
}

ToolResult checkStability(EngineSession& session, const json& a) {
  const Moment moment = momentOf(session, a);
  return ToolResult::data(engine::checkStability(moment.model(), moment.data.get(), a));
}

// One number for a whole run.
double measured(const engine::Run& run, const json& measure) {
  const auto signals = engine::parseSignals(run.model(), json::array({measure["signal"]}));
  if (signals.size() != 1) {
    throw ToolError("`signal` must be a single number; add an index such as sensor:force[2]");
  }
  const auto table = engine::readSignals(run, signals, measure.value("fromS", 0.0),
                                         measure.value("toS", run.times.back()));
  const std::vector<double>& values = table.values[0];
  const std::string of = measure.value("of", "last");
  if (of == "last") return values.back();
  if (of == "min") return *std::min_element(values.begin(), values.end());
  if (of == "max") return *std::max_element(values.begin(), values.end());
  double sum = 0, most = 0;
  for (double value : values) {
    sum += value;
    most = std::max(most, std::abs(value));
  }
  return of == "mean" ? sum / static_cast<double>(values.size()) : most;
}

ToolResult designSweep(EngineSession& session, const json& a) {
  const json& vary = a["vary"];
  const json& measure = a["measure"];
  const bool together = a.value("combine", "grid") == "together";
  size_t variants = together ? vary[0]["values"].size() : 1;
  for (const auto& item : vary) {
    const size_t count = item["values"].size();
    if (together && count != variants) {
      throw ToolError("With combine \"together\" every entry of `vary` needs as many values");
    }
    if (!together) variants *= count;
    if (variants > kMostVariants) {
      throw ToolError("That is more than " + std::to_string(kMostVariants) +
                      " variants; try fewer values, then more around the best");
    }
  }
  const std::string goal = a.value("goal", "max");
  if ((goal == "target") != a.contains("target")) {
    throw ToolError("Give `target` exactly when `goal` is \"target\"");
  }

  const auto original = session.model(a.value("file", session.project().mainFile()));
  // a wrong signal name is reported once, not for every variant
  engine::parseSignals(original->model.get(), json::array({measure["signal"]}));
  engine::RunOptions options;
  options.duration = a["durationS"].get<double>();
  options.sampleHz = a.value("sampleHz", 100.0);
  options.timestep = a.value("timestepS", 0.0);
  options.controllers = controllersOf(session, a);
  options.pushes = a.value("pushes", json::array());
  json start = a.value("start", json::object());
  options.velocity = start.value("velocities", json());
  start.erase("velocities");
  options.pose = start;

  using Clock = std::chrono::steady_clock;
  const auto end = Clock::now() + std::chrono::duration<double>(a.value("timeoutSeconds", 300.0));
  const auto secondsLeft = [&] {
    return std::chrono::duration<double>(end - Clock::now()).count();
  };
  // simulates one design; fills in its result, or why there is none
  const auto evaluate = [&](const std::shared_ptr<const engine::Compiled>& compiled, json* row) {
    options.wallSeconds = std::max(0.001, secondsLeft());
    const auto run = engine::simulate(compiled, options);
    if (run->end == engine::RunEnd::kCancelled) throw ToolError("Cancelled");
    if (run->end == engine::RunEnd::kTimeout) {
      (*row)["error"] = "Not finished within timeoutSeconds";
    } else if (run->end == engine::RunEnd::kUnstable) {
      (*row)["error"] =
          "The simulation became unstable at " + engine::number(run->times.back()).dump() + " s";
    } else {
      (*row)["result"] = engine::number(measured(*run, measure));
    }
  };

  json unchanged = json::object();
  evaluate(original, &unchanged);
  const auto texts = engine::textsOf(original->sources);
  json rows = json::array();
  std::optional<double> bestScore;
  size_t best = 0;
  for (size_t i = 0; i < variants && secondsLeft() > 0; ++i) {
    std::vector<engine::Edit> edits;
    json values = json::array();
    size_t rest = i;
    for (const auto& item : vary) {
      const size_t count = item["values"].size();
      const json& value = item["values"][together ? i : rest % count];
      rest /= count;
      json edit{{"target", item["target"]}, {"set", {{item["attribute"], value}}}};
      for (const char* key : {"file", "line"}) {
        if (item.contains(key)) edit[key] = item[key];
      }
      edits.push_back(engine::parseEdit(edit));
      values.push_back(value);
    }
    json row{{"values", values}};
    // a target that is not there is wrong for all variants, so this may throw
    const auto edited = engine::applyEdits(texts, edits);
    const auto compiled = std::make_shared<const engine::Compiled>(
        engine::compileModel(session.project(), original->file, edited.files));
    if (compiled->ok()) {
      evaluate(compiled, &row);
    } else {
      row["error"] = compiled->error().what();
    }
    if (row.contains("result") && row["result"].is_number()) {
      const double result = row["result"].get<double>();
      const double score = goal == "max"   ? result
                           : goal == "min" ? -result
                                           : -std::abs(result - a["target"].get<double>());
      if (!bestScore || score > *bestScore) {
        bestScore = score;
        best = i;
      }
    }
    rows.push_back(row);
  }

  json names = json::array();
  for (const auto& item : vary) {
    names.push_back(item["target"].get<std::string>() + " " + item["attribute"].get<std::string>());
  }
  json reply{{"file", original->file},
             {"varied", names},
             {"unchanged", unchanged},
             {"variants", rows},
             {"assumptions",
              {"Every variant starts the same way, with the same controllers; they are not tuned "
               "again for each one.",
               "The files have not changed; use model_set to keep a variant.",
               "The best is the best of the values tried, for this one measure."}}};
  if (bestScore) {
    reply["best"] = rows[best];
    for (size_t k = 0; k < vary.size(); ++k) {
      const json& list = vary[k]["values"];
      const json& value = rows[best]["values"][k];
      if (list.size() < 3 || !value.is_number()) continue;
      if (value == *std::min_element(list.begin(), list.end()) ||
          value == *std::max_element(list.begin(), list.end())) {
        reply["note"] = "The best is at the end of the values tried; going further may be better.";
      }
    }
  }
  if (rows.size() < variants) {
    reply["notRun"] = variants - rows.size();
  }
  return ToolResult::data(reply);
}

}  // namespace

void registerCheckTools(ToolRegistry& tools, SessionManager& sessions) {
  const json file = args::text("Model file. Default: the project's main model.");
  const json names = json{{"type", "string"}};
  const json start = engine::poseSchema(
      "Where the other joints are: a keyframe or joint values. Default: the initial pose.");

  tools.add(ToolDef{
      "check_torque",
      "Find the torque each joint needs, and compare it with what its motors can deliver: to hold "
      "a pose (default), to hold any pose within the limits (`anyPose`), or to follow a motion "
      "(`motion`). A payload can be added. Calculated from the masses and inertias, so it needs no "
      "controller and no simulation.",
      args::object(
          {{"project", args::project()},
           {"file", file},
           {"pose", start},
           {"anyPose", args::flag("Search for the worst pose of each joint.")},
           {"motion",
            args::list(args::object(
                           {{"joint", args::text("A hinge or slide.")},
                            {"times", args::list(json{{"type", "number"}}, "Seconds.", 2, 100)},
                            {"values", args::list(json{{"type", "number"}},
                                                  "Positions at these times: rad or m.", 2, 100)}},
                           {"joint", "times", "values"}),
                       "Moves through these positions, smoothly, stopping at each.", 1, 50)},
           {"joints", args::list(names, "Joints to check. Default: all with a motor.", 1)},
           {"payload",
            args::object({{"massKg", args::number("Extra mass.", 0)},
                          {"site", args::text("Where it is held.")},
                          {"body", args::text("Or the body that carries it, at its centre.")}},
                         {"massKg"})},
           {"marginFactor",
            args::number("Available torque divided by needed torque must be at least this. "
                         "Default 1.3.",
                         1)}}),
      [&sessions](const json& a) {
        EngineSession& session = sessions.resolve(a);
        const auto compiled = session.model(a.value("file", session.project().mainFile()));
        return ToolResult::data(engine::checkTorque(compiled->model.get(), a));
      },
      hints::kReads});

  tools.add(ToolDef{
      "check_reach",
      "Find where a gripper or tool can go within the joint limits: the farthest and nearest "
      "distance from the first joint, the box around all positions, and for each target whether it "
      "is reachable and with which joint values.",
      args::object(
          {{"project", args::project()},
           {"file", file},
           {"site", args::text("The point that moves, such as the tip of the tool.")},
           {"body", args::text("Or a body, whose origin is used.")},
           {"joints", args::list(names, "Joints that move. Default: all from the base to it.", 1)},
           {"pose", start},
           {"targets", args::list(args::numbers("x, y, z in metres, in the world.", 3),
                                  "Positions to reach.", 1, 100)},
           {"toleranceM", args::number("How close is close enough. Default 0.001.", 1e-6)}}),
      [&sessions](const json& a) {
        EngineSession& session = sessions.resolve(a);
        const auto compiled = session.model(a.value("file", session.project().mainFile()));
        return ToolResult::data(engine::checkReach(compiled->model.get(), a));
      },
      hints::kReads});

  tools.add(ToolDef{
      "check_clearance",
      "Find the smallest distance between chosen parts, and where and when it occurs: in one pose, "
      "while joints move through ranges, or over the last run. Negative means that they overlap.",
      args::object(
          {{"project", args::project()},
           {"file", file},
           {"a", args::list(names, "Bodies, each with everything attached to it.", 1)},
           {"b", args::list(names, "The other bodies. Default: everything else.", 1)},
           {"pose", momentSchema("The pose, or that of the joints outside `ranges`.")},
           {"ranges", args::list(args::object({{"joint", args::text("A hinge or slide.")},
                                               {"from", args::number("Default: the lower limit.")},
                                               {"to", args::number("Default: the upper limit.")}},
                                              {"joint"}),
                                 "Joints to move, in every combination.", 1, 3)},
           {"steps", args::integer("Steps for each range. Default 200 for one joint, 50 for two, "
                                   "20 for more.",
                                   1, 1000)},
           {"lastRun", args::flag("Look at every recorded moment of the last run.")},
           {"minimumM", args::number("The distance that must be kept. Default 0.")}},
          {"a"}),
      [&sessions](const json& a) { return checkClearance(sessions.resolve(a), a); },
      hints::kReads});

  tools.add(ToolDef{
      "check_stability",
      "Check whether something that stands on the ground tips over: the outline of its support, "
      "how "
      "far the centre of mass is inside, the slope at which it tips and over which edge, and the "
      "push that tips it.",
      args::object(
          {{"project", args::project()},
           {"file", file},
           {"body", args::text("What stands. Default: the heaviest body with a free joint.")},
           {"pose", momentSchema("The pose in which it stands. Default: the initial pose.")},
           {"minimumTipDeg", args::number("It must stand on slopes up to this. Default 0.", 0, 90)},
           {"toleranceM",
            args::number("Shapes this close to the ground count as touching. Default 0.002.", 0,
                         0.1)}}),
      [&sessions](const json& a) { return checkStability(sessions.resolve(a), a); },
      hints::kReads});

  json runStart = engine::poseSchema("Where each run starts. Default: the initial pose, at rest.");
  runStart["properties"]["velocities"] = velocitySchema();
  tools.add(ToolDef{
      "design_sweep",
      "Try several values of attributes, simulate each variant and compare one measured number, to "
      "find a good motor, gear, spring or size. Works on copies in memory: the files do not "
      "change. "
      "At most 200 variants.",
      args::object(
          {{"project", args::project()},
           {"file", file},
           {"vary",
            args::list(args::object(
                           {{"target", args::text("The element, as for model_set, such as "
                                                  "actuator:lift or body:arm > geom#2.")},
                            {"file", args::text("Look only in this file.")},
                            {"line", args::integer("The element starts on this line.", 1)},
                            {"attribute", args::text("Such as gear.")},
                            {"values", args::list(json{{"type", json::array({"string", "number",
                                                                             "boolean", "array"})}},
                                                  "Values to try.", 1, kMostVariants)}},
                           {"target", "attribute", "values"}),
                       "What changes.", 1, 6)},
           {"combine", args::choice({"grid", "together"},
                                    "grid: every combination (default). together: the first values "
                                    "of all, then the second ones, and so on.")},
           {"measure", args::object({{"signal", args::text("As for sim_data, such as body:cup.z.")},
                                     {"of", args::choice({"last", "min", "max", "mean", "maxAbs"},
                                                         "Which number of the run. Default last.")},
                                     {"fromS", args::number("Leave out what is before.", 0)},
                                     {"toS", args::number("Leave out what is after.", 0)}},
                                    {"signal"})},
           {"goal", args::choice({"max", "min", "target"}, "What is best. Default max.")},
           {"target", args::number("With goal target: the value to come close to.")},
           {"durationS", args::number("Simulated time of each run." + mostStepsText(), 1e-6)},
           {"start", runStart},
           {"controllers", engine::controllersSchema()},
           {"controllersFile", args::text("A JSON file with controllers.")},
           {"pushes", engine::pushesSchema()},
           {"sampleHz", args::number("How often the signal is read. Default 100.", 0.001, 100000)},
           {"timestepS", args::number("Default: as in the model.", 1e-6, 1)},
           {"timeoutSeconds",
            args::number("Real time for the whole sweep. Default 300.", 0.1, 3600)}},
          {"vary", "measure", "durationS"}),
      [&sessions](const json& a) { return designSweep(sessions.resolve(a), a); }, hints::kReads});
}

}  // namespace mcp
