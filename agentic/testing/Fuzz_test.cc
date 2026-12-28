// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "agentic/engine/XmlSource.h"
#include "agentic/protocol/JsonRpc.h"
#include "agentic/testing/ToolFixture.h"

// Damaged and random input must give an error, never a crash. Most useful in a
// build with sanitizers. Each test runs for a second, or for
// AGENTIC_FUZZ_SECONDS, from AGENTIC_FUZZ_SEED. The input being tried is kept in
// agentic-fuzz-NAME in the folder for temporary files, to look at after a crash.
namespace mcp {
namespace {

double number(const char* variable, double otherwise) {
  const char* value = std::getenv(variable);
  return value ? std::atof(value) : otherwise;
}

class Random {
 public:
  explicit Random(unsigned seed) : engine_(seed) {}
  int below(int n) { return static_cast<int>(engine_() % static_cast<unsigned>(n)); }
  bool oneIn(int n) { return below(n) == 0; }
  template <typename List>
  auto pick(const List& list) {
    return list[static_cast<size_t>(below(static_cast<int>(list.size())))];
  }

 private:
  std::mt19937 engine_;
};

// A few random changes, some with pieces that mean something.
std::string damaged(Random& random, std::string text, const std::vector<std::string>& pieces) {
  for (int changes = 1 + random.below(4); changes > 0; --changes) {
    const size_t at = static_cast<size_t>(random.below(static_cast<int>(text.size()) + 1));
    const size_t length = std::min(text.size() - at, static_cast<size_t>(1 + random.below(20)));
    switch (random.below(6)) {
      case 0:
        if (at < text.size()) text[at] = static_cast<char>(random.below(256));
        break;
      case 1:
        text.erase(at, length);
        break;
      case 2:
        text.insert(at, text.substr(at, length));
        break;
      case 3:
        text.resize(at);
        break;
      default:
        text.replace(at, random.oneIn(2) ? length : 0, random.pick(pieces));
    }
    if (text.empty()) break;
  }
  return text;
}

const std::vector<std::string> kPieces{"\"",      "'",          "<",
                                       ">",       "/>",         "</",
                                       "<!--",    "-->",        "<![CDATA[",
                                       "]]>",     "<?",         "&",
                                       "&lt;",    "{",          "}",
                                       "[",       "]",          ",",
                                       ":",       "null",       "0",
                                       "-1",      "1e308",      "nan",
                                       "inf",     "99999999",   "-0",
                                       "\\u0000", "\n",         "\xff",
                                       "=",       "name=\"a\"", "<body>",
                                       "</body>", "<geom/>",    "<joint/>",
                                       "\"\"",    "true",       "1 2 3 4 5 6 7"};

const char* const kModel = R"(<mujoco model="m">
  <compiler angle="radian"/><option timestep="0.002"/>
  <default><default class="c"><geom rgba="1 0 0 1"/></default></default>
  <asset><mesh name="t" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset>
  <worldbody><light pos="0 0 3"/><geom name="floor" type="plane" size="1 1 1"/>
    <body name="a" pos="0 0 1"><joint name="j" axis="0 1 0" range="-1 1" damping="1"/>
      <geom name="g" type="capsule" fromto="0 0 0 .2 0 0" size=".02" class="c"/>
      <site name="s" pos=".2 0 0"/><body name="b" pos=".2 0 0"><freejoint/></body>
      <body name="d" pos=".2 0 .1"><joint name="k" type="slide" range="0 .1"/><geom type="mesh" mesh="t"/></body>
    </body><body name="f" pos="0 .5 .1"><freejoint name="r"/><geom type="box" size=".1 .1 .1"/></body>
  </worldbody>
  <tendon><fixed name="t"><joint joint="j" coef="1"/></fixed></tendon>
  <equality><joint joint1="j" joint2="k" active="false"/></equality>
  <actuator><motor name="m" joint="j" gear="2" ctrlrange="-1 1"/><position name="p" joint="k" kp="10"/></actuator>
  <sensor><touch name="touch" site="s"/><framepos name="fp" objtype="site" objname="s"/></sensor>
  <keyframe><key name="start" time="0"/></keyframe></mujoco>)";

class FuzzTest : public testing::ToolFixture {
 protected:
  FuzzTest() {
    std::string model = kModel;
    // a freejoint is allowed at the top only
    const std::string wrong = R"(<body name="b" pos=".2 0 0"><freejoint/></body>)";
    model.erase(model.find(wrong), wrong.size());
    good_ = model;
  }

  // Runs `step` on new input until the time is over.
  void repeat(const std::string& name, const std::function<std::string(Random&)>& make,
              const std::function<void(const std::string&)>& step) {
    const auto last = std::filesystem::temp_directory_path() / ("agentic-fuzz-" + name);
    const auto end = std::chrono::steady_clock::now() +
                     std::chrono::duration<double>(number("AGENTIC_FUZZ_SECONDS", 1));
    const auto seed = static_cast<unsigned>(number("AGENTIC_FUZZ_SEED", 1));
    unsigned count = 0;
    for (; std::chrono::steady_clock::now() < end; ++count) {
      Random random(seed + count);
      const std::string input = make(random);
      std::ofstream(last, std::ios::binary) << input;
      try {
        step(input);
      } catch (const std::exception& error) {
        ADD_FAILURE() << error.what();
      }
      if (HasFailure()) {
        ADD_FAILURE() << "seed " << seed + count << ", input kept in " << last;
        return;
      }
    }
    std::filesystem::remove(last);
    RecordProperty("inputs", static_cast<int>(count));
    std::cout << name << ": " << count << " inputs\n";
  }

  // A call whose reply must be well formed, whether it fails or not.
  void tryCall(const std::string& name, const json& arguments) {
    const auto reply =
        server->handleMessage(json{{"jsonrpc", "2.0"},
                                   {"id", 7},
                                   {"method", "tools/call"},
                                   {"params", {{"name", name}, {"arguments", arguments}}}});
    ASSERT_TRUE(reply);
    ASSERT_TRUE(reply->contains("result") || reply->contains("error")) << reply->dump();
    // a reply that is not valid UTF-8 could not be sent
    ASSERT_NO_THROW(static_cast<void>(jsonrpc::serialize(*reply)));
  }

  std::string good_;
};

// A value that fits a schema, or sometimes does not.
json valueFor(Random& random, const json& schema, int depth = 0) {
  static const std::vector<std::string> kTexts{"",
                                               "a",
                                               "b",
                                               "g",
                                               "j",
                                               "k",
                                               "m",
                                               "p",
                                               "s",
                                               "r",
                                               "f",
                                               "floor",
                                               "start",
                                               "main.xml",
                                               "none",
                                               "../x",
                                               "joint",
                                               "geom",
                                               "touch",
                                               "world",
                                               "joint:j",
                                               "body:a > geom",
                                               "joint:j.position",
                                               "body:f.z",
                                               "sensor:touch",
                                               "actuator:m",
                                               "x.json",
                                               "x.csv",
                                               "\xc3\xa9",
                                               "contacts.count"};
  static const std::vector<double> kNumbers{0,   1,      -1,  0.5,   2,     3,   0.01, 1e-9,
                                            1e9, -1e300, 100, 0.002, 1e300, 0.1, 7,    50};
  if (random.oneIn(40)) return json::array({nullptr, 1, "x"})[static_cast<size_t>(random.below(3))];
  if (schema.contains("enum")) return random.pick(schema["enum"]);
  json type = schema.value("type", json("string"));
  if (type.is_array()) type = random.pick(type);
  if (type == "string") return random.pick(kTexts);
  if (type == "boolean") return random.oneIn(2);
  if (type == "null") return nullptr;
  if (type == "integer" || type == "number") {
    double value = random.pick(kNumbers);
    // mostly within the limits, or every call would be refused
    if (!random.oneIn(10)) {
      value = std::max(value, schema.value("minimum", value));
      value = std::min(value, schema.value("maximum", value));
    }
    return type == "integer" && std::abs(value) < 1e9 ? json(static_cast<int>(value)) : json(value);
  }
  if (type == "array") {
    json list = json::array();
    const int low = schema.value("minItems", 0);
    const int high = std::min(low + 3, schema.value("maxItems", low + 3));
    const json items = schema.value("items", json::object());
    for (int i = low + random.below(high - low + 1); i > 0 && depth < 8; --i) {
      list.push_back(valueFor(
          random,
          items.contains("type") || items.contains("enum") ? items : json{{"type", "number"}},
          depth + 1));
    }
    return list;
  }
  json object = json::object();
  const json required = schema.value("required", json::array());
  const json properties = schema.value("properties", json::object());
  for (const auto& [name, property] : properties.items()) {
    const bool needed = std::find(required.begin(), required.end(), name) != required.end();
    if (needed || random.oneIn(3)) object[name] = valueFor(random, property, depth + 1);
  }
  if (schema.contains("additionalProperties") && schema["additionalProperties"].is_object()) {
    for (int i = random.below(3); i > 0; --i) {
      object[random.pick(kTexts)] = valueFor(random, schema["additionalProperties"], depth + 1);
    }
  }
  return object;
}

json controllerFor(Random& random) {
  static const std::vector<std::string> kKinds{"constant", "table",         "sine",
                                               "position", "stateFeedback", "other"};
  static const std::vector<std::string> kKeys{
      "actuator",  "joint",       "value",     "times",
      "values",    "target",      "kp",        "kd",
      "amplitude", "frequencyHz", "offset",    "hold",
      "repeat",    "fromS",       "untilS",    "gravityCompensation",
      "actuators", "gain",        "positions", "controls",
      "phaseRad"};
  json controller{{"type", random.pick(kKinds)}};
  for (int i = random.below(7); i > 0; --i) {
    static const json kAny = json::array(
        {{{"type", "number"}}, {{"type", "string"}}, {{"type", "boolean"}}, {{"type", "array"}}});
    controller[random.pick(kKeys)] = valueFor(random, random.pick(kAny));
  }
  return controller;
}

TEST_F(FuzzTest, Protocol) {
  const std::vector<std::string> seeds{
      R"({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18"}})",
      R"({"jsonrpc":"2.0","id":"a","method":"tools/list"})",
      R"({"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"status","arguments":{}}})",
      R"([{"jsonrpc":"2.0","id":3,"method":"ping"},{"jsonrpc":"2.0","method":"notifications/x"}])",
      R"({"jsonrpc":"2.0","id":4,"method":"prompts/get","params":{"name":"design-robot","arguments":{"request":"x"}}})"};
  repeat(
      "protocol", [&](Random& random) { return damaged(random, random.pick(seeds), kPieces); },
      [&](const std::string& input) {
        const auto reply = server->handleText(input);
        if (reply) ASSERT_NO_THROW(static_cast<void>(jsonrpc::serialize(*reply)));
      });
}

TEST_F(FuzzTest, ModelFiles) {
  repeat(
      "model", [&](Random& random) { return damaged(random, good_, kPieces); },
      [&](const std::string& input) {
        // an edited text is still well-formed and says what was asked for
        try {
          const engine::XmlSource source(input);
          const engine::XmlSource edited(source.withAttribute(0, "model", "a<b\"c"));
          ASSERT_EQ(edited.elements().size(), source.elements().size());
        } catch (const engine::XmlError&) {
        }
        std::ofstream(folder.path / "main.xml", std::ios::binary) << input;
        tryCall("model_check", json::object());
        tryCall("model_set", {{"dryRun", true},
                              {"edits", {{{"target", "joint:j"}, {"set", {{"damping", 2}}}}}}});
      });
}

TEST_F(FuzzTest, Controllers) {
  write("main.xml", good_);
  repeat(
      "controllers",
      [&](Random& random) {
        json list = json::array();
        for (int i = 1 + random.below(3); i > 0; --i) list.push_back(controllerFor(random));
        return list.dump();
      },
      [&](const std::string& input) {
        tryCall("controller_check", {{"controllers", json::parse(input)}});
        tryCall("sim_run", {{"durationS", 0.05}, {"controllers", json::parse(input)}});
      });
}

TEST_F(FuzzTest, ToolArguments) {
  const json list = tools.listJson();
  repeat(
      "arguments",
      [&](Random& random) {
        json tool;
        do {
          tool = random.pick(list);
          // no network, and no other folders
        } while (tool["name"] == "library_install" || tool["name"] == "project_open");
        json arguments = valueFor(random, tool["inputSchema"]);
        if (!arguments.is_object()) arguments = json::object();
        arguments.erase("project");
        const std::string name = tool["name"].get<std::string>();
        if (arguments.contains("durationS") && arguments["durationS"].is_number()) {
          arguments["durationS"] = std::min(arguments["durationS"].get<double>(), 0.2);
        }
        if (name == "sim_run" || name == "design_sweep") arguments["timeoutSeconds"] = 0.5;
        if (name != "sim_run" && random.oneIn(8)) arguments = valueFor(random, json::object());
        return json{{"name", name}, {"arguments", arguments}}.dump();
      },
      [&](const std::string& input) {
        const json call = json::parse(input);
        write("main.xml", good_);
        // so that tools that read a run have one
        if (call["name"] != "sim_run" && !session().run()) tryCall("sim_run", {{"durationS", 0.1}});
        tryCall(call["name"].get<std::string>(), call["arguments"]);
      });
}

}  // namespace
}  // namespace mcp
