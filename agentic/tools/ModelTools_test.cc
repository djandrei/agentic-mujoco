// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <set>
#include <string>

#include "agentic/testing/ToolFixture.h"

namespace mcp {
namespace {

using ::testing::HasSubstr;
using ModelTools = testing::ToolFixture;

// An arm of one capsule-free link, so that every number is easy to work out:
// a 2 kg box, 0.4 x 0.1 x 0.1 m, hanging out from a hinge at its end.
constexpr const char* kArm = R"(<mujoco>
  <compiler angle="degree"/>
  <default><joint damping="0.5"/></default>
  <worldbody>
    <geom name="floor" type="plane" size="1 1 0.1" pos="0 0 -1"/>
    <body name="arm">
      <joint name="shoulder" axis="0 1 0" range="-90 90"/>
      <geom name="link" type="box" size="0.2 0.05 0.05" pos="0.2 0 0" mass="2"/>
    </body>
  </worldbody>
  <actuator><motor name="m" joint="shoulder" ctrlrange="-5 5"/></actuator>
  <keyframe><key name="down" qpos="1.5707963"/></keyframe>
</mujoco>)";

std::set<std::string> codes(const json& check) {
  std::set<std::string> found;
  for (const auto& warning : check["warnings"]) found.insert(warning.value("code", ""));
  return found;
}

TEST_F(ModelTools, CheckReportsCountsAndAWeakMotor) {
  write("main.xml", kArm);
  json check = call("model_check");
  EXPECT_TRUE(check["ok"].get<bool>());
  EXPECT_EQ(check["counts"]["bodies"], 1);
  EXPECT_EQ(check["totalMassKg"], 2);
  // 2 kg x 9.81 x 0.2 m = 3.92 N m: strong enough
  EXPECT_EQ(codes(check), std::set<std::string>{});
  std::string weak = kArm;
  weak.replace(weak.find("-5 5"), 4, "-3 3");
  write("main.xml", weak);
  check = call("model_check");
  ASSERT_EQ(codes(check), std::set<std::string>{"motor-too-weak"});
  EXPECT_THAT(check["warnings"][0]["text"].get<std::string>(),
              HasSubstr("takes 3.92 N m at 0 rad"));
  EXPECT_EQ(check["warnings"][0]["line"], 11);
  EXPECT_EQ(call("model_check", {{"ignore", {"motor-too-weak"}}})["warnings"].size(), 0u);
}

TEST_F(ModelTools, CheckWarnsAboutLikelyMistakes) {
  std::string part = "v 0 0 0\nv 50 0 0\nv 0 20 0\nv 0 0 20\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n";
  write("part.obj", part);
  write("main.xml", R"(<mujoco>
  <asset><mesh name="part" file="part.obj"/></asset>
  <worldbody>
    <geom name="table" type="box" size="1 1 0.1"/>
    <geom type="mesh" mesh="part" pos="0 0 100"/>
    <body name="cube" pos="0 0 0.14"><freejoint/><geom name="c" type="box" size=".05 .05 .05"/></body>
    <body name="crumb" pos="3 0 0"><freejoint/><geom size="0.001"/></body>
    <body name="rail" pos="5 0 0"><joint name="s" type="slide"/><geom size="0.1"/></body>
    <body name="odd" pos="7 0 0"><freejoint/><geom size="0.1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="5 5 5"/></body>
  </worldbody>
  <actuator><motor joint="s"/></actuator>
</mujoco>)");
  const json check = call("model_check");
  EXPECT_EQ(codes(check),
            (std::set<std::string>{"mass-implausible", "inertia-implausible", "overlap-at-start",
                                   "joint-no-limit", "joint-no-damping", "mesh-units"}))
      << check.dump(1);
}

// Keyframes are in radians even where the rest of the file is in degrees.
TEST_F(ModelTools, CheckWarnsAboutKeyframesInDegrees) {
  const auto model = [](const std::string& angle, const std::string& range,
                        const std::string& qpos) {
    return "<mujoco>\n<compiler angle='" + angle + "'/>\n<worldbody><body>" +
           "<joint name='slide' type='slide' range='0 50'/>" + "<joint name='swing' axis='0 1 0' " +
           range + "/>" +
           "<geom size='0.1'/></body></worldbody>\n<keyframe>\n<key name='release' " + "qpos='" +
           qpos + "'/></keyframe></mujoco>";
  };
  write("main.xml", model("degree", "", "0 10"));
  const json check = call("model_check");
  ASSERT_EQ(codes(check), std::set<std::string>{"keyframe-degrees"}) << check.dump(1);
  EXPECT_EQ(check["warnings"][0]["line"], 5);
  const std::string text = check["warnings"][0]["text"];
  EXPECT_THAT(text, HasSubstr("release"));
  EXPECT_THAT(text, HasSubstr("swing"));
  EXPECT_THAT(text, HasSubstr("10 degrees are 0.175 rad"));
  EXPECT_EQ(call("model_check", {{"ignore", {"keyframe-degrees"}}})["warnings"].size(), 0u);

  // within one turn, but beyond the limits
  write("main.xml", model("degree", "range='-90 90'", "0 5"));
  EXPECT_EQ(codes(call("model_check")), std::set<std::string>{"keyframe-degrees"});
  // rounded values at a limit, slides, and files in radians are fine
  write("main.xml", model("degree", "range='-90 90'", "40 1.5708"));
  EXPECT_EQ(codes(call("model_check")), std::set<std::string>{});
  write("main.xml", model("radian", "", "0 10"));
  EXPECT_EQ(codes(call("model_check")), std::set<std::string>{});
}

TEST_F(ModelTools, CheckReportsErrorsAndRecordsThem) {
  write("main.xml", "<mujoco>\n<worldbody>\n<geom sise='1'/></worldbody></mujoco>");
  const auto before = call("log_get")["lastSeq"];
  const json check = call("model_check");
  EXPECT_FALSE(check["ok"].get<bool>());
  ASSERT_EQ(check["errors"].size(), 1u);
  EXPECT_EQ(check["errors"][0]["line"], 3);
  EXPECT_EQ(call("log_get", {{"since", before}})["messages"][0]["severity"], "error");
  EXPECT_THAT(failure("model_tree"), HasSubstr("does not compile"));
  EXPECT_THAT(failure("model_check", {{"file", "other.xml"}}), HasSubstr("does not exist"));
}

TEST_F(ModelTools, AFatalEngineErrorEndsOnlyTheCall) {
#ifdef __SANITIZE_ADDRESS__
  // In such builds only, MuJoCo's compiler reports the open stack frame while it
  // cleans up after this error, and so starts over without end.
  GTEST_SKIP() << "not possible with AddressSanitizer; EngineGuard_test covers the guard";
#endif
  std::string boxes;
  for (int i = 0; i < 30; ++i) {
    boxes += "<body pos='0 0 " + std::to_string(i * 0.09) +
             "'><freejoint/><geom type='box' size='.05 .05 .05'/></body>";
  }
  write("main.xml", "<mujoco><size memory='10K'/><worldbody>" + boxes + "</worldbody></mujoco>");
  const json check = call("model_check");
  EXPECT_FALSE(check["ok"].get<bool>());
  EXPECT_THAT(check["errors"][0]["text"].get<std::string>(), HasSubstr("stack overflow"));
  EXPECT_THAT(failure("geometry_info"), HasSubstr("stack overflow"));
  write("main.xml", kArm);
  EXPECT_TRUE(call("model_check")["ok"].get<bool>());
}

TEST_F(ModelTools, TreeAndElementShowCompiledValues) {
  write("main.xml", kArm);
  const json tree = call("model_tree");
  ASSERT_EQ(tree["bodies"].size(), 2u);
  EXPECT_EQ(tree["bodies"][1]["joints"][0]["name"], "shoulder");
  EXPECT_EQ(tree["bodies"][1]["source"], "main.xml:6");
  EXPECT_EQ(tree["actuators"][0]["target"], "shoulder");
  EXPECT_EQ(call("model_tree", {{"maxBodies", 1}})["bodiesLeftOut"], 1);

  const json joint = call("model_element", {{"type", "joint"}, {"name", "shoulder"}});
  EXPECT_NEAR(joint["properties"]["rangeRad"][1].get<double>(), M_PI / 2, 1e-5);
  EXPECT_EQ(joint["properties"]["damping"], 0.5);  // from the default class
  EXPECT_EQ(joint["source"], "main.xml:7");
  EXPECT_EQ(call("model_element", {{"type", "joint"}, {"name", "#0"}})["name"], "shoulder");
  EXPECT_THAT(failure("model_element", {{"type", "joint"}, {"name", "elbow"}}),
              HasSubstr("There are: shoulder"));
}

TEST_F(ModelTools, EveryKindOfElementCanBeShown) {
  write("main.xml", R"(<mujoco>
  <asset><material name="material" rgba="1 0 0 1"/>
    <mesh name="mesh" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset>
  <worldbody><light name="light"/><camera name="camera"/><site name="site"/>
    <body name="body"><joint name="joint"/><geom name="geom" type="mesh" mesh="mesh"/></body>
  </worldbody>
  <tendon><fixed name="tendon"><joint joint="joint" coef="1"/></fixed></tendon>
  <equality><joint name="equality" joint1="joint"/></equality>
  <actuator><motor name="actuator" tendon="tendon"/></actuator>
  <sensor><jointpos name="sensor" joint="joint"/></sensor>
  <keyframe><key name="keyframe"/></keyframe>
</mujoco>)");
  const json types = tools.find("model_element")->inputSchema["properties"]["type"]["enum"];
  for (const std::string type : types) {
    const json element = call("model_element", {{"type", type}, {"name", type}});
    EXPECT_TRUE(element["properties"].is_object()) << type;
    EXPECT_THAT(element.value("source", ""), HasSubstr("main.xml:")) << type;
  }
}

TEST_F(ModelTools, GeometryIsMeasuredInAPose) {
  write("main.xml", kArm);
  json info = call("geometry_info", {{"body", "arm"}});
  EXPECT_EQ(info["massKg"], 2);
  EXPECT_EQ(info["comM"], json::array({0.2, 0, 0}));
  EXPECT_EQ(info["bounds"]["sizeM"], json::array({0.4, 0.1, 0.1}));
  // m/12 (b2 + c2) and m/12 (a2 + c2)
  EXPECT_NEAR(info["inertiaAboutComKgM2"][0][0].get<double>(), 2.0 / 12 * 0.02, 1e-7);
  EXPECT_NEAR(info["inertiaAboutComKgM2"][1][1].get<double>(), 2.0 / 12 * 0.17, 1e-7);

  for (const json& pose : {json{{"key", "down"}}, json{{"joints", {{"shoulder", M_PI / 2}}}}}) {
    info = call("geometry_info", {{"pose", pose}});
    EXPECT_NEAR(info["comM"][2].get<double>(), -0.2, 1e-6);
    EXPECT_NEAR(info["bounds"]["sizeM"][2].get<double>(), 0.4, 1e-6);
  }
  EXPECT_THAT(failure("geometry_info", {{"pose", {{"joints", {{"shoulder", {1, 2}}}}}}}),
              HasSubstr("takes 1 number"));
}

TEST_F(ModelTools, BoundsOfEveryShapeAreExact) {
  write("main.xml", R"(<mujoco><worldbody>
    <geom name="sphere" size="1"/>
    <geom name="capsule" type="capsule" size="0.5 1" euler="0 90 0"/>
    <geom name="cylinder" type="cylinder" size="0.5 1" euler="0 90 0"/>
    <geom name="ellipsoid" type="ellipsoid" size="1 2 3" euler="90 0 0"/>
    <body name="b"><geom type="box" size="1 1 1" euler="0 0 45"/></body>
  </worldbody></mujoco>)");
  // the largest of each: ellipsoid turned to 1 x 3 x 2, capsule 1.5 along x
  EXPECT_EQ(call("geometry_info")["bounds"]["maxM"], json::array({1.5, 3, 2}));
  EXPECT_NEAR(call("geometry_info", {{"body", "b"}})["bounds"]["maxM"][0].get<double>(),
              std::sqrt(2), 1e-5);
}

}  // namespace
}  // namespace mcp
