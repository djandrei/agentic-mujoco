// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <string>

#include "agentic/testing/ToolFixture.h"

namespace mcp {
namespace {

using ::testing::HasSubstr;

constexpr double kGravity = 9.81;
constexpr double kUpper = 0.4, kLower = 0.3;  // lengths of the arm's links

// Two links that turn about y, straight out along x, with point-like masses in
// the middle of each.
const char* const kArm = R"(<mujoco><compiler angle="degree"/><worldbody>
  <body name="upper" pos="0 0 1"><joint name="shoulder" axis="0 -1 0" range="-90 90"/>
    <geom type="sphere" size="0.001" mass="1" pos="0.2 0 0"/>
    <body name="lower" pos="0.4 0 0"><joint name="elbow" axis="0 -1 0" range="-150 150"/>
      <geom type="sphere" size="0.001" mass="0.5" pos="0.15 0 0"/>
      <site name="tip" pos="0.3 0 0"/>
    </body></body></worldbody>
  <actuator><motor name="lift" joint="shoulder" gear="10" ctrlrange="-1 1"/>
    <motor name="bend" joint="elbow" gear="5" forcerange="-1 1"/></actuator></mujoco>)";

class CheckToolsTest : public testing::ToolFixture {
 protected:
  static void expectAssumptions(const json& reply) {
    EXPECT_FALSE(reply["assumptions"].empty()) << reply.dump();
  }
};

TEST_F(CheckToolsTest, TorqueOfATwoLinkArm) {
  write("main.xml", kArm);
  const double elbow = kGravity * (0.5 * 0.15 + 0.5 * kLower);
  const double shoulder = kGravity * (1 * 0.2 + 0.5 * (kUpper + 0.15) + 0.5 * (kUpper + kLower));
  const json payload{{"massKg", 0.5}, {"site", "tip"}};
  for (const char* mode : {"pose", "anyPose"}) {
    json arguments{{"payload", payload}};
    if (std::string(mode) == "anyPose") arguments["anyPose"] = true;
    const json reply = call("check_torque", arguments);
    const auto& joints = reply["joints"];
    ASSERT_EQ(joints.size(), 2u);
    EXPECT_NEAR(joints[0]["neededNm"], shoulder, 1e-3) << mode;
    EXPECT_NEAR(joints[1]["neededNm"], elbow, 1e-3) << mode;
    EXPECT_EQ(joints[0]["availableNm"], json({-10, 10}));
    EXPECT_EQ(joints[1]["availableNm"], json({-5, 5}));
    EXPECT_NEAR(joints[0]["marginFactor"], 10 / shoulder, 1e-3);
    EXPECT_FALSE(joints[0]["ok"]);  // 1.24 is less than 1.3
    EXPECT_TRUE(joints[1]["ok"]);
    EXPECT_FALSE(reply["ok"]);
    expectAssumptions(reply);
  }
  // the worst pose is found from a harmless one as well
  const json up = call("check_torque", {{"pose", {{"joints", {{"shoulder", mjPI / 2}}}}}});
  EXPECT_NEAR(up["joints"][0]["neededNm"], 0, 1e-9);
  EXPECT_TRUE(up["ok"]);
}

TEST_F(CheckToolsTest, TorqueOfAMotion) {
  // turning about the vertical takes only inertia and friction
  write("main.xml", R"(<mujoco><worldbody><body name="b">
    <joint name="turn" axis="0 0 1" frictionloss="0.1"/>
    <inertial pos="0 0 0" mass="1" diaginertia="0.02 0.02 0.02"/></body></worldbody></mujoco>)");
  const json motion = json::array({{{"joint", "turn"}, {"times", {0, 0.5}}, {"values", {0, 1.0}}}});
  const json joint = call("check_torque", {{"motion", motion}})["joints"][0];
  const double acceleration = 10 / std::sqrt(3.0) * 1.0 / 0.25;  // of a minimum jerk motion
  EXPECT_NEAR(joint["neededNm"], 0.02 * acceleration + 0.1, 1e-4);
  EXPECT_NEAR(joint["maxSpeedRadPerS"], 1.875 / 0.5, 1e-4);
  EXPECT_THAT(joint["note"].get<std::string>(), HasSubstr("No actuator"));
  EXPECT_THAT(failure("check_torque", {{"motion", motion}, {"anyPose", true}}),
              HasSubstr("either"));
}

TEST_F(CheckToolsTest, ReachOfATwoLinkArm) {
  write("main.xml", kArm);
  const double nearest = std::sqrt(kUpper * kUpper + kLower * kLower +
                                   2 * kUpper * kLower * std::cos(150 * mjPI / 180));
  const json targets = json::array({{0.3, 0, 1.3}, {0.71, 0, 1}, {0.3, 0.1, 1}});
  const json reply = call("check_reach", {{"site", "tip"}, {"targets", targets}});
  EXPECT_NEAR(reply["farthestM"], kUpper + kLower, 1e-6);
  EXPECT_NEAR(reply["nearestM"], nearest, 1e-6);
  EXPECT_NEAR(reply["bounds"]["maxM"][2], 1 + kUpper + kLower, 1e-6);
  EXPECT_FALSE(reply["ok"]);
  EXPECT_TRUE(reply["targets"][0]["reachable"]);
  EXPECT_FALSE(reply["targets"][1]["reachable"]);
  EXPECT_NEAR(reply["targets"][1]["missedByM"], 0.01, 1e-5);
  EXPECT_NEAR(reply["targets"][2]["missedByM"], 0.1, 1e-5);  // out of its plane
  expectAssumptions(reply);
  // the joint values given do lead there
  const json& q = reply["targets"][0]["joints"];
  const double a = q["shoulder"], b = a + q["elbow"].get<double>();
  EXPECT_NEAR(kUpper * std::cos(a) + kLower * std::cos(b), 0.3, 1e-3);
  EXPECT_NEAR(kUpper * std::sin(a) + kLower * std::sin(b), 0.3, 1e-3);
}

TEST_F(CheckToolsTest, Clearance) {
  write("main.xml", R"(<mujoco><option gravity="0 0 0"/><worldbody>
    <geom name="wall" type="box" size="0.1 1 1" pos="1 0 0"/>
    <body name="cart"><joint name="x" type="slide" axis="1 0 0" range="0 0.75"/>
      <geom name="block" type="box" size="0.1 0.1 0.1"/></body></worldbody></mujoco>)");
  const json still = call("check_clearance", {{"a", {"cart"}}});
  EXPECT_NEAR(still["distanceM"], 0.8, 1e-6);
  EXPECT_TRUE(still["ok"]);
  const json range =
      call("check_clearance", {{"a", {"cart"}}, {"ranges", {{{"joint", "x"}}}}, {"minimumM", 0.1}});
  EXPECT_NEAR(range["distanceM"], 0.05, 1e-6);
  EXPECT_NEAR(range["at"]["joints"]["x"], 0.75, 1e-9);
  EXPECT_FALSE(range["ok"]);
  const json inside =
      call("check_clearance", {{"a", {"cart"}}, {"ranges", {{{"joint", "x"}, {"to", 0.9}}}}});
  EXPECT_NEAR(inside["distanceM"], -0.1, 1e-4);
  EXPECT_THAT(failure("check_clearance", {{"a", {"cart"}}, {"lastRun", true}}),
              HasSubstr("sim_run"));
  call("sim_run", {{"durationS", 1}, {"start", {{"velocities", {{"x", 0.5}}}}}});
  const json run = call("check_clearance", {{"a", {"cart"}}, {"lastRun", true}});
  EXPECT_NEAR(run["distanceM"], 0.3, 1e-6);
  EXPECT_NEAR(run["at"]["timeS"], 1, 1e-6);
  expectAssumptions(run);
  // the run has its own model; the refusal says what to send instead
  EXPECT_THAT(
      failure("check_clearance", {{"a", {"cart"}}, {"lastRun", true}, {"file", "main.xml"}}),
      HasSubstr("send only `a`, `b`, `minimumM` and `lastRun`"));
}

TEST_F(CheckToolsTest, BoxTipsWhereGeometrySays) {
  const auto box = [](double slope) {
    return R"(<mujoco><compiler angle="degree"/><option cone="elliptic" impratio="100"/><worldbody>
      <body euler="0 )" +
           std::to_string(slope) + R"( 0"><geom type="plane" size="5 5 1" friction="2"/>
      </body><body name="box" euler="0 )" +
           std::to_string(slope) + R"( 0" pos=")" +
           std::to_string(0.3 * std::sin(slope * mjPI / 180)) + " 0 " +
           std::to_string(0.3 * std::cos(slope * mjPI / 180)) + R"("><freejoint/>
      <geom type="box" size="0.1 0.2 0.3" mass="2" friction="2"/></body></worldbody></mujoco>)";
  };
  const double tips = std::atan(0.1 / 0.3) * 180 / mjPI;
  write("main.xml", box(0));
  const json flat = call("check_stability");
  EXPECT_TRUE(flat["stable"]);
  EXPECT_NEAR(flat["tipsAtDeg"], tips, 0.01);
  EXPECT_NEAR(flat["supportAreaM2"], 0.2 * 0.4, 1e-6);
  EXPECT_NEAR(flat["comInsideByM"], 0.1, 1e-6);
  EXPECT_NEAR(flat["pushAtComToTipN"], 2 * kGravity * 0.1 / 0.3, 0.01);
  EXPECT_FALSE(call("check_stability", {{"minimumTipDeg", 20}})["ok"]);
  expectAssumptions(flat);
  // and the simulation agrees
  for (const double off : {-1.0, 1.0}) {
    write("main.xml", box(tips + off));
    EXPECT_EQ(call("check_stability")["stable"], off < 0);
    call("sim_run", {{"durationS", 5}});
    const json tilt = call("sim_data", {{"signals", {"body:box.tilt"}}});
    const double turned = tilt["signals"][0]["max"].get<double>();
    if (off < 0) {
      EXPECT_LT(turned, (tips + 1) * mjPI / 180) << tilt.dump();
    } else {
      EXPECT_GT(turned, 60 * mjPI / 180) << tilt.dump();
    }
  }
}

TEST_F(CheckToolsTest, SweepFindsTheBestGear) {
  // a motor whose rotor has inertia r accelerates a load j fastest with the
  // gear sqrt(j / r): here sqrt(0.04 / 0.0001) = 20
  const std::string text = R"(<mujoco><option gravity="0 0 0"/><worldbody><body name="load">
    <joint name="turn" axis="0 0 1" armature="0.0001"/>
    <inertial pos="0 0 0" mass="1" diaginertia="0.04 0.04 0.04"/></body></worldbody>
    <actuator><motor name="m" joint="turn" gear="1"/></actuator></mujoco>)";
  write("main.xml", text);
  json gears = json::array(), inertias = json::array();
  for (int gear : {5, 10, 15, 20, 25, 30, 40}) {
    gears.push_back(gear);
    inertias.push_back(0.0001 * gear * gear);
  }
  json arguments{{"vary",
                  {{{"target", "actuator:m"}, {"attribute", "gear"}, {"values", gears}},
                   {{"target", "joint:turn"}, {"attribute", "armature"}, {"values", inertias}}}},
                 {"combine", "together"},
                 {"measure", {{"signal", "joint:turn.velocity"}}},
                 {"durationS", 0.1},
                 {"controllers", {{{"type", "constant"}, {"actuator", "m"}, {"value", 1}}}}};
  const json reply = call("design_sweep", arguments);
  EXPECT_EQ(reply["best"]["values"][0], 20) << reply.dump(1);
  EXPECT_NEAR(reply["best"]["result"], 0.1 * 20 / 0.08, 1e-3);
  EXPECT_EQ(reply["variants"].size(), 7u);
  EXPECT_FALSE(reply.contains("note"));
  expectAssumptions(reply);
  EXPECT_EQ(session().files().read("main.xml").content, text);
  EXPECT_THAT(failure("sim_state"), HasSubstr("sim_run"));  // the last run is not touched

  // a grid, with variants that do not compile
  arguments["combine"] = "grid";
  arguments["vary"][1]["values"] = {0.01, -1};
  const json grid = call("design_sweep", arguments);
  EXPECT_EQ(grid["variants"].size(), 14u);
  EXPECT_TRUE(grid["variants"][13].contains("error")) << grid.dump(1);
  EXPECT_THAT(grid["note"].get<std::string>(), HasSubstr("at the end"));

  arguments["vary"][1]["target"] = "joint:none";
  EXPECT_THAT(failure("design_sweep", arguments), HasSubstr("none"));
}

}  // namespace
}  // namespace mcp
