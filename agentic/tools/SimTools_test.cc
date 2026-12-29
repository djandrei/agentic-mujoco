// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <filesystem>
#include <sstream>
#include <string>
#include <vector>

#include "agentic/engine/Signals.h"
#include "agentic/testing/ToolFixture.h"
#include "agentic/view/Base64.h"
#include "agentic/view/CaptureEngine.h"

namespace mcp {
namespace {

using ::testing::HasSubstr;

constexpr double kGravity = 9.81;

// A point-like mass on a rod without mass.
std::string pendulum(double length, const std::string& more = "") {
  std::ostringstream text;
  text << R"(<mujoco><option timestep="0.001" integrator="RK4"/><worldbody>
    <body name="arm" pos="0 0 2"><joint name="hinge" axis="0 1 0"/>
      <geom name="bob" type="sphere" size="0.01" mass="1" pos="0 0 -)"
       << length << R"("/></body></worldbody>)" << more << "</mujoco>";
  return text.str();
}

class SimToolsTest : public testing::ToolFixture {};

TEST_F(SimToolsTest, PendulumPeriod) {
  const double length = 0.5;
  write("main.xml", pendulum(length));
  call("sim_run",
       {{"durationS", 10}, {"sampleHz", 1000}, {"start", {{"joints", {{"hinge", 0.05}}}}}});
  const json data = call("sim_data", {{"maxRows", 1000}, {"signals", {"joint:hinge.velocity"}}});
  // times at which it turns round from the positive side, by interpolation
  const auto& t = data["timesS"];
  const auto& v = data["signals"][0]["values"];
  std::vector<double> turns;
  for (size_t i = 2; i < v.size(); ++i) {
    const double a = v[i - 1], b = v[i];
    if (a > 0 && b <= 0) {
      turns.push_back(t[i - 1].get<double>() +
                      a / (a - b) * (t[i].get<double>() - t[i - 1].get<double>()));
    }
  }
  ASSERT_GE(turns.size(), 5u);
  const double period = (turns.back() - turns.front()) / static_cast<double>(turns.size() - 1);
  // the sphere's own inertia is part of the theory
  const double theory = 2 * mjPI * std::sqrt((length * length + 0.4 * 1e-4) / (kGravity * length));
  EXPECT_NEAR(period, theory, 0.005 * theory);

  // sim_data measures the same
  const json crossings =
      call("sim_data",
           {{"crossings", 0}, {"signals", {"joint:hinge.position"}}})["signals"][0]["crossings"];
  EXPECT_NEAR(crossings["periodS"].get<double>(), theory, 0.001 * theory);
  // released from the positive side, it first falls through zero after a quarter
  EXPECT_NEAR(crossings["fallingS"][0].get<double>(), theory / 4, 0.001 * theory);
  EXPECT_NEAR(crossings["risingS"][0].get<double>(), 3 * theory / 4, 0.001 * theory);
  EXPECT_EQ(crossings["fallingCount"], 7);  // in 10 s, with a period of 1.42 s
  EXPECT_EQ(crossings["risingCount"], 7);
}

TEST(CrossingsTest, TouchesPlateausAndLimits) {
  const auto of = [](const std::vector<double>& values, size_t most = 50) {
    engine::SignalTable table;
    for (size_t i = 0; i < values.size(); ++i) table.times.push_back(static_cast<double>(i));
    table.values.push_back(values);
    return engine::crossings(table, 0, 1, most);
  };
  // up through 1 at a quarter of the step, down at half
  json found = of({0, 4, -2});
  EXPECT_EQ(found["risingS"], json::array({0.25}));
  EXPECT_EQ(found["fallingS"], json::array({1.5}));
  EXPECT_FALSE(found.contains("periodS"));
  // the start on the value, and touching it without passing, do not count
  found = of({1, 2, 1, 2, 3});
  EXPECT_EQ(found["risingCount"], 0);
  EXPECT_EQ(found["fallingCount"], 0);
  // staying on the value counts once, from when it got there
  found = of({0, 1, 1, 2});
  EXPECT_EQ(found["risingS"], json::array({1}));
  // all are counted and used for the period, but not all listed
  found = of({0, 2, 0, 2, 0, 2, 0}, 1);
  EXPECT_EQ(found["risingCount"], 3);
  EXPECT_EQ(found["risingS"].size(), 1u);
  EXPECT_EQ(found["periodS"], 2);
}

TEST_F(SimToolsTest, BlockOnASlope) {
  // friction 0.5 holds up to atan(0.5) = 26.57 degrees
  const auto slope = [](double degrees) {
    std::ostringstream text;
    text << R"(<mujoco><option cone="elliptic" impratio="100" timestep="0.001"/><worldbody>
      <body euler="0 )"
         << degrees << R"( 0"><geom type="plane" size="5 5 0.1" friction="0.5"/></body>
      <body name="block" euler="0 )"
         << degrees << R"( 0"><freejoint/>
        <geom type="box" size="0.1 0.1 0.02" pos="0 0 0.02" mass="1" friction="0.5"/></body>
      </worldbody></mujoco>)";
    return text.str();
  };
  write("hold.xml", slope(25.5));
  write("slide.xml", slope(27.6));
  const auto moved = [&](const char* file) {
    const json run =
        call("sim_run", {{"file", file}, {"durationS", 2}, {"signals", {"body:block.x"}}});
    return std::abs(run["signals"][0]["last"].get<double>());
  };
  EXPECT_LT(moved("hold.xml"), 0.003);
  EXPECT_GT(moved("slide.xml"), 0.2);
}

TEST_F(SimToolsTest, MotorHoldsAHorizontalArm) {
  write("main.xml",
        pendulum(0.4, R"(<actuator><motor name="motor" joint="hinge" gear="10"/></actuator>)"));
  const json run =
      call("sim_run",
           {{"durationS", 3},
            {"start", {{"joints", {{"hinge", -mjPI / 2}}}}},
            {"controllers", {{{"type", "position"}, {"joint", "hinge"}, {"target", -mjPI / 2}}}}});
  const double torque = 1 * kGravity * 0.4;
  EXPECT_NEAR(run["actuators"]["motor"]["maxJointTorqueNm"].get<double>(), torque, 0.01 * torque);
  EXPECT_NEAR(run["actuators"]["motor"]["maxForce"].get<double>(), torque / 10, 0.001 * torque);
  EXPECT_TRUE(run["atRest"].get<bool>());
}

TEST_F(SimToolsTest, FourBarLoopStaysClosed) {
  write("main.xml", R"(<mujoco><option timestep="0.001"/>
    <default><geom type="capsule" size="0.01" contype="0" conaffinity="0"/></default><worldbody>
    <body name="crank"><joint name="crank" axis="0 1 0" damping="0.01"/>
      <geom fromto="0 0 0 0 0 0.1"/>
      <body name="coupler" pos="0 0 0.1"><joint name="coupler" axis="0 1 0"/>
        <geom fromto="0 0 0 0.3 0 0"/></body></body>
    <body name="rocker" pos="0.3 0 -0.1"><joint name="rocker" axis="0 1 0"/>
      <geom fromto="0 0 0 0 0 0.2"/></body></worldbody>
    <equality><connect name="loop" body1="coupler" body2="rocker" anchor="0.3 0 0"/></equality>
    <actuator><motor name="drive" joint="crank"/></actuator></mujoco>)");
  const json run =
      call("sim_run",
           {{"durationS", 5},
            {"signals", {"equality:loop.error", "joint:crank.position"}},
            {"controllers", {{{"type", "constant"}, {"actuator", "drive"}, {"value", 0.1}}}}});
  EXPECT_TRUE(run["stable"].get<bool>());
  EXPECT_GT(run["signals"][1]["max"].get<double>(), 6.3);  // it turns all the way
  EXPECT_LT(run["signals"][0]["max"].get<double>(), 0.001);
}

const char* const kCartPole = R"(<mujoco><option timestep="0.002"/><worldbody>
  <body name="cart"><joint name="slide" type="slide" axis="1 0 0"/>
    <geom type="box" size="0.1 0.05 0.03" mass="1"/>
    <body name="pole"><joint name="tilt" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 0.6" size="0.01" mass="0.2" contype="0" conaffinity="0"/>
    </body></body></worldbody>
  <actuator><motor name="push" joint="slide" gear="20" ctrlrange="-1 1"/></actuator></mujoco>)";

TEST_F(SimToolsTest, CartPoleBalances) {
  write("main.xml", kCartPole);
  const double tilt = 5 * mjPI / 180;
  json arguments{{"durationS", 5}, {"start", {{"joints", {{"tilt", tilt}}}}}};
  json run = call("sim_run", arguments);
  EXPECT_GT(run["joints"]["tilt"]["maxRad"].get<double>(), 2.0) << "falls on its own";

  const json gains = call("controller_balance", {{"savePath", "balance.json"}});
  EXPECT_TRUE(gains["unstableWithoutControl"].get<bool>());
  EXPECT_EQ(gains["savedTo"], "balance.json");
  arguments["controllersFile"] = "balance.json";
  run = call("sim_run", arguments);
  EXPECT_NEAR(run["final"]["joints"]["tilt"]["angleRad"].get<double>(), 0, 0.005);
  EXPECT_NEAR(run["final"]["joints"]["slide"]["positionM"].get<double>(), 0, 0.02);
  EXPECT_LT(run["joints"]["tilt"]["maxRad"].get<double>(), tilt + 1e-3);
  EXPECT_THAT(failure("controller_balance", {{"savePath", "balance.json"}}), HasSubstr("replace"));
}

TEST_F(SimToolsTest, TwoWheeledRobotBalancesOnTheGround) {
  write("main.xml", R"(<mujoco><option timestep="0.002"/><worldbody>
    <geom type="plane" size="5 5 0.1"/>
    <body name="chassis" pos="0 0 0.05"><freejoint/>
      <geom type="box" size="0.03 0.08 0.1" pos="0 0 0.12" mass="1"/>
      <body name="left" pos="0 0.1 0"><joint name="left" axis="0 1 0" damping="0.001"/>
        <geom type="cylinder" size="0.05 0.01" euler="90 0 0" mass="0.1"/></body>
      <body name="right" pos="0 -0.1 0"><joint name="right" axis="0 1 0" damping="0.001"/>
        <geom type="cylinder" size="0.05 0.01" euler="90 0 0" mass="0.1"/></body>
    </body></worldbody>
    <actuator><motor name="left" joint="left" ctrlrange="-1 1"/>
      <motor name="right" joint="right" ctrlrange="-1 1"/></actuator></mujoco>)");
  call("controller_balance", {{"savePath", "balance.json"}});
  json arguments{
      {"durationS", 8},
      {"signals", {"body:chassis.tilt", "body:chassis.speed"}},
      {"pushes", {{{"body", "chassis"}, {"forceN", {3, 0, 0}}, {"atS", 1}, {"durationS", 0.1}}}}};
  json run = call("sim_run", arguments);
  EXPECT_GT(run["signals"][0]["max"].get<double>(), 1) << "falls on its own";
  arguments["controllersFile"] = "balance.json";
  run = call("sim_run", arguments);
  EXPECT_LT(run["signals"][0]["max"].get<double>(), 0.4) << run.dump(1);
  EXPECT_LT(run["signals"][0]["last"].get<double>(), 0.02) << run.dump(1);
}

TEST_F(SimToolsTest, BalanceRefusesWhatCannotWork) {
  write("main.xml", kCartPole);
  // tilted is not an equilibrium
  EXPECT_THAT(failure("controller_balance", {{"pose", {{"joints", {{"tilt", 0.3}}}}}}),
              HasSubstr("not an equilibrium"));
  // a second pole that no motor influences
  write("two.xml", R"(<mujoco><worldbody>
    <body><joint name="a" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0 0 0.5" size="0.01"/></body>
    <body pos="1 0 0"><joint name="b" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0 0 0.5" size="0.01"/></body>
    </worldbody><actuator><motor joint="a"/></actuator></mujoco>)");
  EXPECT_THAT(failure("controller_balance", {{"file", "two.xml"}}), HasSubstr("cannot keep"));
}

TEST_F(SimToolsTest, UnstableRunStopsAndExplains) {
  write("main.xml", pendulum(0.5, R"(<actuator><motor name="motor" joint="hinge"/></actuator>)"));
  const json run = call(
      "sim_run",
      {{"durationS", 10},
       {"timestepS", 0.02},
       {"start", {{"joints", {{"hinge", 0.5}}}}},
       {"controllers",
        {{{"type", "position"}, {"joint", "hinge"}, {"target", 0}, {"kp", 1e6}, {"kd", 1e6}}}}});
  ASSERT_FALSE(run["stable"].get<bool>()) << run.dump(1);
  EXPECT_EQ(run["endedBy"], "unstable");
  EXPECT_EQ(run["instability"]["where"], "joint 'hinge'");
  EXPECT_FALSE(run["instability"]["likelyCauses"].empty());
  EXPECT_FALSE(run["notes"].empty());
  EXPECT_GE(run["samples"].get<int>(), 1);
  EXPECT_NEAR(call("sim_state", {{"timeS", 0}})["joints"]["hinge"]["angleRad"].get<double>(), 0.5,
              1e-9);
}

TEST_F(SimToolsTest, BadControlAtTheStart) {
  write("main.xml", kCartPole);
  const json run =
      call("sim_run",
           {{"durationS", 1},
            {"controllers", {{{"type", "constant"}, {"actuator", "push"}, {"value", 1e12}}}}});
  EXPECT_EQ(run["endedBy"], "unstable");
  EXPECT_EQ(run["instability"]["where"], "joint 'slide'");
  EXPECT_EQ(call("sim_state")["timeS"], 0);
}

TEST_F(SimToolsTest, SameRunTwiceIsIdentical) {
  write("main.xml", kCartPole);
  const json arguments{
      {"durationS", 2},
      {"start", {{"joints", {{"tilt", 0.1}}}}},
      {"controllers",
       {{{"type", "sine"}, {"actuator", "push"}, {"amplitude", 0.5}, {"frequencyHz", 1}}}}};
  call("sim_run", arguments);
  const auto first = session().run();
  call("sim_run", arguments);
  EXPECT_EQ(first->states, session().run()->states);
}

TEST_F(SimToolsTest, ContinuesFromTheLastRun) {
  write("main.xml", pendulum(0.5));
  EXPECT_THAT(failure("sim_run", {{"durationS", 1}, {"start", {{"last", true}}}}),
              HasSubstr("sim_run first"));
  const json start{{"joints", {{"hinge", 0.5}}}};
  const auto angle = [](const json& run) {
    return run["final"]["joints"]["hinge"]["angleRad"].get<double>();
  };
  const double whole = angle(call("sim_run", {{"durationS", 2}, {"start", start}}));
  call("sim_run", {{"durationS", 1}, {"start", start}});
  EXPECT_NEAR(angle(call("sim_run", {{"durationS", 1}, {"start", {{"last", true}}}})), whole, 1e-6);
}

TEST_F(SimToolsTest, PushesAndSignals) {
  write("main.xml", R"(<mujoco><option gravity="0 0 0"/><worldbody>
    <body name="puck"><freejoint/><geom type="sphere" size="0.05" mass="2"/></body></worldbody></mujoco>)");
  const json run = call(
      "sim_run",
      {{"durationS", 1},
       {"signals", {"body:puck.speed", "energy.kinetic"}},
       {"pushes", {{{"body", "puck"}, {"forceN", {4, 0, 0}}, {"atS", 0.1}, {"durationS", 0.5}}}}});
  EXPECT_NEAR(run["signals"][0]["last"].get<double>(), 4 * 0.5 / 2, 0.01);
  EXPECT_NEAR(run["signals"][1]["last"].get<double>(), 1, 0.02);
  EXPECT_THAT(failure("sim_data", {{"signals", {"joint:none"}}}), HasSubstr("none"));
  EXPECT_THAT(failure("sim_data", {{"signals", {"weight"}}}), HasSubstr("KIND:NAME.FIELD"));
  call("sim_data", {{"signals", {"body:puck.x"}}, {"csvPath", "out/run.csv"}});
  const std::string csv = session().files().read("out/run.csv").content;
  EXPECT_TRUE(csv.starts_with("time_s,body:puck.x [m]\n0,0\n")) << csv.substr(0, 60);
}

TEST_F(SimToolsTest, StopsAtTheTimeLimit) {
  write("main.xml", pendulum(0.5));
  const json run = call("sim_run", {{"durationS", 15000}, {"timeoutSeconds", 0.2}});
  EXPECT_EQ(run["endedBy"], "timeout");
  EXPECT_GT(run["simulatedS"].get<double>(), 0);
  ASSERT_TRUE(run.contains("notes")) << run.dump(1);
  const std::string note = run["notes"].back();
  EXPECT_THAT(note, HasSubstr("timeoutSeconds (0.2)"));
  EXPECT_THAT(note, HasSubstr("of 15000.0 s"));
  EXPECT_THAT(note, HasSubstr("3600"));
  EXPECT_THAT(note, HasSubstr("last: true"));
  EXPECT_FALSE(call("sim_run", {{"durationS", 0.1}}).contains("notes"));
  EXPECT_THAT(failure("sim_run", {{"durationS", 100000}, {"timestepS", 0.00001}}),
              HasSubstr("Shorten"));
}

TEST_F(SimToolsTest, ControllerProblemsAreNamed) {
  write("main.xml", kCartPole);
  const auto check = [&](const json& controller) {
    return failure("controller_check", {{"controllers", json::array({controller})}});
  };
  EXPECT_THAT(check({{"type", "magic"}}), HasSubstr("stateFeedback"));
  EXPECT_THAT(check({{"type", "constant"}, {"actuator", "push"}}), HasSubstr("`value` is missing"));
  EXPECT_THAT(check({{"type", "constant"}, {"actuator", "pull"}, {"value", 1}}), HasSubstr("push"));
  EXPECT_THAT(check({{"type", "constant"}, {"actuator", "push"}, {"value", 1}, {"gain", 2}}),
              HasSubstr("unknown field"));
  EXPECT_THAT(
      check({{"type", "table"}, {"actuator", "push"}, {"times", {0, 0}}, {"values", {0, 1}}}),
      HasSubstr("increase"));
  EXPECT_THAT(check({{"type", "position"}, {"joint", "tilt"}, {"target", 1}}), HasSubstr("<motor"));
  const json fine =
      call("controller_check",
           {{"controllers", {{{"type", "constant"}, {"actuator", "push"}, {"value", 3}}}}});
  EXPECT_THAT(fine["notes"][0].get<std::string>(), HasSubstr("control range"));
  EXPECT_EQ(fine["controlAtStart"]["push"], 3);
}

TEST_F(SimToolsTest, PositionServo) {
  write(
      "main.xml",
      pendulum(
          0.2,
          R"(<actuator><position name="servo" joint="hinge" kp="50" dampratio="1"/></actuator>)"));
  const json still = call("sim_run", {{"durationS", 1}, {"start", {{"joints", {{"hinge", 1}}}}}});
  EXPECT_THAT(still["notes"][0].get<std::string>(), HasSubstr("no controller"));
  const json run =
      call("sim_run",
           {{"durationS", 3},
            {"controllers",
             {{{"type", "position"}, {"joint", "hinge"}, {"times", {0, 1}}, {"values", {0, 1}}}}}});
  EXPECT_NEAR(run["final"]["joints"]["hinge"]["angleRad"].get<double>(), 1, 0.05);
}

TEST_F(SimToolsTest, PicturesOfARun) {
  if (!CaptureEngine::problem().empty()) GTEST_SKIP() << CaptureEngine::problem();
  write("main.xml", kCartPole);
  call("sim_run", {{"durationS", 1}, {"start", {{"joints", {{"tilt", 0.1}}}}}});
  json shown = result("sim_plot", {{"signals", {"joint:tilt.position", "joint:slide.position"}}});
  EXPECT_FALSE(shown["isError"].get<bool>());
  EXPECT_EQ(shown["content"][0]["type"], "image");
  shown = result("view_sequence", {{"count", 4}, {"width", 100}, {"height", 100}});
  EXPECT_FALSE(shown["isError"].get<bool>());
  EXPECT_EQ(shown["structuredContent"]["timesS"].size(), 4u);
  const std::string large =
      failure("view_sequence", {{"count", 6}, {"columns", 3}, {"width", 2000}, {"height", 500}});
  EXPECT_THAT(large, HasSubstr("6000 x 1000"));
  EXPECT_THAT(large, HasSubstr("4096 x 4096"));
  shown = result("view_capture", {{"pose", {{"runTimeS", 0.5}}}});
  EXPECT_FALSE(shown["isError"].get<bool>());
  const json start = call("geometry_info", {{"pose", {{"runTimeS", 0}}}, {"body", "pole"}});
  const json end = call("geometry_info", {{"pose", {{"runTimeS", 1}}}, {"body", "pole"}});
  EXPECT_NE(start["comM"], end["comM"]);
}

TEST_F(SimToolsTest, PlotsHaveRoomOrAreRefused) {
  if (!CaptureEngine::problem().empty()) GTEST_SKIP() << CaptureEngine::problem();
  write("main.xml", kCartPole);
  call("sim_run", {{"durationS", 0.5}});
  // two units, so two plots
  const json signals{"joint:tilt.position", "joint:slide.position"};
  const auto arguments = [&](int width, int height) {
    return json{{"signals", signals}, {"width", width}, {"height", height}};
  };
  // at 100 OpenGL used to fail; at 64 and 199 the plots were empty
  for (const int height : {64, 100, 199}) {
    EXPECT_THAT(failure("sim_plot", arguments(300, height)), HasSubstr("100 x 200"));
  }
  EXPECT_THAT(failure("sim_plot", arguments(99, 300)), HasSubstr("100 x 200"));
  call("sim_plot", arguments(100, 200));
}

TEST_F(SimToolsTest, PicturesCanBeSaved) {
  if (!CaptureEngine::problem().empty()) GTEST_SKIP() << CaptureEngine::problem();
  write("main.xml", kCartPole);
  call("sim_run", {{"durationS", 0.5}});
  for (const std::string tool : {"view_capture", "view_sequence", "sim_plot"}) {
    const std::string path = "pictures/" + tool + ".png";
    const auto before = call("changes_get")["lastSeq"];
    const json shown = result(tool, {{"path", path}, {"width", 300}, {"height", 200}});
    ASSERT_FALSE(shown["isError"].get<bool>()) << shown.dump();
    EXPECT_EQ(shown["structuredContent"]["path"], path);
    // the file is the picture that the agent sees
    const std::string saved = session().files().read(path).content;
    EXPECT_TRUE(saved.starts_with("\x89PNG"));
    EXPECT_EQ(shown["content"][0]["data"], base64Encode(saved));
    EXPECT_EQ(call("changes_get", {{"since", before}})["changes"][0]["path"], path);
    // without a path, nothing is written
    EXPECT_FALSE(call(tool).contains("path"));

    EXPECT_THAT(failure(tool, {{"path", path}}), HasSubstr("replace: true"));
    EXPECT_EQ(session().files().read(path).content, saved);
    EXPECT_EQ(call(tool, {{"path", path}, {"replace", true}})["path"], path);
    EXPECT_NE(session().files().read(path).content, saved);  // it has another size

    EXPECT_THAT(failure(tool, {{"path", "main.xml"}, {"replace", true}}), HasSubstr(".png"));
    EXPECT_THAT(failure(tool, {{"path", "../outside.png"}}), HasSubstr("outside"));
    EXPECT_FALSE(std::filesystem::exists(folder.path.parent_path() / "outside.png"));
  }
}

}  // namespace
}  // namespace mcp
