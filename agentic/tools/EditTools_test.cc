// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "agentic/testing/ToolFixture.h"

namespace mcp {
namespace {

using ::testing::HasSubstr;

class EditTools : public testing::ToolFixture {
 protected:
  std::string text(const std::string& path) { return session().files().read(path).content; }

  // A binary STL of a U-shaped channel: a 40 x 20 x 10 block with a 20 x 10 slot.
  static std::string channelStl(double unit) {
    using P = std::array<double, 3>;
    const std::vector<std::array<double, 2>> outline{{0, 0},   {40, 0},  {40, 20}, {30, 20},
                                                     {30, 10}, {10, 10}, {10, 20}, {0, 20}};
    const int caps[6][3] = {{0, 5, 7}, {5, 6, 7}, {0, 1, 5}, {1, 4, 5}, {1, 2, 4}, {2, 3, 4}};
    std::vector<std::array<P, 3>> triangles;
    const auto at = [&](int i, double z) {
      return P{outline[i][0] * unit, outline[i][1] * unit, z * unit};
    };
    for (const auto& c : caps) {
      triangles.push_back({at(c[0], 10), at(c[1], 10), at(c[2], 10)});
      triangles.push_back({at(c[0], 0), at(c[2], 0), at(c[1], 0)});
    }
    for (int i = 0; i < 8; ++i) {
      const int next = (i + 1) % 8;
      triangles.push_back({at(i, 0), at(next, 0), at(next, 10)});
      triangles.push_back({at(i, 0), at(next, 10), at(i, 10)});
    }
    std::string file(80, ' ');
    const auto count = static_cast<std::uint32_t>(triangles.size());
    file.append(reinterpret_cast<const char*>(&count), 4);
    for (const auto& triangle : triangles) {
      float values[12] = {0};
      for (int k = 0; k < 3; ++k) {
        for (int i = 0; i < 3; ++i) values[3 + 3 * k + i] = static_cast<float>(triangle[k][i]);
      }
      file.append(reinterpret_cast<const char*>(values), 48);
      file.append(2, '\0');
    }
    return file;
  }
};

constexpr const char* kModel = R"(<mujoco>
  <!-- keep me -->
  <include file="arm.xml"/>
  <actuator><motor name="m" joint="j"/></actuator>
</mujoco>)";
constexpr const char* kArm = R"(<mujoco><worldbody>
  <body name="arm"><joint name="j" damping="1"/><geom name="g" size="0.1" mass="1"/></body>
</worldbody></mujoco>)";

TEST_F(EditTools, SetSavesEveryFileOrNone) {
  write("main.xml", kModel);
  write("arm.xml", kArm);
  const json done = call("model_set", {{"edits",
                                        {{{"target", "geom:g"}, {"set", {{"mass", 2}}}},
                                         {{"target", "motor:m"}, {"set", {{"gear", 50}}}}}}});
  EXPECT_EQ(done["totalMassKg"]["after"], 2);
  EXPECT_EQ(done["files"].size(), 2u);
  EXPECT_THAT(text("main.xml"), AllOf(HasSubstr("keep me"), HasSubstr("gear=\"50\"")));
  EXPECT_EQ(call("changes_get")["changes"].size(), 2u);
  EXPECT_EQ(call("model_element", {{"type", "geom"}, {"name", "g"}})["source"], "arm.xml:2");

  const std::string main = text("main.xml"), arm = text("arm.xml");
  const std::string problem =
      failure("model_set", {{"edits",
                             {{{"target", "geom:g"}, {"set", {{"mass", 3}}}},
                              {{"target", "motor:m"}, {"set", {{"joint", "none"}}}}}}});
  EXPECT_THAT(problem, AllOf(HasSubstr("Nothing was saved"), HasSubstr("none")));
  EXPECT_THAT(
      failure("model_set", {{"edits", {{{"target", "joint:j"}, {"set", {{"dampin", 3}}}}}}}),
      HasSubstr("dampin"));
  const json file{{"target", "geom:g"}, {"set", {{"mass", 9}}}};
  EXPECT_FALSE(call("model_set", {{"edits", {file}}, {"dryRun", true}})["saved"].get<bool>());
  EXPECT_EQ(text("main.xml"), main);
  EXPECT_EQ(text("arm.xml"), arm);
}

TEST_F(EditTools, SetCanRepairABrokenModel) {
  write("main.xml", "<mujoco><worldbody><geom name='g' size='x'/></worldbody></mujoco>");
  call("model_set", {{"edits", {{{"target", "geom:g"}, {"set", {{"size", 1}}}}}}});
  EXPECT_TRUE(call("model_check")["ok"].get<bool>());
}

TEST_F(EditTools, MeshOfAPartInMillimetres) {
  write("channel.stl", channelStl(1));
  const json info = call("mesh_info", {{"path", "channel.stl"}});
  EXPECT_EQ(info["likelyUnit"], "millimetre");
  EXPECT_EQ(info["suggestedScale"], "0.001 0.001 0.001");
  EXPECT_EQ(info["bounds"]["size"], json::array({40, 20, 10}));
  EXPECT_TRUE(info["closed"].get<bool>());
  EXPECT_FALSE(info.contains("insideOut"));
  // 40 x 20 x 10 less the slot of 20 x 10 x 10, and the whole block
  EXPECT_NEAR(info["volume"].get<double>(), 6000, 0.1);
  EXPECT_NEAR(info["hullVolume"].get<double>(), 8000, 0.1);
  EXPECT_NEAR(info["hullFilledPercent"].get<double>(), 75, 0.1);
  EXPECT_TRUE(info.contains("collisionNote"));

  write("main.xml", R"(<mujoco><asset><mesh file="channel.stl" scale=".001 .001 .001"/></asset>
    <worldbody><geom type="mesh" mesh="channel"/></worldbody></mujoco>)");
  const json scaled = call("mesh_info", {{"mesh", "channel"}});
  EXPECT_EQ(scaled["bounds"]["sizeM"], json::array({0.04, 0.02, 0.01}));
  EXPECT_NEAR(scaled["volumeM3"].get<double>(), 6e-6, 1e-10);
  EXPECT_EQ(call("geometry_info")["bounds"]["sizeM"], json::array({0.04, 0.02, 0.01}));
}

TEST_F(EditTools, HollowMeshesAreWeighedExactlyOnlyWhenAsked) {
  write("channel.stl", channelStl(1));
  const auto model = [&](const std::string& mode) {
    write("main.xml", "<mujoco><asset><mesh file='channel.stl' scale='.001 .001 .001'" + mode +
                          "/></asset><worldbody><body><freejoint/><geom type='mesh' "
                          "mesh='channel'/></body></worldbody></mujoco>");
    return call("model_check");
  };
  json check = model("");
  ASSERT_EQ(check["warnings"].size(), 1u) << check;
  EXPECT_EQ(check["warnings"][0]["code"], "mesh-mass");
  EXPECT_GT(check["totalMassKg"].get<double>(), 0.007);
  check = model(" inertia='exact'");
  EXPECT_EQ(check["warnings"].size(), 0u);
  EXPECT_NEAR(check["totalMassKg"].get<double>(), 0.006, 1e-6);
}

TEST_F(EditTools, MeshThatIsNotClosed) {
  std::string stl = channelStl(0.001);
  const std::uint32_t count = 27;  // the last triangle is missing
  std::memcpy(stl.data() + 80, &count, 4);
  stl.resize(84 + 50 * count);
  write("open.stl", stl);
  const json info = call("mesh_info", {{"path", "open.stl"}});
  EXPECT_FALSE(info["closed"].get<bool>());
  EXPECT_EQ(info["openEdges"], 3);
  EXPECT_FALSE(info.contains("volume"));
  EXPECT_EQ(info["likelyUnit"], "metre");
  EXPECT_THAT(failure("mesh_info", {{"path", "../x.stl"}}), HasSubstr("outside the project"));
  write("bad.stl", "not a mesh");
  EXPECT_THAT(failure("mesh_info", {{"path", "bad.stl"}}), HasSubstr("cannot use 'bad.stl'"));
}

constexpr const char* kUrdf = R"(<?xml version="1.0"?>
<robot name="two">
  <link name="base"><inertial><mass value="3"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><mesh filename="package://two/meshes/fancy.dae"/></geometry></visual>
    <collision><geometry><box size=".2 .2 .1"/></geometry></collision></link>
  <link name="arm"><inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><mesh filename='package://two/meshes/channel.stl' scale=".001 .001 .001"/></geometry></visual></link>
  <joint name="j" type="revolute"><parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="2" effort="7" velocity="3"/></joint>
  <transmission name="t"/><gazebo/>
</robot>)";

TEST_F(EditTools, UrdfBecomesMjcf) {
  write("two/robot/two.urdf", kUrdf);
  write("two/meshes/channel.stl", channelStl(1));
  json done = call("urdf_import", {{"path", "two/robot/two.urdf"}, {"output", "two.xml"}});
  EXPECT_EQ(done["file"], "two.xml");
  EXPECT_EQ(done["joints"], 1);
  const std::string notes = done["notes"].dump();
  EXPECT_THAT(notes, AllOf(HasSubstr("fancy.dae"), HasSubstr("<transmission>"),
                           HasSubstr("<gazebo>"), HasSubstr("no motors")));
  EXPECT_EQ(text("two/robot/two.urdf"), kUrdf);
  EXPECT_THAT(text("two.xml"), HasSubstr("two/meshes/channel.stl"));
  const json joint = call("model_element", {{"file", "two.xml"}, {"type", "joint"}, {"name", "j"}});
  EXPECT_EQ(joint["properties"]["rangeRad"], json::array({-1, 2}));
  EXPECT_EQ(joint["properties"]["actuatorForceRange"], json::array({-7, 7}));

  EXPECT_THAT(failure("urdf_import", {{"path", "two/robot/two.urdf"}, {"output", "two.xml"}}),
              HasSubstr("replace: true"));
  done =
      call("urdf_import",
           {{"path", "two/robot/two.urdf"}, {"output", "sub/mobile.xml"}, {"floatingBase", true}});
  EXPECT_EQ(done["joints"], 2);
  EXPECT_EQ(done["totalMassKg"], 4);
  EXPECT_TRUE(call("model_check", {{"file", "sub/mobile.xml"}})["ok"].get<bool>());
}

TEST_F(EditTools, UrdfProblemsAreExplained) {
  write("two.urdf", kUrdf);
  EXPECT_THAT(failure("urdf_import", {{"path", "two.urdf"}}),
              HasSubstr("no file for these meshes: package://two/meshes/channel.stl"));
  std::string outside = kUrdf;
  const std::string name = "package://two/meshes/channel.stl";
  outside.replace(outside.find(name), name.size(), "package://two/../../../../etc/x.stl");
  write("two.urdf", outside);
  EXPECT_THAT(failure("urdf_import", {{"path", "two.urdf"}}), HasSubstr("no file for these"));
  write("m.xml", "<mujoco/>");
  EXPECT_THAT(failure("urdf_import", {{"path", "m.xml"}, {"output", "n.xml"}}),
              HasSubstr("not a URDF"));
}

TEST_F(EditTools, ExportsEveryFormat) {
  write("parts/channel.stl", channelStl(1));
  write("arm.xml", kArm);
  write("main.xml", R"(<mujoco><compiler meshdir="parts"/><include file="arm.xml"/>
    <asset><mesh file="channel.stl" scale=".001 .001 .001" inertia="exact"/></asset>
    <worldbody><body name="c,1"><geom type="mesh" mesh="channel"/><joint/></body></worldbody></mujoco>)");
  for (const char* path : {"flat.xml", "out/deep/flat.xml"}) {
    call("export", {{"format", "mjcf"}, {"path", path}});
    EXPECT_THAT(text(path), Not(HasSubstr("<include")));
    const json check = call("model_check", {{"file", path}});
    EXPECT_TRUE(check["ok"].get<bool>()) << check;
    EXPECT_EQ(check["counts"], call("model_check")["counts"]);
  }
  call("export", {{"format", "mjb"}, {"path", "out/model.mjb"}});
  mjModel* m = mj_loadModel((folder.path / "out/model.mjb").c_str(), nullptr);
  ASSERT_NE(m, nullptr);
  EXPECT_EQ(m->nbody, 3);
  mj_deleteModel(m);
  call("export", {{"format", "masses"}, {"path", "masses.csv"}});
  EXPECT_THAT(text("masses.csv"), AllOf(HasSubstr("\narm,world,1,0,0,0,0.004,0.004,0.004,0,0,0\n"),
                                        HasSubstr("\n\"c,1\",world,0.006,")));
  EXPECT_THAT(failure("export", {{"format", "mjcf"}, {"path", "arm.xml"}, {"replace", true}}),
              HasSubstr("source file of this model"));
  EXPECT_THAT(failure("export", {{"format", "mjb"}, {"path", "out/model.mjb"}}),
              HasSubstr("replace: true"));
}

}  // namespace
}  // namespace mcp
