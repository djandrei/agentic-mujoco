// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/tools/ViewTools.h"

#include <unistd.h>

#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "agentic/engine/ModelInfo.h"
#include "agentic/testing/ToolFixture.h"
#include "agentic/view/CaptureEngine.h"
#include "lodepng.h"

namespace mcp {
namespace {

using ::testing::HasSubstr;

using Color = std::array<int, 3>;

class ViewTools : public testing::ToolFixture {
 protected:
  void SetUp() override {
    // On a machine without any OpenGL only this suite is skipped, visibly.
    if (!CaptureEngine::problem().empty()) GTEST_SKIP() << CaptureEngine::problem();
  }

  Image capture(json arguments = json::object()) {
    const json r = result("view_capture", arguments);
    if (r["isError"].get<bool>()) throw std::logic_error(r.dump());
    EXPECT_EQ(r["content"][0]["type"], "image");
    return decode(r["content"][0]["data"].get<std::string>());
  }

  static Image decode(const std::string& base64) {
    static const std::string kAlphabet =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::vector<unsigned char> bytes;
    unsigned value = 0, bits = 0;
    for (char c : base64) {
      const size_t digit = kAlphabet.find(c);
      if (digit == std::string::npos) break;
      value = (value << 6 | static_cast<unsigned>(digit)) & 0xffffff;
      bits += 6;
      if (bits >= 8) {
        bits -= 8;
        bytes.push_back(static_cast<unsigned char>(value >> bits));
      }
    }
    Image image;
    unsigned width = 0, height = 0;
    EXPECT_EQ(lodepng::decode(image.rgb, width, height, bytes, LCT_RGB), 0u);
    image.width = static_cast<int>(width);
    image.height = static_cast<int>(height);
    return image;
  }

  static Color at(const Image& image, double x, double y) {
    const size_t i = 3 * (static_cast<size_t>(y * image.height) * image.width +
                          static_cast<size_t>(x * image.width));
    return {image.rgb[i], image.rgb[i + 1], image.rgb[i + 2]};
  }

  // The name of the strongest of six test colours.
  static std::string name(const Color& c) {
    const bool r = c[0] > 90, g = c[1] > 90, b = c[2] > 90;
    if (r && g && b) return "white";
    if (r && g) return "yellow";
    if (r && b) return "magenta";
    if (g && b) return "cyan";
    if (r) return "red";
    if (g) return "green";
    if (b) return "blue";
    return "black";
  }

  // Width and height in pixels of what is not background, and their product.
  static std::array<int, 2> extent(const Image& image) {
    int left = image.width, right = -1, top = image.height, bottom = -1;
    for (int y = 0; y < image.height; ++y) {
      for (int x = 0; x < image.width; ++x) {
        const unsigned char* p = &image.rgb[3 * (y * image.width + x)];
        if (p[0] < 20 && p[1] < 20 && p[2] < 20) continue;
        left = std::min(left, x);
        right = std::max(right, x);
        top = std::min(top, y);
        bottom = std::max(bottom, y);
      }
    }
    return {right - left + 1, bottom - top + 1};
  }
};

// A block with a coloured plate on each side, evenly lit.
constexpr const char* kBlock = R"(<mujoco>
  <visual><headlight ambient="1 1 1" diffuse="0 0 0" specular="0 0 0"/></visual>
  <worldbody>
    <body name="block">
      <geom name="+x" type="box" size=".01 .2 .2" pos=" .2 0 0" rgba="1 0 0 1"/>
      <geom name="-x" type="box" size=".01 .2 .2" pos="-.2 0 0" rgba="0 1 1 1"/>
      <geom name="+y" type="box" size=".2 .01 .2" pos="0  .2 0" rgba="0 1 0 1"/>
      <geom name="-y" type="box" size=".2 .01 .2" pos="0 -.2 0" rgba="1 0 1 1"/>
      <geom name="+z" type="box" size=".2 .2 .01" pos="0 0  .2" rgba="0 0 1 1"/>
      <geom name="-z" type="box" size=".2 .2 .01" pos="0 0 -.2" rgba="1 1 0 1"/>
    </body>
    <body name="ball" pos="1 0 0"><geom size=".1" rgba="1 1 1 1"/></body>
  </worldbody>
</mujoco>)";

TEST_F(ViewTools, EachNamedViewShowsTheRightSide) {
  write("main.xml", kBlock);
  const std::map<std::string, std::string> sides{{"front", "magenta"}, {"back", "green"},
                                                 {"right", "red"},     {"left", "cyan"},
                                                 {"top", "blue"},      {"bottom", "yellow"}};
  for (const auto& [view, color] : sides) {
    for (bool orthographic : {false, true}) {
      const Image image =
          capture({{"camera", {{"view", view}, {"fit", "block"}, {"orthographic", orthographic}}},
                   {"options", {{"only", {"block"}}}},
                   {"width", 200},
                   {"height", 150}});
      EXPECT_EQ(name(at(image, 0.5, 0.5)), color) << view;
      const auto size = extent(image);
      EXPECT_NEAR(size[1], 150 / 1.08, 3) << view;  // it fits, with the margin
      EXPECT_NEAR(size[0], size[1], 3) << view;
    }
  }
  // directions within a picture: +x is to the right from the front, +z is up
  const Image iso = capture(
      {{"camera", {{"view", "iso"}, {"fit", "block"}}}, {"options", {{"only", {"block"}}}}});
  EXPECT_EQ(name(at(iso, 0.5, 0.25)), "blue");
  EXPECT_EQ(name(at(iso, 0.35, 0.6)), "magenta");
  EXPECT_EQ(name(at(iso, 0.65, 0.6)), "red");
  const Image front = capture({{"camera", {{"view", "front"}}}});
  EXPECT_EQ(name(at(front, 0.88, 0.5)), "white");
}

TEST_F(ViewTools, SessionSettingsAndOneTimeSettings) {
  write("main.xml", kBlock);
  call("camera_set", {{"view", "top"}});
  call("view_options", {{"only", {"block"}}, {"labels", "geom"}});
  EXPECT_EQ(name(at(capture(), 0.5, 0.4)), "blue");
  EXPECT_EQ(name(at(capture({{"camera", {{"view", "right"}}}}), 0.5, 0.4)), "red");
  json state = call("camera_get");
  EXPECT_EQ(state["camera"]["elevation"], -90);
  EXPECT_EQ(state["options"]["labels"], "geom");
  call("camera_set", {{"lookatM", {0, 0, 0}}, {"distanceM", 3}});
  state = call("camera_get");
  EXPECT_EQ(state["camera"]["distanceM"], 3);
  EXPECT_FALSE(state["camera"].contains("fit"));
  call("camera_set", {{"fit", ""}});
  EXPECT_FALSE(call("camera_get")["camera"].contains("distanceM"));
}

TEST_F(ViewTools, BodiesCanBeHidden) {
  write("main.xml", kBlock);
  const json top{{"view", "top"}, {"lookatM", {0, 0, 0}}, {"distanceM", 3}};
  EXPECT_EQ(name(at(capture({{"camera", top}}), 0.5, 0.5)), "blue");
  EXPECT_EQ(name(at(capture({{"camera", top}, {"options", {{"hide", {"block"}}}}}), 0.5, 0.5)),
            "black");
  EXPECT_THAT(failure("view_capture", {{"options", {{"hide", {"nothing"}}}}}),
              HasSubstr("There are: world, block, ball"));
  EXPECT_THAT(failure("view_capture", {{"camera", {{"modelCamera", "none"}}}}),
              HasSubstr("no camera"));
}

TEST_F(ViewTools, PoseChangesThePicture) {
  write("main.xml", R"(<mujoco>
    <visual><headlight ambient="1 1 1"/></visual>
    <worldbody><camera name="fixed" pos="0 -2 0" euler="90 0 0"/>
      <body name="arm"><joint name="j" axis="0 1 0"/>
        <geom type="box" size=".25 .05 .05" pos=".25 0 0" rgba="1 0 0 1"/></body></worldbody>
    </mujoco>)");
  const json camera{{"modelCamera", "fixed"}};
  EXPECT_EQ(name(at(capture({{"camera", camera}}), 0.6, 0.5)), "red");
  const Image down = capture({{"camera", camera}, {"pose", {{"joints", {{"j", M_PI / 2}}}}}});
  EXPECT_EQ(name(at(down, 0.6, 0.5)), "black");
  EXPECT_EQ(name(at(down, 0.5, 0.65)), "red");
}

TEST_F(ViewTools, DecorationsAndTransparencyAreDrawn) {
  write("main.xml",
        R"(<mujoco><worldbody><light pos="1 0 2" dir="-1 0 -2"/><geom type="plane" size="1 1 .1"/>
    <body name="b" pos="0 0 .099"><joint name="j" type="hinge" axis="0 0 1"/><joint type="slide"/>
      <geom name="g" type="box" size=".1 .1 .1"/></body></worldbody></mujoco>)");
  const Image plain = capture(), seeThrough = capture({{"options", {{"transparent", true}}}});
  for (const char* option : {"transparent", "wireframe", "joints", "centerOfMass", "inertia",
                             "contacts", "contactForces", "worldAxes", "shadows"}) {
    // the body hides its own centre and joints
    json options{{option, true}};
    const std::string name = option;
    if (name == "centerOfMass" || name == "joints") options["transparent"] = true;
    const Image image = capture({{"options", options}});
    EXPECT_TRUE(image.rgb != plain.rgb) << option;
    if (options.size() > 1) EXPECT_TRUE(image.rgb != seeThrough.rgb) << option;
  }
  EXPECT_NE(capture({{"options", {{"labels", "body"}}}}).rgb, plain.rgb);
  EXPECT_NE(capture({{"options", {{"groups", {3}}}}}).rgb, plain.rgb);
}

TEST_F(ViewTools, PicturesDoNotDependOnEarlierOnes) {
  write("main.xml", R"(<mujoco><asset><texture name="t" type="2d" builtin="checker" width="64"
      height="64" rgb1="1 1 1" rgb2="0 0 0"/><material name="m" texture="t"/></asset><worldbody>
      <geom type="plane" size="0 0 .1" material="m"/>
    <body pos="0 0 1"><geom size=".2"/></body></worldbody></mujoco>)");
  const Image first = capture({{"camera", {{"view", "iso"}}}});
  capture({{"camera", {{"view", "top"}, {"lookatM", {50, 50, 0}}, {"distanceM", 20}}}});
  EXPECT_EQ(capture({{"camera", {{"view", "iso"}}}}).rgb, first.rgb);
}

long residentKb() {
  std::ifstream in("/proc/self/statm");
  long total = 0, resident = 0;
  in >> total >> resident;
  return resident * sysconf(_SC_PAGESIZE) / 1024;
}

TEST_F(ViewTools, AThousandPicturesDoNotFillMemory) {
#ifdef __SANITIZE_ADDRESS__
  GTEST_SKIP() << "AddressSanitizer keeps freed memory";
#endif
  write("main.xml", kBlock);
  const auto model = session().model("main.xml");
  const auto data = engine::makeData(model->model.get());
  engine::setPose(model->model.get(), data.get(), json());
  auto& engine = CaptureEngine::instance();
  const auto draw = [&](int i) {
    View view;
    view.camera.azimuth = i;
    engine.draw(model, data.get(), view, 160 + i % 3, 120).png();
  };
  for (int i = 0; i < 100; ++i) draw(i);
  const long before = residentKb();
  for (int i = 0; i < 1000; ++i) draw(i);
  EXPECT_LT(residentKb() - before, 8 * 1024);
}

TEST_F(ViewTools, ChangingModelsDoesNotFillMemory) {
#ifdef __SANITIZE_ADDRESS__
  GTEST_SKIP() << "AddressSanitizer keeps freed memory";
#endif
  const auto cycle = [&](int i) {
    std::string model = kBlock;
    model.replace(model.find("rgba=\"1 1 1 1\""), 14,
                  "rgba=\"1 1 1 0." + std::to_string(i % 9 + 1) + "\"");
    write("main.xml", model);
    capture({{"width", 100}, {"height", 100}});
  };
  for (int i = 0; i < 20; ++i) cycle(i);
  const long before = residentKb();
  for (int i = 0; i < 100; ++i) cycle(i);
  EXPECT_LT(residentKb() - before, 30 * 1024);
}

}  // namespace
}  // namespace mcp
