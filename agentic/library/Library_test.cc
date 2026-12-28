// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include <boost/asio.hpp>
#include <chrono>
#include <fstream>
#include <set>
#include <string>

#include "agentic/library/Catalogue.h"
#include "agentic/library/Download.h"
#include "agentic/protocol/Registry.h"
#include "agentic/testing/Expect.h"

// Installing is tested against real servers by test/agentic/library_check.py.
namespace mcp::library {
namespace {

using ::testing::HasSubstr;

std::string messageOf(const std::function<void()>& action) {
  try {
    action();
  } catch (const ToolError& error) {
    return error.what();
  }
  return "no error";
}

TEST(CatalogueTest, BuiltInCatalogueIsComplete) {
  const Catalogue& catalogue = Catalogue::instance();
  EXPECT_GT(catalogue.models.size(), 70u);
  EXPECT_EQ(catalogue.commit.size(), 40u);
  for (const auto& model : catalogue.models) {
    EXPECT_FALSE(model.title.empty() || model.license.empty()) << model.name;
    EXPECT_FALSE(model.mainFiles().empty()) << model.name;
    EXPECT_LT(model.size(), maxDownloadBytes()) << model.name;
    bool license = false;
    for (const auto& file : model.files) {
      license = license || file.path == "LICENSE";
      EXPECT_EQ(file.sha256.size(), 64u) << file.path;
    }
    EXPECT_TRUE(license) << model.name;
  }
  EXPECT_EQ(catalogue.search("franka panda").size(), 1u);
  EXPECT_THAT(messageOf([&] { catalogue.find("panda"); }), HasSubstr("franka_emika_panda"));

  // the published list of hosts names the one that is used
  std::ifstream file(AGENTIC_SOURCE_ROOT "/agentic/hosts.json");
  std::set<std::string> hosts;
  const json published = json::parse(file);
  for (const auto& host : published["hosts"]) hosts.insert(host["host"]);
  const auto start = catalogue.url.find("://") + 3;
  EXPECT_EQ(hosts, std::set<std::string>{
                       catalogue.url.substr(start, catalogue.url.find('/', start) - start)});
}

TEST(CatalogueTest, UnsafePathsAreRefused) {
  const auto withPath = [](const std::string& name, const std::string& path) {
    return json{{"source", "s"},
                {"commit", "c"},
                {"url", "https://example.org/"},
                {"models",
                 {{{"name", name},
                   {"title", "t"},
                   {"category", "c"},
                   {"dofs", "1"},
                   {"license", "MIT"},
                   {"files", json::array({json::array({path, 1, "00"})})}}}}}
        .dump();
  };
  EXPECT_EQ(Catalogue::parse(withPath("a", "assets/b.obj")).models.size(), 1u);
  for (const char* path :
       {"../b", "a/../../b", "/etc/passwd", "", "a/", ".hidden", "a//b", "C:x", "a\\b", "a\nb"}) {
    EXPECT_THAT(messageOf([&] { Catalogue::parse(withPath("a", path)); }), HasSubstr("unsafe"))
        << path;
  }
  EXPECT_THAT(messageOf([&] { Catalogue::parse(withPath("..", "b")); }), HasSubstr("unsafe"));
  EXPECT_THAT(messageOf([&] { Catalogue::parse(withPath("a/b", "b")); }), HasSubstr("unsafe"));
  EXPECT_THAT(messageOf([] { Catalogue::parse("{}"); }), HasSubstr("Not a catalogue"));
}

TEST(DownloadTest, OnlyHttps) {
  Downloader downloader;
  for (const char* url : {"http://example.org/a", "http://127.0.0.1/a"}) {
    EXPECT_THAT(messageOf([&] { downloader.get(url, 10); }), HasSubstr("only https://"));
  }
  for (const char* url : {"file:///etc/passwd", "/etc/passwd", "https://user@example.org/",
                          "https://example.org:x/", "https://example.org/a b", "https:///a"}) {
    EXPECT_THAT(messageOf([&] { downloader.get(url, 10); }), HasSubstr("Invalid URL")) << url;
  }
}

TEST(DownloadTest, GivesUpOnASilentServer) {
  namespace net = boost::asio;
  net::io_context io;
  // accepts connections, as the system does for it, and never answers
  net::ip::tcp::acceptor silent(io, {net::ip::make_address("127.0.0.1"), 0});
  testing::allowLocalHttp(true);
  Downloader downloader;
  downloader.setPatience(std::chrono::milliseconds(200));
  const auto start = std::chrono::steady_clock::now();
  const std::string url =
      "http://127.0.0.1:" + std::to_string(silent.local_endpoint().port()) + "/a";
  EXPECT_THAT(messageOf([&] { downloader.get(url, 10); }), HasSubstr("nothing arrived for 0.2"));
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(5));
  testing::allowLocalHttp(false);
}

TEST(DownloadTest, Sha256) {
  EXPECT_EQ(sha256Hex("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
}

}  // namespace
}  // namespace mcp::library
