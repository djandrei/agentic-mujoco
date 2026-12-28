// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/library/Download.h"

#include <openssl/evp.h>

#include <algorithm>
#include <utility>  // before Boost: version 1.74 uses it without including it
//
#include <boost/asio.hpp>
#include <boost/asio/ssl.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/ssl.hpp>
#include <cctype>
#include <cstdlib>
#include <initializer_list>
#include <memory>
#include <optional>
#include <sstream>
#include <string>

#include "agentic/Capabilities.h"
#include "agentic/protocol/CallContext.h"
#include "agentic/protocol/Registry.h"

namespace mcp::library {

namespace {

namespace beast = boost::beast;
namespace http = beast::http;
namespace net = boost::asio;
namespace ssl = net::ssl;
using tcp = net::ip::tcp;

constexpr int kMaxRedirects = 5;
constexpr std::uint64_t kDefaultMegabytes = 256;
constexpr const char* kMaxDownloadVariable = "AGENTIC_MUJOCO_MAX_DOWNLOAD_MB";
constexpr const char* kUserAgent = "agentic-mujoco";

bool localHttpAllowed = false;

struct Url {
  std::string scheme, host, port, target;
  bool secure() const { return scheme == "https"; }
  bool sameServer(const Url& o) const {
    return scheme == o.scheme && host == o.host && port == o.port;
  }
  std::string hostHeader() const {
    return port == (secure() ? "443" : "80") ? host : host + ":" + port;
  }
  std::string text() const { return scheme + "://" + hostHeader() + target; }
};

std::string lower(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return text;
}

// Takes apart SCHEME://HOST[:PORT][/TARGET]. Nothing else is needed, so
// credentials, IPv6 addresses and odd characters are refused.
Url parseUrl(const std::string& text, const std::string& what) {
  const auto refuse = [&](const std::string& why) -> ToolError {
    return ToolError("Invalid " + what + ": " + why);
  };
  Url url;
  const auto scheme = text.find("://");
  if (scheme == std::string::npos) throw refuse("it has no scheme such as https://");
  url.scheme = lower(text.substr(0, scheme));
  if (url.scheme != "https" && url.scheme != "http") throw refuse("only http and https are known");
  const auto start = scheme + 3, slash = text.find('/', start);
  std::string authority = text.substr(start, slash == std::string::npos ? slash : slash - start);
  url.target = slash == std::string::npos ? "/" : text.substr(slash);
  if (authority.find('@') != std::string::npos) throw refuse("credentials are not supported");
  const auto colon = authority.find(':');
  url.port =
      colon == std::string::npos ? (url.secure() ? "443" : "80") : authority.substr(colon + 1);
  url.host = lower(authority.substr(0, colon));
  const auto isHost = [](unsigned char c) { return std::isalnum(c) || c == '.' || c == '-'; };
  if (url.host.empty() || !std::all_of(url.host.begin(), url.host.end(), isHost)) {
    throw refuse("the host name is not valid");
  }
  if (url.port.empty() || url.port.size() > 5 ||
      !std::all_of(url.port.begin(), url.port.end(),
                   [](unsigned char c) { return std::isdigit(c); })) {
    throw refuse("the port is not valid");
  }
  if (std::any_of(url.target.begin(), url.target.end(),
                  [](unsigned char c) { return c <= ' ' || c == 127; })) {
    throw refuse("spaces and control characters must be escaped");
  }
  return url;
}

void requireAllowed(const Url& url) {
  if (url.secure() || (localHttpAllowed && url.host == "127.0.0.1")) return;
  throw ToolError("Refused to download " + url.text() + ": only https:// is allowed");
}

std::string firstEnv(std::initializer_list<const char*> names) {
  for (const char* name : names) {
    const char* value = std::getenv(name);
    if (value && *value) return value;
  }
  return {};
}

// no_proxy: host names with commas between them. "*" is every host;
// "example.com" and ".example.com" are both that host and those below it.
bool bypassesProxy(const std::string& host) {
  std::stringstream entries(firstEnv({"no_proxy", "NO_PROXY"}));
  std::string entry;
  while (std::getline(entries, entry, ',')) {
    entry.erase(0, entry.find_first_not_of(" \t"));
    entry.erase(entry.find_last_not_of(" \t") + 1);
    entry = lower(entry);
    if (entry == "*") return true;
    if (entry.starts_with('.')) entry.erase(0, 1);
    if (!entry.empty() && (host == entry || host.ends_with("." + entry))) return true;
  }
  return false;
}

std::optional<Url> proxyFor(const Url& url) {
  const std::string value = url.secure() ? firstEnv({"https_proxy", "HTTPS_PROXY"})
                                         : firstEnv({"http_proxy", "HTTP_PROXY"});
  if (value.empty() || bypassesProxy(url.host)) return std::nullopt;
  // the messages do not show the value, which may hold a password
  const Url proxy =
      parseUrl(value.find("://") == std::string::npos ? "http://" + value : value, "proxy setting");
  if (proxy.secure()) throw ToolError("Unsupported proxy setting: only http:// proxies work");
  return proxy;
}

Url redirected(const Url& from, const std::string& location) {
  if (location.find("://") != std::string::npos) return parseUrl(location, "redirect");
  Url to = from;
  to.target = location.starts_with('/')
                  ? location
                  : from.target.substr(0, from.target.rfind('/') + 1) + location;
  return parseUrl(to.text(), "redirect");
}

}  // namespace

// An open connection to one server, straight or through a proxy.
struct Downloader::Connection {
  using Plain = beast::tcp_stream;
  using Secure = beast::ssl_stream<beast::tcp_stream>;

  Connection(const Url& server, std::chrono::milliseconds patience)
      : url(server), proxy(proxyFor(server)), patience(patience), tls(ssl::context::tls_client) {
    const Url& peer = proxy ? *proxy : url;
    // the proxy looks up the server's name itself
    tcp::resolver::results_type addresses;
    wait([&](auto done) {
      timer.expires_after(this->patience);
      timer.async_wait([&](beast::error_code error) {
        if (!error) resolver.cancel();
      });
      resolver.async_resolve(peer.host, peer.port, [&, done](beast::error_code error, auto found) {
        addresses = std::move(found);
        timer.cancel();
        done(error);
      });
    });
    if (url.secure()) {
      tls.set_default_verify_paths();
      tls.set_options(ssl::context::default_workarounds | ssl::context::no_sslv2 |
                      ssl::context::no_sslv3 | ssl::context::no_tlsv1 | ssl::context::no_tlsv1_1);
      secure = std::make_unique<Secure>(io, tls);
      secure->set_verify_mode(ssl::verify_peer);
      secure->set_verify_callback(ssl::host_name_verification(url.host));
      if (!SSL_set_tlsext_host_name(secure->native_handle(), url.host.c_str())) {
        throw ToolError("Cannot set the server name for TLS");
      }
    } else {
      plain = std::make_unique<Plain>(io);
    }
    wait([&](auto done) {
      socket().async_connect(addresses, [done](beast::error_code error, auto) { done(error); });
    });
    if (url.secure()) {
      if (proxy) openTunnel();
      try {
        wait([&](auto done) { secure->async_handshake(ssl::stream_base::client, done); });
      } catch (const beast::system_error&) {
        // the error itself may be an older one that OpenSSL still had
        const long problem = SSL_get_verify_result(secure->native_handle());
        if (problem == X509_V_OK) throw;
        throw ToolError("Cannot download " + url.text() + ": the certificate of " + url.host +
                        " is not valid: " + X509_verify_cert_error_string(problem));
      }
    }
  }

  Plain& socket() { return secure ? beast::get_lowest_layer(*secure) : *plain; }

  // Starts an operation and waits for it. Throws when it fails, takes longer
  // than the patience, or the call is cancelled.
  template <typename Start>
  void wait(const Start& start) {
    if (secure || plain) socket().expires_after(patience);
    std::optional<beast::error_code> result;
    start([&result](beast::error_code error, auto&&...) { result = error; });
    io.restart();
    bool cancelled = false;
    while (!result) {
      io.run_for(std::chrono::milliseconds(50));
      if (!result && !cancelled && CallContext::isCancelled()) {
        cancelled = true;
        if (secure || plain) socket().cancel();
        resolver.cancel();
      }
    }
    if (cancelled) throw ToolError("Cancelled");
    if (*result) throw beast::system_error(*result);
  }

  // Asks the proxy for a connection to the server.
  void openTunnel() {
    const std::string authority = url.host + ":" + url.port;
    http::request<http::empty_body> request{http::verb::connect, authority, 11};
    request.set(http::field::host, authority);
    request.set(http::field::user_agent, kUserAgent);
    wait([&](auto done) { http::async_write(socket(), request, done); });
    http::response_parser<http::empty_body> parser;
    parser.skip(true);  // this reply has no body
    wait([&](auto done) { http::async_read(socket(), buffer, parser, done); });
    const unsigned status = parser.get().result_int();
    if (status < 200 || status >= 300) {
      throw ToolError("The proxy refused to connect to " + authority + ": HTTP " +
                      std::to_string(status));
    }
    if (buffer.size()) throw ToolError("The proxy sent data that nobody asked for");
  }

  struct Reply {
    unsigned status = 0;
    std::string location, body;
    bool keepOpen = false;
  };

  Reply get(const Url& what, std::uint64_t maxBytes) {
    return secure ? exchange(*secure, what, maxBytes) : exchange(*plain, what, maxBytes);
  }

  template <typename Stream>
  Reply exchange(Stream& stream, const Url& what, std::uint64_t maxBytes) {
    const bool absolute = proxy && !what.secure();
    http::request<http::empty_body> request{http::verb::get, absolute ? what.text() : what.target,
                                            11};
    request.set(http::field::host, what.hostHeader());
    request.set(http::field::user_agent, kUserAgent);
    request.set(http::field::accept, "*/*");
    wait([&](auto done) { http::async_write(stream, request, done); });
    http::response_parser<http::string_body> parser;
    parser.body_limit(maxBytes);
    while (!parser.is_done()) {
      // piece by piece, so that the patience is for each piece
      wait([&](auto done) { http::async_read_some(stream, buffer, parser, done); });
    }
    auto& message = parser.get();
    Reply reply;
    reply.status = message.result_int();
    if (message.count(http::field::location)) {
      reply.location = std::string(message[http::field::location]);
    }
    reply.keepOpen = message.keep_alive();
    reply.body = std::move(message.body());
    return reply;
  }

  Url url;
  std::optional<Url> proxy;
  std::chrono::milliseconds patience;
  net::io_context io;
  net::steady_timer timer{io};
  tcp::resolver resolver{io};
  ssl::context tls;
  std::unique_ptr<Secure> secure;
  std::unique_ptr<Plain> plain;
  beast::flat_buffer buffer;
  bool used = false;
};

Downloader::Downloader() = default;
Downloader::~Downloader() = default;

void Downloader::setPatience(std::chrono::milliseconds patience) { patience_ = patience; }

std::string Downloader::get(const std::string& text, std::uint64_t maxBytes) {
  if (networkOff()) {
    throw ToolError("Refused to download " + text +
                    ": the network is switched off (AGENTIC_CAPABILITIES_OFF)");
  }
  Url url = parseUrl(text, "URL");
  for (int hop = 0; hop <= kMaxRedirects; ++hop) {
    requireAllowed(url);
    Connection::Reply reply;
    for (;;) {
      const bool reused = connection_ && connection_->url.sameServer(url);
      try {
        if (!reused) {
          connection_.reset();
          connection_ = std::make_unique<Connection>(url, patience_);
        }
        reply = connection_->get(url, maxBytes);
        break;
      } catch (const ToolError&) {
        connection_.reset();
        throw;
      } catch (const beast::system_error& error) {
        connection_.reset();
        if (error.code() == http::error::body_limit) {
          throw ToolError("Stopped the download of " + url.text() + ": it is larger than " +
                          std::to_string(maxBytes) + " bytes");
        }
        if (error.code() == beast::error::timeout ||
            error.code() == net::error::operation_aborted) {
          throw ToolError("The download of " + url.text() + " stopped: nothing arrived for " +
                          std::to_string(patience_.count() / 1000.0).substr(0, 4) + " s");
        }
        // servers close a connection that was idle; then try once with a new one
        if (reused) continue;
        throw ToolError("Cannot download " + url.text() + ": " + error.code().message());
      } catch (const std::exception& error) {
        connection_.reset();
        throw ToolError("Cannot download " + url.text() + ": " + error.what());
      }
    }
    if (!reply.keepOpen) connection_.reset();
    if (reply.status >= 300 && reply.status < 400 && !reply.location.empty()) {
      url = redirected(url, reply.location);
      continue;
    }
    if (reply.status != 200) {
      throw ToolError("Cannot download " + url.text() + ": HTTP " + std::to_string(reply.status));
    }
    return std::move(reply.body);
  }
  throw ToolError("Too many redirects for " + text);
}

std::uint64_t maxDownloadBytes() {
  const std::string text = firstEnv({kMaxDownloadVariable});
  if (text.empty()) return kDefaultMegabytes << 20;
  const bool digits = text.size() <= 7 && text.find_first_not_of("0123456789") == std::string::npos;
  const std::uint64_t megabytes = digits ? std::stoull(text) : 0;
  if (!megabytes) {
    throw ToolError(std::string(kMaxDownloadVariable) + " must be a whole number of megabytes");
  }
  return megabytes << 20;
}

std::string sha256Hex(const std::string& data) {
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int length = 0;
  if (!EVP_Digest(data.data(), data.size(), digest, &length, EVP_sha256(), nullptr)) {
    throw ToolError("Cannot compute SHA-256");
  }
  constexpr char kHex[] = "0123456789abcdef";
  std::string result;
  for (unsigned int i = 0; i < length; ++i) {
    result += kHex[digest[i] >> 4];
    result += kHex[digest[i] & 15];
  }
  return result;
}

namespace testing {
void allowLocalHttp(bool allow) { localHttpAllowed = allow; }
}  // namespace testing

}  // namespace mcp::library
