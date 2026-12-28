// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/app/Headless.h"

#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <streambuf>
#include <string>

#include "agentic/app/Application.h"
#include "agentic/app/MainThreadQueue.h"
#include "agentic/protocol/CallContext.h"
#include "agentic/transport/StdioTransport.h"
#include "agentic/transport/TokenFile.h"

namespace mcp {

namespace {

// Writes to a file descriptor. Only whole messages are written, so there is
// nothing to buffer beyond one.
class FdBuffer : public std::streambuf {
 public:
  explicit FdBuffer(int fd) : fd_(fd) {}

 protected:
  int overflow(int c) override {
    if (c != traits_type::eof()) pending_ += static_cast<char>(c);
    return c;
  }
  std::streamsize xsputn(const char* text, std::streamsize count) override {
    pending_.append(text, static_cast<size_t>(count));
    return count;
  }
  int sync() override {
    size_t done = 0;
    while (done < pending_.size()) {
      const ssize_t n = write(fd_, pending_.data() + done, pending_.size() - done);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) {
        pending_.clear();
        return -1;
      }
      done += static_cast<size_t>(n);
    }
    pending_.clear();
    return 0;
  }

 private:
  int fd_;
  std::string pending_;
};

int serveStdio(Application& application) {
  // Standard output carries only protocol messages. Anything a library prints
  // there goes to standard error instead.
  const int protocolFd = dup(STDOUT_FILENO);
  if (protocolFd < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
    throw std::runtime_error("cannot redirect standard output");
  }
  FdBuffer buffer(protocolFd);
  std::ostream out(&buffer);
  StdioTransport transport(application.server(), std::cin, out);
  return transport.run([] { return CallContext::stopRequested(); }, [] { std::_Exit(0); });
}

int serveHttp(Application& application, const Options& options) {
  MainThreadQueue queue;
  HttpOptions http;
  http.port = static_cast<unsigned short>(options.port ? options.port : Options::kDefaultPort);
  http.token = options.token.empty() ? generateToken() : options.token;
  HttpTransport transport(application.server(), http,
                          [&queue](const std::function<void()>& fn) { queue.execute(fn); });
  startHttp(transport, options, http.token);
  while (!CallContext::stopRequested()) queue.runOne(std::chrono::milliseconds(200));
  queue.shutdown();
  transport.stop();
  if (!options.tokenFile.empty()) removeTokenFile(options.tokenFile);
  return 0;
}

}  // namespace

int runHeadless(const Options& options) {
  Application application("headless", options);
  installSignalHandlers();
  return options.stdio ? serveStdio(application) : serveHttp(application, options);
}

}  // namespace mcp
