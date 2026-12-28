// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/EngineGuard.h"

#include <mujoco/mujoco.h>

#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <utility>

namespace mcp::engine {

namespace {

std::mutex g_sinkMutex;
MessageSink g_sink;

thread_local detail::Frame* t_frame = nullptr;
// A plain buffer: a string could not be assigned safely right before longjmp.
thread_local char t_error[2048];

void deliver(const mjLogMessage* message) {
  EngineMessage entry;
  entry.level = message->level;
  entry.text = message->subject;
  if (message->body && message->body[0]) entry.text += std::string("\n") + message->body;
  const std::lock_guard<std::mutex> lock(g_sinkMutex);
  if (g_sink) g_sink(entry);
}

void handler(const mjLogMessage* message) {
  if (message->level < mjLOG_WARNING) return;
  deliver(message);
  if (message->level != mjLOG_ERROR) return;
  std::snprintf(t_error, sizeof(t_error), "%s%s%s", message->subject,
                message->body && message->body[0] ? "\n" : "", message->body ? message->body : "");
  if (t_frame) std::longjmp(t_frame->target, 1);
  std::fprintf(stderr, "agentic-mujoco: fatal MuJoCo error: %s\n", t_error);
  std::exit(1);
}

}  // namespace

void installLogHandler(MessageSink sink) {
  {
    const std::lock_guard<std::mutex> lock(g_sinkMutex);
    g_sink = std::move(sink);
  }
  mju_setLogHandler(&handler);
}

void deleteData(mjData* data) {
  if (!data) return;
  // The error skipped the calls that release the stack; AddressSanitizer builds
  // of MuJoCo refuse to free data with an open stack frame.
  data->pstack = 0;
  data->pbase = 0;
  mj_deleteData(data);
}

namespace detail {

void push(Frame* frame) {
  frame->outer = t_frame;
  t_frame = frame;
}

void pop(Frame* frame) { t_frame = frame->outer; }

std::string takeError() { return t_error; }

}  // namespace detail

}  // namespace mcp::engine
