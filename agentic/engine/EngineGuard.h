// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <mujoco/mujoco.h>

#include <csetjmp>
#include <functional>
#include <string>
#include <type_traits>
#include <utility>

#include "agentic/protocol/Registry.h"

// MuJoCo reports a fatal problem through mju_error, whose handler must not
// return: by default the process exits. guarded() turns such an error into a
// ToolError instead.
//
// The handler leaves the failing call with longjmp, which skips C++ destructors.
// A guarded function may therefore only call MuJoCo's C API and touch plain
// data: nothing with a destructor may be alive inside it. Afterwards, the
// mjModel and mjData it worked on must be treated as damaged and be deleted.
namespace mcp::engine {

struct EngineMessage {
  int level = 0;     // mjtLogLevel
  std::string text;  // subject and body
};

// Sends MuJoCo's log messages to `sink` instead of the console and
// MUJOCO_LOG.TXT. Call once at start. The sink may be called from MuJoCo's own
// worker threads. Fatal errors outside guarded() are written to stderr and end
// the process.
using MessageSink = std::function<void(const EngineMessage&)>;
void installLogHandler(MessageSink sink);

namespace detail {
struct Frame {
  std::jmp_buf target;
  Frame* outer = nullptr;
};
void push(Frame* frame);
void pop(Frame* frame);
// The text of the error that ended the innermost guarded call.
std::string takeError();
}  // namespace detail

template <typename Fn>
void guarded(const char* what, Fn&& fn) {
  static_assert(std::is_trivially_destructible_v<std::remove_reference_t<Fn>>,
                "a guarded function may capture only references and plain values");
  detail::Frame frame;
  detail::push(&frame);
  if (setjmp(frame.target) == 0) {
    fn();
    detail::pop(&frame);
    return;
  }
  detail::pop(&frame);
  throw ToolError(std::string("MuJoCo stopped while ") + what + ": " + detail::takeError());
}

// Deletes data that a failed guarded call may have left in the middle of an
// operation. Null is allowed.
void deleteData(mjData* data);

}  // namespace mcp::engine
