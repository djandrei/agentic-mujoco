// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>

namespace mcp {

// What the running tool call can ask of and tell its client. The server makes
// one current while a tool runs; long operations look it up instead of having
// it passed through every layer. For the thread that runs tools only.
class CallContext {
 public:
  using CancelFlag = std::shared_ptr<const std::atomic<bool>>;

  using ProgressSink = std::function<void(double progress, double total)>;

  // `progressSink` is empty when the client did not ask for progress.
  explicit CallContext(CancelFlag cancelFlag, ProgressSink progressSink = nullptr);
  ~CallContext();
  CallContext(const CallContext&) = delete;
  CallContext& operator=(const CallContext&) = delete;

  // Set by the client's notifications/cancelled; null outside a call.
  static const std::atomic<bool>* cancelFlag();
  // True as well once the program is stopping, so that long work ends early.
  static bool isCancelled();
  // Safe to call from a signal handler.
  static void requestStop();
  static bool stopRequested();

  // Tells the client how far the call is. Values that do not go up, and those
  // within a second of the last one or of the start, are left out.
  static void reportProgress(double progress, double total);

 private:
  static CallContext* current_;
  CallContext* outer_;
  CancelFlag cancelFlag_;
  ProgressSink progressSink_;
  std::chrono::steady_clock::time_point lastReport_ = std::chrono::steady_clock::now();
  double highest_ = 0;
};

}  // namespace mcp
