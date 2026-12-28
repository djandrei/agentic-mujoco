// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/protocol/CallContext.h"

#include <atomic>
#include <chrono>
#include <utility>

namespace mcp {

namespace {
std::atomic<bool> g_stop{false};
}  // namespace

CallContext* CallContext::current_ = nullptr;

CallContext::CallContext(CancelFlag cancelFlag, ProgressSink progressSink)
    : outer_(current_), cancelFlag_(std::move(cancelFlag)), progressSink_(std::move(progressSink)) {
  current_ = this;
}

CallContext::~CallContext() { current_ = outer_; }

const std::atomic<bool>* CallContext::cancelFlag() {
  return current_ ? current_->cancelFlag_.get() : nullptr;
}

bool CallContext::isCancelled() {
  if (stopRequested()) return true;
  const auto* flag = cancelFlag();
  return flag && *flag;
}

void CallContext::requestStop() { g_stop = true; }

bool CallContext::stopRequested() { return g_stop; }

void CallContext::reportProgress(double progress, double total) {
  if (!current_ || !current_->progressSink_ || progress <= current_->highest_) return;
  const auto now = std::chrono::steady_clock::now();
  if (now - current_->lastReport_ < std::chrono::seconds(1)) return;
  current_->lastReport_ = now;
  current_->highest_ = progress;
  current_->progressSink_(progress, total);
}

}  // namespace mcp
