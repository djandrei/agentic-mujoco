// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <mutex>
#include <utility>

namespace mcp {

// Hands work from transport threads to the main thread and waits for it. All
// tool calls run there: OpenGL contexts belong to one thread, and the viewer's
// window can only be used from the main one.
class MainThreadQueue {
 public:
  // `wake` is called on the transport's thread for each new task, for a main
  // thread that waits for something else than this queue.
  explicit MainThreadQueue(std::function<void()> wake = nullptr) : wake_(std::move(wake)) {}

  // Returns without running `fn` once shutdown() was called.
  void execute(const std::function<void()>& fn) {
    std::promise<void> done;
    auto future = done.get_future();
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (stopped_) return;
      tasks_.emplace_back(&fn, &done);
    }
    ready_.notify_one();
    if (wake_) wake_();
    future.wait();
  }

  // Runs at most one waiting task on the calling (main) thread; waits up to
  // `timeout` for one. Returns true if it ran one.
  bool runOne(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait_for(lock, timeout, [&] { return !tasks_.empty(); });
    if (tasks_.empty()) return false;
    auto [fn, done] = tasks_.front();
    tasks_.pop_front();
    lock.unlock();
    (*fn)();
    done->set_value();
    return true;
  }

  void shutdown() {
    const std::lock_guard<std::mutex> lock(mutex_);
    stopped_ = true;
    for (auto& [fn, done] : tasks_) done->set_value();  // release waiting transport threads
    tasks_.clear();
  }

 private:
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<std::pair<const std::function<void()>*, std::promise<void>*>> tasks_;
  bool stopped_ = false;
  std::function<void()> wake_;
};

}  // namespace mcp
