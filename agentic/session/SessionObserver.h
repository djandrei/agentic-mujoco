// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

namespace mcp {

class EngineSession;
struct Change;
struct FileChange;

// Receives what happens in a session, so that a viewer can mirror it. All
// calls are made on the thread that runs the tools (the main thread), after
// the session's own state has been updated.
class SessionObserver {
 public:
  virtual ~SessionObserver() = default;

  // After any change to the project's files. `content` is set when a text file
  // was written.
  virtual void filesChanged(EngineSession& /*session*/, const Change& /*change*/,
                            const FileChange* /*content*/) {}
};

}  // namespace mcp
