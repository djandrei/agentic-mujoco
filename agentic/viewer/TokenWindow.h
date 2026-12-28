// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>

#include "agentic/transport/TokenStore.h"
#include "agentic/viewer/Places.h"

namespace mcp {

// "Access tokens": lists, adds and deletes the tokens that clients of this
// viewer use. They last as long as the viewer and are never saved.
class TokenWindow {
 public:
  explicit TokenWindow(Places& places) : places_(places) {}

  void setServer(const std::string& url, std::shared_ptr<TokenStore> tokens);
  // The server's address and the button that opens the window.
  void drawStatus();
  void draw();
  // Whether it shows times that change without any event.
  bool isOpen() const { return open_; }

 private:
  Places& places_;
  std::string url_;
  std::shared_ptr<TokenStore> tokens_;
  bool open_ = false;
  bool showValues_ = false;
  int selected_ = 0;  // id of a token; 0: none
  char label_[64] = "";
};

}  // namespace mcp
