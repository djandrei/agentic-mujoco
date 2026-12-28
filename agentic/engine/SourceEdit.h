// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "agentic/engine/ProjectFiles.h"
#include "agentic/engine/XmlSource.h"
#include "agentic/protocol/Registry.h"

// Changing attributes in the text of model files, leaving every other byte as
// it was. Used by model_set, and by design_sweep on copies in memory.
//
// An element is named by a target: steps joined by " > ". Each step is
// TAG[:NAME][#N], where N counts from 1 among the matches. The first step is
// found anywhere, the next ones are children of the one before:
//
//   joint:shoulder            the joint named shoulder
//   body:arm > geom#2         the second geom that is written in body arm
//   default:link > geom       what the default class "link" says about geoms
//   compiler                  the only compiler element
//   actuator:lift             the actuator lift, whatever its tag
//   sensor:force, tendon:rope, equality:grip     likewise
namespace mcp::engine {

struct Edit {
  std::string target;
  std::string file;  // looks only here; empty: in every file of the model
  int line = 0;      // the element must start on this line; 0: anywhere
  // values to write; nullopt removes the attribute
  std::vector<std::pair<std::string, std::optional<std::string>>> attributes;
};

struct EditedAttribute {
  std::string file;
  int line = 0;
  std::string element;  // such as "joint 'shoulder'"
  std::string attribute;
  std::optional<std::string> before;
  std::optional<std::string> after;
  std::vector<std::string> notes;  // what else this affects

  json toJson() const;
};

struct EditResult {
  Overlay files;  // the new texts, by path
  std::vector<EditedAttribute> changes;
};

// Applies the edits in order. `texts` holds the files of the model. Throws
// ToolError, listing the candidates, when a target is not exactly one element.
EditResult applyEdits(const std::map<std::string, std::string>& texts,
                      const std::vector<Edit>& edits);

std::map<std::string, std::string> textsOf(
    const std::map<std::string, std::unique_ptr<XmlSource>>& sources);

// JSON forms of edits, as tools take them: {"target", "file", "line", "set"}.
json editSchema();
Edit parseEdit(const json& edit);
// A value of an edit as attribute text: numbers in full precision, lists joined
// by spaces.
std::string attributeText(const json& value);

}  // namespace mcp::engine
