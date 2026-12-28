// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

// Building blocks for the input schemas of the tools.
namespace mcp::args {

using nlohmann::json;

inline json describe(json schema, const std::string& description) {
  if (!description.empty()) schema["description"] = description;
  return schema;
}

inline json text(const std::string& description) {
  return describe(json{{"type", "string"}}, description);
}

inline json choice(const std::vector<std::string>& values, const std::string& description) {
  return describe(json{{"type", "string"}, {"enum", values}}, description);
}

inline json flag(const std::string& description) {
  return describe(json{{"type", "boolean"}}, description);
}

inline json number(const std::string& description, std::optional<double> minimum = std::nullopt,
                   std::optional<double> maximum = std::nullopt) {
  json schema{{"type", "number"}};
  if (minimum) schema["minimum"] = *minimum;
  if (maximum) schema["maximum"] = *maximum;
  return describe(schema, description);
}

inline json integer(const std::string& description, std::optional<int> minimum = std::nullopt,
                    std::optional<int> maximum = std::nullopt) {
  json schema{{"type", "integer"}};
  if (minimum) schema["minimum"] = *minimum;
  if (maximum) schema["maximum"] = *maximum;
  return describe(schema, description);
}

inline json list(const json& items, const std::string& description, int minimum = 0,
                 int maximum = 0) {
  json schema{{"type", "array"}, {"items", items}};
  if (minimum) schema["minItems"] = minimum;
  if (maximum) schema["maxItems"] = maximum;
  return describe(schema, description);
}

inline json numbers(const std::string& description, int count) {
  return list(json{{"type", "number"}}, description, count, count);
}

inline json project() {
  return text("Project folder. Default: the current project, which is the one used last.");
}

inline json object(const json& properties, const std::vector<std::string>& required = {}) {
  json schema{{"type", "object"},
              {"properties", properties.is_null() ? json::object() : properties},
              {"additionalProperties", false}};
  if (!required.empty()) schema["required"] = required;
  return schema;
}

}  // namespace mcp::args
