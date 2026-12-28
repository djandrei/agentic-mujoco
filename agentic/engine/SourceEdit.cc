// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/SourceEdit.h"

#include <algorithm>
#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "agentic/tools/ToolArgs.h"

namespace mcp::engine {

namespace {

using Files = std::map<std::string, XmlSource>;

struct Place {
  std::string file;
  int element = -1;
};

struct Step {
  std::string tag;
  std::string name;
  bool named = false;
  int number = 0;  // 0: must be the only one
};

const XmlElement& at(const Files& files, const Place& place) {
  return files.at(place.file).elements()[place.element];
}

std::string describe(const XmlElement& element) {
  for (const char* key : {"name", "class"}) {
    const std::string value = element.value(key);
    if (!value.empty()) return element.tag + " '" + value + "'";
  }
  return element.tag;
}

std::string parentTag(const XmlSource& source, const XmlElement& element) {
  return element.parent < 0 ? "" : source.elements()[element.parent].tag;
}

std::vector<Step> parseTarget(const std::string& target) {
  std::vector<Step> steps;
  size_t begin = 0;
  while (begin <= target.size()) {
    size_t end = target.find(" > ", begin);
    if (end == std::string::npos) end = target.size();
    std::string text = target.substr(begin, end - begin);
    begin = end + 3;
    Step step;
    const size_t hash = text.rfind('#');
    if (hash != std::string::npos && hash + 1 < text.size() &&
        std::all_of(text.begin() + static_cast<std::ptrdiff_t>(hash) + 1, text.end(),
                    [](unsigned char c) { return std::isdigit(c); }) &&
        text.size() - hash < 8) {
      step.number = std::atoi(text.c_str() + hash + 1);
      text.erase(hash);
      if (step.number < 1) throw ToolError("In target '" + target + "': numbers start at 1");
    }
    const size_t colon = text.find(':');
    step.named = colon != std::string::npos;
    if (step.named) step.name = text.substr(colon + 1);
    step.tag = text.substr(0, colon);
    if (step.tag.empty()) {
      throw ToolError("Target '" + target +
                      "' is not understood. Use TAG:NAME, such as joint:shoulder, or steps such as "
                      "body:arm > geom#2");
    }
    steps.push_back(step);
  }
  return steps;
}

bool matches(const XmlSource& source, const XmlElement& element, const Step& step) {
  static const std::vector<std::string> kGroups{"actuator", "sensor", "tendon", "equality",
                                                "contact"};
  const bool group =
      step.named && std::find(kGroups.begin(), kGroups.end(), step.tag) != kGroups.end();
  if (group ? parentTag(source, element) != step.tag : element.tag != step.tag) return false;
  if (!step.named) return true;
  return element.value(element.tag == "default" ? "class" : "name") == step.name;
}

std::string listPlaces(const Files& files, const std::vector<Place>& places) {
  std::string text;
  for (size_t i = 0; i < places.size() && i < 12; ++i) {
    const auto& element = at(files, places[i]);
    text += (i ? ", " : "") + describe(element) + " at " + places[i].file + ":" +
            std::to_string(element.line);
  }
  if (places.size() > 12) text += ", ... (" + std::to_string(places.size()) + " in total)";
  return text;
}

Place find(const Files& files, const Edit& edit) {
  const auto steps = parseTarget(edit.target);
  std::vector<Place> found;
  for (size_t i = 0; i < steps.size(); ++i) {
    std::vector<Place> next;
    if (i == 0) {
      for (const auto& [file, source] : files) {
        if (!edit.file.empty() && file != edit.file) continue;
        for (size_t k = 0; k < source.elements().size(); ++k) {
          if (matches(source, source.elements()[k], steps[0])) {
            next.push_back({file, static_cast<int>(k)});
          }
        }
      }
    } else {
      for (const auto& place : found) {
        const auto& source = files.at(place.file);
        for (int child : at(files, place).children) {
          if (matches(source, source.elements()[child], steps[i])) {
            next.push_back({place.file, child});
          }
        }
      }
    }
    if (i + 1 == steps.size() && edit.line > 0) {
      std::erase_if(next, [&](const Place& p) { return at(files, p).line != edit.line; });
    }
    if (steps[i].number > 0) {
      if (static_cast<int>(next.size()) < steps[i].number) {
        throw ToolError("Target '" + edit.target + "': there are only " +
                        std::to_string(next.size()) + " matches for '" + steps[i].tag + "'" +
                        (next.empty() ? "" : ": " + listPlaces(files, next)));
      }
      next = {next[steps[i].number - 1]};
    }
    if (next.empty()) {
      std::string text = "Nothing in the model's files matches '" + edit.target + "'";
      if (edit.line > 0) text += " on line " + std::to_string(edit.line);
      if (steps[i].named) {
        // the names there are, for a mistyped one
        std::vector<Place> same;
        for (const auto& [file, source] : files) {
          for (size_t k = 0; k < source.elements().size(); ++k) {
            Step any = steps[i];
            const auto& element = source.elements()[k];
            any.name = element.value(element.tag == "default" ? "class" : "name");
            if (!any.name.empty() && matches(source, element, any)) {
              same.push_back({file, static_cast<int>(k)});
            }
          }
        }
        if (!same.empty()) text += ". There are: " + listPlaces(files, same);
      }
      throw ToolError(text);
    }
    found = next;
  }
  if (found.size() > 1) {
    json places = json::array();
    for (const auto& place : found) {
      places.push_back(json{{"file", place.file},
                            {"line", at(files, place).line},
                            {"element", describe(at(files, place))}});
    }
    throw ToolError("Target '" + edit.target + "' could mean " + std::to_string(found.size()) +
                        " elements: " + listPlaces(files, found) +
                        ". Name one, number it with #N, or give its file and line",
                    json{{"candidates", places}});
  }
  return found[0];
}

// The value that the element gets from a default class when it does not set the
// attribute itself, and that class.
std::optional<std::pair<std::string, std::string>> inherited(const Files& files, const Place& place,
                                                             const std::string& attribute) {
  const auto& source = files.at(place.file);
  const auto& element = at(files, place);
  std::string name = element.value("class");
  for (int up = element.parent; name.empty() && up >= 0; up = source.elements()[up].parent) {
    name = source.elements()[up].value("childclass");
  }
  // an unnamed top-level <default> is the class "main"
  for (const auto& [file, defaults] : files) {
    const auto& all = defaults.elements();
    for (size_t i = 0; i < all.size(); ++i) {
      if (all[i].tag != "default") continue;
      const bool top = parentTag(defaults, all[i]) != "default";
      const bool match = name.empty() || name == "main" ? top && (all[i].value("class").empty() ||
                                                                  all[i].value("class") == "main")
                                                        : all[i].value("class") == name;
      if (!match) continue;
      for (int level = static_cast<int>(i); level >= 0 && all[level].tag == "default";
           level = all[level].parent) {
        for (int child : all[level].children) {
          if (all[child].tag != element.tag) continue;
          if (const auto* value = all[child].find(attribute)) {
            const std::string owner = all[level].value("class");
            return std::pair{value->value, owner.empty() ? "main" : owner};
          }
        }
      }
    }
  }
  return std::nullopt;
}

std::vector<std::string> notesFor(const Files& files, const Place& place,
                                  const std::string& attribute, bool present, bool removing) {
  std::vector<std::string> notes;
  const auto& source = files.at(place.file);
  bool isDefault = false;
  for (int up = at(files, place).parent; up >= 0; up = source.elements()[up].parent) {
    const auto& ancestor = source.elements()[up];
    if (ancestor.tag == "replicate") {
      notes.push_back("It is inside <replicate>, so every copy changes.");
    }
    if (ancestor.tag == "default" && !isDefault) {
      isDefault = true;
      const std::string name = ancestor.value("class");
      notes.push_back("This changes every element that uses the default class '" +
                      (name.empty() ? "main" : name) + "'.");
    }
  }
  if (!isDefault && (!present || removing)) {
    if (const auto value = inherited(files, place, attribute)) {
      notes.push_back(std::string(removing ? "The element now takes" : "The element took") +
                      " the value \"" + value->first + "\" from the default class '" +
                      value->second + "'" +
                      (removing ? "." : "; now it has its own, and others keep that one."));
    }
  }
  // files used through <model> are copied into the model once for every <attach>
  for (const auto& [file, other] : files) {
    for (const auto& element : other.elements()) {
      if (element.tag != "model" || element.value("file").empty()) continue;
      const std::string& used = element.value("file");
      if (place.file == used || place.file.ends_with("/" + used)) {
        notes.push_back("'" + place.file + "' is a sub-model: every attached copy changes.");
        return notes;
      }
    }
  }
  return notes;
}

}  // namespace

json EditedAttribute::toJson() const {
  json j{{"file", file}, {"line", line}, {"element", element}, {"attribute", attribute}};
  j["before"] = before ? json(*before) : json(nullptr);
  j["after"] = after ? json(*after) : json(nullptr);
  if (!notes.empty()) j["notes"] = notes;
  return j;
}

EditResult applyEdits(const std::map<std::string, std::string>& texts,
                      const std::vector<Edit>& edits) {
  Files files;
  for (const auto& [file, text] : texts) files.emplace(file, XmlSource(text));
  EditResult result;
  for (const auto& edit : edits) {
    if (!edit.file.empty() && !files.contains(edit.file)) {
      std::string known;
      for (const auto& [file, source] : files) known += (known.empty() ? "" : ", ") + file;
      throw ToolError("'" + edit.file + "' is not a file of this model. It uses: " + known);
    }
    if (edit.attributes.empty()) throw ToolError("Target '" + edit.target + "': nothing to set");
    const Place place = find(files, edit);
    for (const auto& [name, value] : edit.attributes) {
      const auto& element = at(files, place);
      EditedAttribute change;
      change.file = place.file;
      change.line = element.line;
      change.element = describe(element);
      change.attribute = name;
      const auto* old = element.find(name);
      if (old) change.before = old->value;
      change.after = value;
      if (!old && !value) {
        throw ToolError(change.element + " at " + place.file + ":" + std::to_string(element.line) +
                        " has no attribute '" + name + "' to remove");
      }
      change.notes = notesFor(files, place, name, old != nullptr, !value);
      std::string text = files.at(place.file).withAttribute(place.element, name, value);
      result.changes.push_back(std::move(change));
      files.at(place.file) = XmlSource(text);
      result.files[place.file] = std::move(text);
    }
  }
  return result;
}

std::map<std::string, std::string> textsOf(
    const std::map<std::string, std::unique_ptr<XmlSource>>& sources) {
  std::map<std::string, std::string> texts;
  for (const auto& [file, source] : sources) texts[file] = source->text();
  return texts;
}

json editSchema() {
  return args::object(
      {{"target",
        args::text("The element: TAG:NAME such as joint:shoulder, or steps joined by \" > \" such "
                   "as body:arm > geom#2 or default:link > geom. actuator:, sensor:, tendon: and "
                   "equality: find any kind in that section.")},
       {"file", args::text("Look only in this file.")},
       {"line", args::integer("The element starts on this line.", 1)},
       {"set", json{{"type", "object"},
                    {"description",
                     "Attribute names to new values: text, a number, true or false, a list of "
                     "numbers, or null to remove it. In the units of the file."},
                    {"additionalProperties",
                     {{"type", json::array({"string", "number", "boolean", "array", "null"})}}}}}},
      {"target", "set"});
}

std::string attributeText(const json& value) {
  if (value.is_string()) return value.get<std::string>();
  if (value.is_boolean()) return value.get<bool>() ? "true" : "false";
  if (value.is_number()) {
    std::string text = value.dump();  // shortest text that reads back the same
    if (text.ends_with(".0")) text.erase(text.size() - 2);
    return text;
  }
  if (value.is_array()) {
    std::string text;
    for (const auto& item : value) {
      if (!item.is_number()) throw ToolError("A list in an edit may contain only numbers");
      text += (text.empty() ? "" : " ") + attributeText(item);
    }
    return text;
  }
  throw ToolError("An attribute cannot have the value " + value.dump());
}

Edit parseEdit(const json& edit) {
  Edit result;
  result.target = edit["target"].get<std::string>();
  result.file = edit.value("file", "");
  result.line = edit.value("line", 0);
  for (const auto& [name, value] : edit["set"].items()) {
    // names go into the text as they are
    if (name.empty() || !std::all_of(name.begin(), name.end(), [](unsigned char c) {
          return std::isalnum(c) || c == '_' || c == '-' || c == '.';
        })) {
      throw ToolError("'" + name + "' is not an attribute name");
    }
    result.attributes.emplace_back(
        name, value.is_null() ? std::nullopt : std::optional(attributeText(value)));
  }
  return result;
}

}  // namespace mcp::engine
