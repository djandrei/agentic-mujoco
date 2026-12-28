// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/Signals.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/ModelInfo.h"
#include "agentic/protocol/CallContext.h"
#include "agentic/tools/ToolArgs.h"

namespace mcp::engine {

namespace {

const std::map<std::string, std::vector<std::string>>& fields() {
  static const std::map<std::string, std::vector<std::string>> kFields{
      {"joint", {"position", "velocity", "acceleration", "force"}},
      {"actuator", {"force", "control", "velocity", "power"}},
      {"sensor", {}},
      {"body", {"z", "x", "y", "speed", "tilt", "contactForce"}},
      {"site", {"z", "x", "y"}},
      {"tendon", {"length", "velocity"}},
      {"equality", {"error"}},
      {"energy", {"total", "kinetic", "potential"}},
      {"contacts", {"count", "maxForce"}}};
  return kFields;
}

std::string joined(const std::vector<std::string>& list) {
  std::string text;
  for (const auto& item : list) text += (text.empty() ? "" : ", ") + item;
  return text;
}

double contactForceOn(const mjModel* m, const mjData* d, int body) {
  double sum = 0;
  for (int i = 0; i < d->ncon; ++i) {
    const mjContact& contact = d->contact[i];
    for (int g : contact.geom) {
      if (g < 0 || m->geom_bodyid[g] != body) continue;
      mjtNum f[6];
      mj_contactForce(m, d, i, f);
      sum += f[0];
    }
  }
  return sum;
}

double equalityError(const mjData* d, int id) {
  double sum = 0;
  for (int i = 0; i < d->nefc; ++i) {
    if (d->efc_type[i] == mjCNSTR_EQUALITY && d->efc_id[i] == id) {
      sum += d->efc_pos[i] * d->efc_pos[i];
    }
  }
  return std::sqrt(sum);
}

using Read = std::function<double(const mjModel*, const mjData*)>;

SignalReader axisOf(const std::string& name, const std::string& field, bool site, int id) {
  const int axis = field[0] - 'x';
  return {name, "m", [=](const mjModel*, const mjData* d) -> double {
            return (site ? d->site_xpos : d->xpos)[3 * id + axis];
          }};
}

void parse(const mjModel* m, const std::string& text, std::vector<SignalReader>* out) {
  size_t split = text.find(':');
  const bool global = split == std::string::npos;
  if (global) split = text.find('.');
  const std::string kind = text.substr(0, split);
  const auto known = fields().find(kind);
  if (split == std::string::npos || known == fields().end()) {
    throw ToolError("Signal '" + text +
                    "' is not understood. Use KIND:NAME.FIELD, such as joint:elbow.position, with "
                    "joint, actuator, sensor, body, site, tendon or equality; or energy.total, "
                    "contacts.count");
  }
  std::string name = text.substr(split + 1), field;
  if (global) {
    field = name;
  } else if (const size_t dot = name.rfind('.'); dot != std::string::npos) {
    const std::string end = name.substr(dot + 1);
    if (std::find(known->second.begin(), known->second.end(), end) != known->second.end()) {
      field = end;
      name.erase(dot);
    }
  }
  if (field.empty() && !known->second.empty()) field = known->second[0];
  if (global &&
      std::find(known->second.begin(), known->second.end(), field) == known->second.end()) {
    throw ToolError("Signal '" + text + "': " + kind + " has " + joined(known->second));
  }

  std::string unit;
  Read read;
  if (kind == "energy") {
    unit = "J";
    read = [field](const mjModel*, const mjData* d) -> double {
      return (field != "kinetic" ? d->energy[0] : 0) + (field != "potential" ? d->energy[1] : 0);
    };
  } else if (kind == "contacts") {
    unit = field == "count" ? "" : "N";
    read = [field](const mjModel* model, const mjData* d) -> double {
      if (field == "count") return d->ncon;
      double most = 0;
      for (int i = 0; i < d->ncon; ++i) {
        mjtNum f[6];
        mj_contactForce(model, d, i, f);
        most = std::max(most, static_cast<double>(f[0]));
      }
      return most;
    };
  } else if (kind == "sensor") {
    int first = 0, count = -1;
    if (name.ends_with(']') && mj_name2id(m, mjOBJ_SENSOR, name.c_str()) < 0) {
      const size_t open = name.rfind('[');
      if (open != std::string::npos) {
        first = std::atoi(name.c_str() + open + 1);
        count = 1;
        name.erase(open);
      }
    }
    const int id = findId(m, mjOBJ_SENSOR, name);
    const int size = m->sensor_dim[id];
    if (first < 0 || first >= size) {
      throw ToolError("Sensor '" + name + "' has " + std::to_string(size) + " numbers, from [0]");
    }
    if (count < 0) count = size;
    for (int i = first; i < first + count; ++i) {
      const int address = m->sensor_adr[id] + i;
      out->push_back({"sensor:" + name + (size > 1 ? "[" + std::to_string(i) + "]" : ""), "",
                      [address](const mjModel*, const mjData* d) -> double {
                        return d->sensordata[address];
                      }});
    }
    return;
  } else if (kind == "joint") {
    const int id = findId(m, mjOBJ_JOINT, name);
    const bool hinge = m->jnt_type[id] == mjJNT_HINGE;
    if (!hinge && m->jnt_type[id] != mjJNT_SLIDE) {
      throw ToolError("Joint '" + name + "' is a " + jointTypeName(m->jnt_type[id]) +
                      " joint, which is not a single number; use body:" +
                      nameOf(m, mjOBJ_BODY, m->jnt_bodyid[id]) + ".z and so on");
    }
    const int q = m->jnt_qposadr[id], v = m->jnt_dofadr[id];
    if (field == "position") {
      unit = hinge ? "rad" : "m";
      read = [q](const mjModel*, const mjData* d) -> double { return d->qpos[q]; };
    } else if (field == "velocity") {
      unit = hinge ? "rad/s" : "m/s";
      read = [v](const mjModel*, const mjData* d) -> double { return d->qvel[v]; };
    } else if (field == "acceleration") {
      unit = hinge ? "rad/s2" : "m/s2";
      read = [v](const mjModel*, const mjData* d) -> double { return d->qacc[v]; };
    } else {
      unit = hinge ? "N m" : "N";
      read = [v](const mjModel*, const mjData* d) -> double { return d->qfrc_actuator[v]; };
    }
  } else if (kind == "actuator") {
    const int id = findId(m, mjOBJ_ACTUATOR, name);
    const int c = controlOf(m, id), o = outputOf(m, id);
    if (field == "force") {
      read = [o](const mjModel*, const mjData* d) -> double { return d->actuator_force[o]; };
    } else if (field == "control") {
      read = [c](const mjModel*, const mjData* d) -> double { return d->ctrl[c]; };
    } else if (field == "velocity") {
      read = [o](const mjModel*, const mjData* d) -> double { return d->actuator_velocity[o]; };
    } else {
      unit = "W";
      read = [o](const mjModel*, const mjData* d) -> double {
        return d->actuator_force[o] * d->actuator_velocity[o];
      };
    }
  } else if (kind == "tendon") {
    const int id = findId(m, mjOBJ_TENDON, name);
    unit = field == "length" ? "m" : "m/s";
    read = [id, field](const mjModel*, const mjData* d) -> double {
      return field == "length" ? d->ten_length[id] : d->ten_velocity[id];
    };
  } else if (kind == "equality") {
    const int id = findId(m, mjOBJ_EQUALITY, name);
    unit = m->eq_type[id] == mjEQ_CONNECT ? "m" : "";
    read = [id](const mjModel*, const mjData* d) { return equalityError(d, id); };
  } else {
    const bool site = kind == "site";
    const int id = findId(m, site ? mjOBJ_SITE : mjOBJ_BODY, name);
    if (field.size() == 1) {
      out->push_back(axisOf(kind + ":" + name + "." + field, field, site, id));
      return;
    }
    if (field == "speed") {
      unit = "m/s";
      read = [id](const mjModel* model, const mjData* d) -> double {
        mjtNum velocity[6];
        mj_objectVelocity(model, d, mjOBJ_BODY, id, velocity, 0);
        return mju_norm3(velocity + 3);
      };
    } else if (field == "tilt") {
      // the angle between the z axis of the body and up
      unit = "rad";
      read = [id](const mjModel*, const mjData* d) -> double {
        return std::acos(std::clamp<double>(d->xmat[9 * id + 8], -1, 1));
      };
    } else {
      unit = "N";
      read = [id](const mjModel* model, const mjData* d) { return contactForceOn(model, d, id); };
    }
  }
  out->push_back({global ? kind + "." + field : kind + ":" + name + "." + field, unit, read});
}

}  // namespace

std::vector<SignalReader> parseSignals(const mjModel* m, const json& names) {
  std::vector<SignalReader> signals;
  if (names.is_array() && !names.empty()) {
    for (const auto& name : names) parse(m, name.get<std::string>(), &signals);
    return signals;
  }
  for (int i = 0; i < m->njnt && signals.size() < 8; ++i) {
    if (m->jnt_type[i] == mjJNT_HINGE || m->jnt_type[i] == mjJNT_SLIDE) {
      parse(m, "joint:" + nameOf(m, mjOBJ_JOINT, i) + ".position", &signals);
    } else if (m->jnt_type[i] == mjJNT_FREE) {
      parse(m, "body:" + nameOf(m, mjOBJ_BODY, m->jnt_bodyid[i]) + ".z", &signals);
    }
  }
  if (signals.empty()) throw ToolError("Nothing in this model moves; name the signals to read");
  return signals;
}

SignalTable readSignals(const Run& run, const std::vector<SignalReader>& signals, double from,
                        double to) {
  SignalTable table;
  table.values.resize(signals.size());
  const mjModel* m = run.model();
  const DataPtr data = makeData(m);
  for (size_t i = 0; i < run.samples(); ++i) {
    if (run.times[i] < from - 1e-9 || run.times[i] > to + 1e-9) continue;
    if (i % 64 == 0 && CallContext::isCancelled()) throw ToolError("Cancelled");
    run.restore(data.get(), i);
    table.times.push_back(run.times[i]);
    for (size_t k = 0; k < signals.size(); ++k) {
      table.values[k].push_back(signals[k].read(m, data.get()));
    }
  }
  if (table.times.empty()) {
    throw ToolError("The run has no data between " + number(from).dump() + " and " +
                    number(to).dump() + " s; it covers 0 to " + number(run.times.back()).dump() +
                    " s");
  }
  return table;
}

json statistics(const SignalReader& signal, const SignalTable& table, size_t index) {
  const auto& values = table.values[index];
  const auto low = std::min_element(values.begin(), values.end());
  const auto high = std::max_element(values.begin(), values.end());
  double sum = 0;
  for (double v : values) sum += v;
  json j{{"signal", signal.name},
         {"min", number(*low)},
         {"minAtS", number(table.times[static_cast<size_t>(low - values.begin())])},
         {"max", number(*high)},
         {"maxAtS", number(table.times[static_cast<size_t>(high - values.begin())])},
         {"mean", number(sum / static_cast<double>(values.size()))},
         {"last", number(values.back())}};
  if (!signal.unit.empty()) j["unit"] = signal.unit;
  return j;
}

json crossings(const SignalTable& table, size_t index, double value, size_t most) {
  const auto& values = table.values[index];
  std::vector<double> rising, falling;
  double before = 0;     // the last difference that was not zero
  double reached = NAN;  // when the signal got to the value, while it stays there
  for (size_t i = 0; i < values.size(); ++i) {
    const double now = values[i] - value;
    if (now == 0) {
      if (std::isnan(reached)) reached = table.times[i];
      continue;
    }
    if (before * now < 0) {
      const double at = !std::isnan(reached)
                            ? reached
                            : table.times[i - 1] +
                                  (table.times[i] - table.times[i - 1]) * before / (before - now);
      (now > 0 ? rising : falling).push_back(at);
    }
    before = now;
    reached = NAN;
  }

  json j{{"value", number(value)}};
  double span = 0;
  size_t periods = 0;
  const auto add = [&](const std::string& name, const std::vector<double>& times) {
    j[name + "Count"] = times.size();
    j[name + "S"] = json::array();
    for (size_t i = 0; i < std::min(most, times.size()); ++i) {
      j[name + "S"].push_back(number(times[i]));
    }
    if (times.size() < 2) return;
    span += times.back() - times.front();
    periods += times.size() - 1;
  };
  add("rising", rising);
  add("falling", falling);
  if (periods) j["periodS"] = number(span / static_cast<double>(periods));
  return j;
}

json signalsSchema(const std::string& description) {
  return args::list(
      args::text(""),
      description +
          " Names: joint:NAME.position|velocity|acceleration|force, "
          "actuator:NAME.force|control|velocity|power, sensor:NAME or sensor:NAME[i], "
          "body:NAME.x|y|z|speed|tilt|contactForce, site:NAME.x|y|z, tendon:NAME.length|velocity, "
          "equality:NAME.error, energy.total|kinetic|potential, contacts.count|maxForce.",
      0, 40);
}

}  // namespace mcp::engine
