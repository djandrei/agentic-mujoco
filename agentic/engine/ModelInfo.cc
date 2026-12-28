// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/ModelInfo.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace mcp::engine {

namespace {

const std::vector<std::pair<std::string, int>>& objectTypes() {
  static const std::vector<std::pair<std::string, int>> kTypes{
      {"body", mjOBJ_BODY},     {"joint", mjOBJ_JOINT},       {"geom", mjOBJ_GEOM},
      {"site", mjOBJ_SITE},     {"actuator", mjOBJ_ACTUATOR}, {"sensor", mjOBJ_SENSOR},
      {"tendon", mjOBJ_TENDON}, {"equality", mjOBJ_EQUALITY}, {"camera", mjOBJ_CAMERA},
      {"light", mjOBJ_LIGHT},   {"mesh", mjOBJ_MESH},         {"material", mjOBJ_MATERIAL},
      {"keyframe", mjOBJ_KEY}};
  return kTypes;
}

const char* typeName(int type) {
  for (const auto& [name, value] : objectTypes()) {
    if (value == type) return name.c_str();
  }
  return "object";
}

int countOf(const mjModel* m, int type) {
  switch (type) {
    case mjOBJ_BODY:
      return m->nbody;
    case mjOBJ_JOINT:
      return m->njnt;
    case mjOBJ_GEOM:
      return m->ngeom;
    case mjOBJ_SITE:
      return m->nsite;
    case mjOBJ_ACTUATOR:
      return m->nactuator;
    case mjOBJ_SENSOR:
      return m->nsensor;
    case mjOBJ_TENDON:
      return m->ntendon;
    case mjOBJ_EQUALITY:
      return m->neq;
    case mjOBJ_CAMERA:
      return m->ncam;
    case mjOBJ_LIGHT:
      return m->nlight;
    case mjOBJ_MESH:
      return m->nmesh;
    case mjOBJ_MATERIAL:
      return m->nmat;
    case mjOBJ_KEY:
      return m->nkey;
    default:
      return 0;
  }
}

// How far the shape of a geom reaches in a direction, from its centre.
double reach(const mjModel* m, const mjData* d, int geom, int axis) {
  const mjtNum* r = d->geom_xmat + 9 * geom;
  const mjtNum* s = m->geom_size + 3 * geom;
  const double x = r[3 * axis], y = r[3 * axis + 1], z = r[3 * axis + 2];
  switch (m->geom_type[geom]) {
    case mjGEOM_SPHERE:
      return s[0];
    case mjGEOM_CAPSULE:
      return s[0] + std::abs(z) * s[1];
    case mjGEOM_ELLIPSOID:
      return std::sqrt(x * x * s[0] * s[0] + y * y * s[1] * s[1] + z * z * s[2] * s[2]);
    case mjGEOM_CYLINDER:
      return std::hypot(x, y) * s[0] + std::abs(z) * s[1];
    default:
      return std::abs(x) * s[0] + std::abs(y) * s[1] + std::abs(z) * s[2];
  }
}

json names(const mjModel* m, int type, int begin, int count) {
  json list = json::array();
  for (int i = begin; i < begin + count; ++i) list.push_back(nameOf(m, type, i));
  return list;
}

const char* transmissionName(int type) {
  switch (type) {
    case mjTRN_JOINT:
      return "joint";
    case mjTRN_JOINTINPARENT:
      return "jointinparent";
    case mjTRN_SLIDERCRANK:
      return "slidercrank";
    case mjTRN_TENDON:
      return "tendon";
    case mjTRN_SITE:
      return "site";
    case mjTRN_BODY:
      return "body";
    default:
      return "undefined";
  }
}

json actuatorSummary(const mjModel* m, int id) {
  json j{{"name", nameOf(m, mjOBJ_ACTUATOR, id)}};
  const int type = m->actuator_trntype[id];
  j["drives"] = transmissionName(type);
  const int target = m->actuator_trnid[2 * id];
  if (type == mjTRN_JOINT || type == mjTRN_JOINTINPARENT) {
    j["target"] = nameOf(m, mjOBJ_JOINT, target);
  } else if (type == mjTRN_TENDON) {
    j["target"] = nameOf(m, mjOBJ_TENDON, target);
  } else if (type == mjTRN_SITE) {
    j["target"] = nameOf(m, mjOBJ_SITE, target);
  } else if (type == mjTRN_BODY) {
    j["target"] = nameOf(m, mjOBJ_BODY, target);
  }
  if (m->actuator_ctrllimited[m->actuator_ctrladr[id]]) {
    j["ctrlRange"] = numbers(m->actuator_ctrlrange + 2 * m->actuator_ctrladr[id], 2);
  }
  if (m->actuator_forcelimited[id]) {
    j["forceRange"] = numbers(m->actuator_forcerange + 2 * id, 2);
  }
  return j;
}

json jointJson(const mjModel* m, int id) {
  json j{{"name", nameOf(m, mjOBJ_JOINT, id)}, {"type", jointTypeName(m->jnt_type[id])}};
  const bool hinge = m->jnt_type[id] == mjJNT_HINGE;
  if (hinge || m->jnt_type[id] == mjJNT_SLIDE) {
    j["axis"] = numbers(m->jnt_axis + 3 * id, 3);
    if (m->jnt_limited[id]) {
      j[hinge ? "rangeRad" : "rangeM"] = numbers(m->jnt_range + 2 * id, 2);
    } else {
      j["limited"] = false;
    }
  }
  return j;
}

json geomJson(const mjModel* m, int id) {
  json j{{"name", nameOf(m, mjOBJ_GEOM, id)}, {"type", geomTypeName(m->geom_type[id])}};
  if (m->geom_type[id] == mjGEOM_MESH) {
    j["mesh"] = nameOf(m, mjOBJ_MESH, m->geom_dataid[id]);
  } else {
    j["sizeM"] = numbers(m->geom_size + 3 * id, 3);
  }
  if (!m->geom_contype[id] && !m->geom_conaffinity[id]) j["collides"] = false;
  return j;
}

}  // namespace

const std::vector<std::string>& objectTypeNames() {
  static const std::vector<std::string> kNames = [] {
    std::vector<std::string> list;
    for (const auto& [name, value] : objectTypes()) list.push_back(name);
    return list;
  }();
  return kNames;
}

int objectType(const std::string& name) {
  for (const auto& [text, value] : objectTypes()) {
    if (text == name) return value;
  }
  throw ToolError("Unknown object type '" + name + "'");
}

const char* geomTypeName(int type) {
  switch (type) {
    case mjGEOM_PLANE:
      return "plane";
    case mjGEOM_HFIELD:
      return "hfield";
    case mjGEOM_SPHERE:
      return "sphere";
    case mjGEOM_CAPSULE:
      return "capsule";
    case mjGEOM_ELLIPSOID:
      return "ellipsoid";
    case mjGEOM_CYLINDER:
      return "cylinder";
    case mjGEOM_BOX:
      return "box";
    case mjGEOM_MESH:
      return "mesh";
    case mjGEOM_SDF:
      return "sdf";
    default:
      return "other";
  }
}

const char* jointTypeName(int type) {
  switch (type) {
    case mjJNT_FREE:
      return "free";
    case mjJNT_BALL:
      return "ball";
    case mjJNT_SLIDE:
      return "slide";
    default:
      return "hinge";
  }
}

std::string nameOf(const mjModel* m, int type, int id) {
  const char* name = mj_id2name(m, type, id);
  return name && *name ? name : "#" + std::to_string(id);
}

std::string describe(const mjModel* m, int type, int id) {
  const char* name = mj_id2name(m, type, id);
  std::string text = typeName(type);
  if (name && *name) return text + " '" + name + "'";
  text += " #" + std::to_string(id);
  int body = -1;
  if (type == mjOBJ_GEOM) body = m->geom_bodyid[id];
  if (type == mjOBJ_JOINT) body = m->jnt_bodyid[id];
  if (type == mjOBJ_SITE) body = m->site_bodyid[id];
  if (body >= 0) text += " of body '" + nameOf(m, mjOBJ_BODY, body) + "'";
  return text;
}

int findId(const mjModel* m, int type, const std::string& name) {
  const int count = countOf(m, type);
  const int id = mj_name2id(m, type, name.c_str());
  if (id >= 0) return id;
  if (name.size() > 1 && name[0] == '#') {
    char* end = nullptr;
    const long index = std::strtol(name.c_str() + 1, &end, 10);
    if (!*end && index >= 0 && index < count) return static_cast<int>(index);
  }
  std::string text = "There is no " + std::string(typeName(type)) + " '" + name + "'. ";
  if (!count) throw ToolError(text + "The model has none.");
  text += "There are: ";
  for (int i = 0; i < count && i < 40; ++i) text += (i ? ", " : "") + nameOf(m, type, i);
  if (count > 40) text += ", ... (" + std::to_string(count) + " in total)";
  throw ToolError(text);
}

json number(double value) {
  if (!std::isfinite(value)) return nullptr;
  if (std::abs(value) < 1e-12) return 0.0;  // rounding noise
  char text[40];
  std::snprintf(text, sizeof(text), "%.6g", value);
  return std::strtod(text, nullptr);
}

json numbers(const mjtNum* values, int count) {
  json list = json::array();
  for (int i = 0; i < count; ++i) list.push_back(number(values[i]));
  return list;
}

json poseSchema(const std::string& description) {
  return json{
      {"type", "object"},
      {"description", description},
      {"properties",
       {{"key", {{"type", "string"}, {"description", "Name of a keyframe in the model."}}},
        {"joints",
         {{"type", "object"},
          {"description",
           "Joint name to value: radians for a hinge, metres for a slide, [w,x,y,z] for a ball, "
           "[x,y,z,w,x,y,z] for a free joint. Joints left out keep their value."},
          {"additionalProperties", {{"type", json::array({"number", "array"})}}}}}}},
      {"additionalProperties", false}};
}

void setPose(const mjModel* m, mjData* d, const json& pose) {
  mj_resetData(m, d);
  if (pose.is_object() && pose.contains("key")) {
    mj_resetDataKeyframe(m, d, findId(m, mjOBJ_KEY, pose["key"].get<std::string>()));
  }
  if (pose.is_object() && pose.contains("joints")) {
    for (const auto& [name, value] : pose["joints"].items()) {
      const int joint = findId(m, mjOBJ_JOINT, name);
      static constexpr int kSizes[] = {7, 4, 1, 1};
      const int size = kSizes[m->jnt_type[joint]];
      const json list = value.is_array() ? value : json::array({value});
      if (static_cast<int>(list.size()) != size ||
          !std::all_of(list.begin(), list.end(), [](const json& v) { return v.is_number(); })) {
        throw ToolError("Joint '" + name + "' (" + jointTypeName(m->jnt_type[joint]) + ") takes " +
                        std::to_string(size) + (size == 1 ? " number" : " numbers"));
      }
      mjtNum* q = d->qpos + m->jnt_qposadr[joint];
      for (int i = 0; i < size; ++i) q[i] = list[i].get<double>();
      if (size >= 4) mju_normalize4(q + size - 4);
    }
  }
  guarded("computing the pose", [&] { mj_forward(m, d); });
}

void Bounds::add(const double point[3]) {
  for (int i = 0; i < 3; ++i) {
    min[i] = empty ? point[i] : std::min(min[i], point[i]);
    max[i] = empty ? point[i] : std::max(max[i], point[i]);
  }
  empty = false;
}

void Bounds::add(const Bounds& other) {
  if (other.empty) return;
  add(other.min.data());
  add(other.max.data());
}

json Bounds::toJson() const {
  if (empty) return nullptr;
  json j;
  for (int i = 0; i < 3; ++i) {
    j["minM"].push_back(number(min[i]));
    j["maxM"].push_back(number(max[i]));
    j["sizeM"].push_back(number(max[i] - min[i]));
  }
  return j;
}

Bounds geomBounds(const mjModel* m, const mjData* d, int geom) {
  Bounds bounds;
  const int type = m->geom_type[geom];
  if (type == mjGEOM_PLANE) return bounds;
  const mjtNum* at = d->geom_xpos + 3 * geom;
  const mjtNum* rotation = d->geom_xmat + 9 * geom;
  if (type == mjGEOM_MESH) {
    const int mesh = m->geom_dataid[geom];
    for (int i = 0; i < m->mesh_vertnum[mesh]; ++i) {
      const float* v = m->mesh_vert + 3 * (m->mesh_vertadr[mesh] + i);
      double point[3];
      for (int k = 0; k < 3; ++k) {
        point[k] = at[k] + rotation[3 * k] * v[0] + rotation[3 * k + 1] * v[1] +
                   rotation[3 * k + 2] * v[2];
      }
      bounds.add(point);
    }
    return bounds;
  }
  if (type == mjGEOM_HFIELD || type == mjGEOM_SDF) {
    const mjtNum* box = m->geom_aabb + 6 * geom;
    for (int corner = 0; corner < 8; ++corner) {
      double local[3], point[3];
      for (int k = 0; k < 3; ++k) local[k] = box[k] + ((corner >> k) & 1 ? 1 : -1) * box[3 + k];
      for (int k = 0; k < 3; ++k) {
        point[k] = at[k] + rotation[3 * k] * local[0] + rotation[3 * k + 1] * local[1] +
                   rotation[3 * k + 2] * local[2];
      }
      bounds.add(point);
    }
    return bounds;
  }
  double low[3], high[3];
  for (int k = 0; k < 3; ++k) {
    const double r = reach(m, d, geom, k);
    low[k] = at[k] - r;
    high[k] = at[k] + r;
  }
  bounds.add(low);
  bounds.add(high);
  return bounds;
}

bool inSubtree(const mjModel* m, int body, int root) {
  while (body > root) body = m->body_parentid[body];
  return body == root;
}

Bounds bodyBounds(const mjModel* m, const mjData* d, int body, bool subtree) {
  Bounds bounds;
  for (int i = 0; i < m->ngeom; ++i) {
    const int owner = m->geom_bodyid[i];
    if (owner != body && !(subtree && inSubtree(m, owner, body))) continue;
    bounds.add(geomBounds(m, d, i));
  }
  return bounds;
}

MassProperties massOf(const mjModel* m, const mjData* d, int root) {
  MassProperties result;
  for (int i = root; i < m->nbody; ++i) {
    if (!inSubtree(m, i, root)) continue;
    result.mass += m->body_mass[i];
    for (int k = 0; k < 3; ++k) result.com[k] += m->body_mass[i] * d->xipos[3 * i + k];
  }
  if (result.mass <= 0) return result;
  for (double& x : result.com) x /= result.mass;
  for (int i = root; i < m->nbody; ++i) {
    if (!inSubtree(m, i, root)) continue;
    const mjtNum* r = d->ximat + 9 * i;
    double offset[3], squared = 0;
    for (int k = 0; k < 3; ++k) {
      offset[k] = d->xipos[3 * i + k] - result.com[k];
      squared += offset[k] * offset[k];
    }
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        double value = 0;
        for (int k = 0; k < 3; ++k)
          value += r[3 * a + k] * m->body_inertia[3 * i + k] * r[3 * b + k];
        value += m->body_mass[i] * ((a == b ? squared : 0) - offset[a] * offset[b]);
        result.inertia[3 * a + b] += value;
      }
    }
  }
  return result;
}

json contactList(const mjModel* m, const mjData* d, int limit, bool overlapsOnly) {
  std::vector<int> order;
  for (int i = 0; i < d->ncon; ++i) {
    if (!overlapsOnly || d->contact[i].dist < 0) order.push_back(i);
  }
  std::stable_sort(order.begin(), order.end(),
                   [&](int a, int b) { return d->contact[a].dist < d->contact[b].dist; });
  // one entry for each pair of geoms, at its deepest point
  json list = json::array();
  std::set<std::pair<int, int>> seen;
  for (int i : order) {
    const mjContact& contact = d->contact[i];
    if (contact.geom[0] < 0 || contact.geom[1] < 0) continue;
    if (!seen.insert({contact.geom[0], contact.geom[1]}).second) continue;
    if (static_cast<int>(list.size()) >= limit) break;
    mjtNum force[6] = {0};
    mj_contactForce(m, d, i, force);
    list.push_back(json{{"a", describe(m, mjOBJ_GEOM, contact.geom[0])},
                        {"b", describe(m, mjOBJ_GEOM, contact.geom[1])},
                        {"bodyA", nameOf(m, mjOBJ_BODY, m->geom_bodyid[contact.geom[0]])},
                        {"bodyB", nameOf(m, mjOBJ_BODY, m->geom_bodyid[contact.geom[1]])},
                        {"depthM", number(-contact.dist)},
                        {"positionM", numbers(contact.pos, 3)},
                        {"normalForceN", number(force[0])}});
  }
  return list;
}

std::string sourceOf(const Sources& sources, const std::string& type, const std::string& name) {
  static const std::map<std::string, std::set<std::string>> kParents{{"actuator", {"actuator"}},
                                                                     {"sensor", {"sensor"}},
                                                                     {"tendon", {"tendon"}},
                                                                     {"equality", {"equality"}}};
  if (name.empty() || name[0] == '#') return "";
  for (const auto& [file, source] : sources) {
    for (const auto& element : source->elements()) {
      if (element.value("name") != name) continue;
      const auto parent = kParents.find(type);
      const std::string parentTag =
          element.parent >= 0 ? source->elements()[element.parent].tag : "";
      const std::string tag = type == "keyframe"                        ? "key"
                              : type == "body" && element.tag == "link" ? "link"
                                                                        : type;
      const bool matches =
          parent != kParents.end() ? parent->second.contains(parentTag) : element.tag == tag;
      if (matches) return file + ":" + std::to_string(element.line);
    }
  }
  return "";
}

json treeJson(const Compiled& compiled, int root, int maxBodies) {
  const mjModel* m = compiled.model.get();
  json bodies = json::array();
  int left = 0;
  for (int i = root; i < m->nbody; ++i) {
    if (!inSubtree(m, i, root)) continue;
    if (static_cast<int>(bodies.size()) >= maxBodies) {
      ++left;
      continue;
    }
    json body{{"name", nameOf(m, mjOBJ_BODY, i)}};
    if (i) {
      body["parent"] = nameOf(m, mjOBJ_BODY, m->body_parentid[i]);
      body["massKg"] = number(m->body_mass[i]);
    }
    const std::string source = sourceOf(compiled.sources, "body", nameOf(m, mjOBJ_BODY, i));
    if (!source.empty()) body["source"] = source;
    for (int k = 0; k < m->body_jntnum[i]; ++k) {
      body["joints"].push_back(jointJson(m, m->body_jntadr[i] + k));
    }
    for (int k = 0; k < m->body_geomnum[i]; ++k) {
      body["geoms"].push_back(geomJson(m, m->body_geomadr[i] + k));
    }
    for (int k = 0; k < m->nsite; ++k) {
      if (m->site_bodyid[k] == i) body["sites"].push_back(nameOf(m, mjOBJ_SITE, k));
    }
    bodies.push_back(body);
  }
  json result{{"file", compiled.file}, {"bodies", bodies}};
  if (left) result["bodiesLeftOut"] = left;
  if (root == 0) {
    json actuators = json::array();
    for (int i = 0; i < m->nactuator; ++i) actuators.push_back(actuatorSummary(m, i));
    result["actuators"] = actuators;
    result["sensors"] = names(m, mjOBJ_SENSOR, 0, m->nsensor);
    result["tendons"] = names(m, mjOBJ_TENDON, 0, m->ntendon);
    result["equalities"] = names(m, mjOBJ_EQUALITY, 0, m->neq);
    result["keyframes"] = names(m, mjOBJ_KEY, 0, m->nkey);
    result["cameras"] = names(m, mjOBJ_CAMERA, 0, m->ncam);
    result["meshes"] = names(m, mjOBJ_MESH, 0, m->nmesh);
  }
  return result;
}

json elementJson(const Compiled& compiled, const std::string& type, const std::string& name) {
  const mjModel* m = compiled.model.get();
  const int kind = objectType(type);
  const int id = findId(m, kind, name);
  json j{{"type", type}, {"name", nameOf(m, kind, id)}, {"id", id}};
  const std::string source = sourceOf(compiled.sources, type, nameOf(m, kind, id));
  if (!source.empty()) j["source"] = source;
  json p;
  switch (kind) {
    case mjOBJ_BODY:
      p["parent"] = nameOf(m, mjOBJ_BODY, m->body_parentid[id]);
      p["posM"] = numbers(m->body_pos + 3 * id, 3);
      p["quat"] = numbers(m->body_quat + 4 * id, 4);
      p["massKg"] = number(m->body_mass[id]);
      p["subtreeMassKg"] = number(m->body_subtreemass[id]);
      p["comM"] = numbers(m->body_ipos + 3 * id, 3);
      p["principalInertiaKgM2"] = numbers(m->body_inertia + 3 * id, 3);
      p["gravityCompensation"] = number(m->body_gravcomp[id]);
      p["joints"] = names(m, mjOBJ_JOINT, m->body_jntadr[id], m->body_jntnum[id]);
      p["geoms"] = names(m, mjOBJ_GEOM, m->body_geomadr[id], m->body_geomnum[id]);
      break;
    case mjOBJ_JOINT: {
      p = jointJson(m, id);
      p["type"] = jointTypeName(m->jnt_type[id]);
      p["body"] = nameOf(m, mjOBJ_BODY, m->jnt_bodyid[id]);
      p["posM"] = numbers(m->jnt_pos + 3 * id, 3);
      p["stiffness"] = number(m->jnt_stiffness[id]);
      const int dof = m->jnt_dofadr[id];
      p["damping"] = number(m->dof_damping[dof]);
      p["frictionLoss"] = number(m->dof_frictionloss[dof]);
      p["armature"] = number(m->dof_armature[dof]);
      if (m->jnt_actfrclimited[id]) {
        p["actuatorForceRange"] = numbers(m->jnt_actfrcrange + 2 * id, 2);
      }
      json drivers = json::array();
      for (int i = 0; i < m->nactuator; ++i) {
        if (m->actuator_trntype[i] == mjTRN_JOINT && m->actuator_trnid[2 * i] == id) {
          drivers.push_back(nameOf(m, mjOBJ_ACTUATOR, i));
        }
      }
      p["actuators"] = drivers;
      p.erase("name");
      break;
    }
    case mjOBJ_GEOM:
      p = geomJson(m, id);
      p.erase("name");
      p["body"] = nameOf(m, mjOBJ_BODY, m->geom_bodyid[id]);
      p["posM"] = numbers(m->geom_pos + 3 * id, 3);
      p["quat"] = numbers(m->geom_quat + 4 * id, 4);
      p["friction"] = numbers(m->geom_friction + 3 * id, 3);
      p["contype"] = m->geom_contype[id];
      p["conaffinity"] = m->geom_conaffinity[id];
      p["group"] = m->geom_group[id];
      p["marginM"] = number(m->geom_margin[id]);
      if (m->geom_matid[id] >= 0) p["material"] = nameOf(m, mjOBJ_MATERIAL, m->geom_matid[id]);
      break;
    case mjOBJ_SITE:
      p["body"] = nameOf(m, mjOBJ_BODY, m->site_bodyid[id]);
      p["posM"] = numbers(m->site_pos + 3 * id, 3);
      p["quat"] = numbers(m->site_quat + 4 * id, 4);
      break;
    case mjOBJ_ACTUATOR:
      p = actuatorSummary(m, id);
      p.erase("name");
      p["gear"] = numbers(m->actuator_gear + 6 * m->actuator_outadr[id], 6);
      p["gainParameters"] = numbers(m->actuator_gainprm + mjNGAIN * id, 3);
      p["biasParameters"] = numbers(m->actuator_biasprm + mjNBIAS * id, 3);
      break;
    case mjOBJ_SENSOR:
      p["dimension"] = m->sensor_dim[id];
      p["noise"] = number(m->sensor_noise[id]);
      p["cutoff"] = number(m->sensor_cutoff[id]);
      if (m->sensor_objid[id] >= 0 && m->sensor_objtype[id] != mjOBJ_UNKNOWN) {
        p["attachedTo"] =
            describe(m, m->sensor_objtype[id] == mjOBJ_XBODY ? mjOBJ_BODY : m->sensor_objtype[id],
                     m->sensor_objid[id]);
      }
      break;
    case mjOBJ_TENDON:
      p["stiffness"] = number(m->tendon_stiffness[id]);
      p["damping"] = number(m->tendon_damping[id]);
      if (m->tendon_limited[id]) p["range"] = numbers(m->tendon_range + 2 * id, 2);
      p["restLengthM"] = numbers(m->tendon_lengthspring + 2 * id, 2);
      break;
    case mjOBJ_EQUALITY: {
      static const char* const kKinds[] = {"connect", "weld", "joint", "tendon"};
      const int equality = m->eq_type[id];
      p["kind"] = equality < 4 ? kKinds[equality] : "flex";
      p["activeAtStart"] = static_cast<bool>(m->eq_active0[id]);
      p["parameters"] = numbers(m->eq_data + mjNEQDATA * id, mjNEQDATA);
      break;
    }
    case mjOBJ_CAMERA:
      p["body"] = nameOf(m, mjOBJ_BODY, m->cam_bodyid[id]);
      p["posM"] = numbers(m->cam_pos + 3 * id, 3);
      p["quat"] = numbers(m->cam_quat + 4 * id, 4);
      p["fovyDeg"] = number(m->cam_fovy[id]);
      break;
    case mjOBJ_LIGHT:
      p["body"] = nameOf(m, mjOBJ_BODY, m->light_bodyid[id]);
      p["posM"] = numbers(m->light_pos + 3 * id, 3);
      p["direction"] = numbers(m->light_dir + 3 * id, 3);
      break;
    case mjOBJ_MESH:
      p["vertices"] = m->mesh_vertnum[id];
      p["faces"] = m->mesh_facenum[id];
      break;
    case mjOBJ_MATERIAL: {
      json color = json::array();
      for (int i = 0; i < 4; ++i) color.push_back(number(m->mat_rgba[4 * id + i]));
      p["rgba"] = color;
      break;
    }
    case mjOBJ_KEY:
      p["timeS"] = number(m->key_time[id]);
      p["qpos"] = numbers(m->key_qpos + m->nq * id, m->nq);
      p["qvel"] = numbers(m->key_qvel + m->nv * id, m->nv);
      p["ctrl"] = numbers(m->key_ctrl + m->nu * id, m->nu);
      break;
    default:
      break;
  }
  j["properties"] = p;
  return j;
}

}  // namespace mcp::engine
