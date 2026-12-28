// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/DesignWarnings.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "agentic/engine/MeshInfo.h"
#include "agentic/engine/ModelInfo.h"

namespace mcp::engine {

namespace {

constexpr double kLightestBody = 1e-4;  // kg
constexpr double kHeaviestBody = 1000;  // kg
constexpr double kDeepestTouch = 5e-4;  // m; resting contacts are not overlaps
constexpr double kLargestPart = 5;      // m
constexpr int kPosesPerJoint = 24;
constexpr double kLimitRounding = 0.01;  // rad; 1.5708 is within 90 degrees

std::string text(double value) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.3g", value);
  return buffer;
}

class Checker {
 public:
  explicit Checker(const Compiled& compiled)
      : compiled_(compiled), m_(compiled.model.get()), d_(makeData(m_)) {
    setPose(m_, d_.get(), json());
  }

  std::vector<LogMessage> run() {
    checkBodies();
    checkOverlaps();
    checkJoints();
    checkMeshes();
    checkMeshMasses();
    checkMotors();
    checkKeyframes();
    return std::move(found_);
  }

 private:
  void warn(const char* code, int type, int id, const std::string& what) {
    LogMessage message;
    message.severity = "warning";
    message.source = "check";
    message.code = code;
    message.element = describe(m_, type, id);
    message.text = message.element + " " + what;
    message.file = compiled_.file;
    const char* kind = type == mjOBJ_BODY    ? "body"
                       : type == mjOBJ_JOINT ? "joint"
                       : type == mjOBJ_GEOM  ? "geom"
                       : type == mjOBJ_MESH  ? "mesh"
                       : type == mjOBJ_KEY   ? "keyframe"
                                             : "actuator";
    const std::string source = sourceOf(compiled_.sources, kind, nameOf(m_, type, id));
    if (const size_t colon = source.rfind(':'); colon != std::string::npos) {
      message.file = source.substr(0, colon);
      message.line = std::atoi(source.c_str() + colon + 1);
    }
    found_.push_back(message);
  }

  void checkBodies() {
    for (int i = 1; i < m_->nbody; ++i) {
      if (!m_->body_dofnum[i]) continue;
      const double mass = m_->body_mass[i];
      if (mass < kLightestBody && m_->body_subtreemass[i] < kLightestBody) {
        warn("mass-implausible", mjOBJ_BODY, i,
             "weighs only " + text(mass * 1000) + " g; check its size and density");
      } else if (mass > kHeaviestBody) {
        warn("mass-implausible", mjOBJ_BODY, i,
             "weighs " + text(mass) + " kg; check its size and density");
      }
      const Bounds bounds = bodyBounds(m_, d_.get(), i, false);
      if (bounds.empty || mass <= 0) continue;
      double diagonal = 0;
      for (int k = 0; k < 3; ++k) {
        diagonal += (bounds.max[k] - bounds.min[k]) * (bounds.max[k] - bounds.min[k]);
      }
      diagonal = std::sqrt(diagonal);
      // no part of the body is further from its centre than its diagonal
      const mjtNum* inertia = m_->body_inertia + 3 * i;
      const double radius = std::sqrt(std::max({inertia[0], inertia[1], inertia[2]}) / mass);
      if (radius > 1.05 * diagonal) {
        warn("inertia-implausible", mjOBJ_BODY, i,
             "has an inertia of " + text(std::max({inertia[0], inertia[1], inertia[2]})) +
                 " kg m2, too large for " + text(mass) + " kg within " + text(diagonal) + " m");
      } else if (radius < 0.01 * diagonal) {
        warn("inertia-implausible", mjOBJ_BODY, i,
             "has an inertia of only " + text(std::max({inertia[0], inertia[1], inertia[2]})) +
                 " kg m2, too small for " + text(mass) + " kg spread over " + text(diagonal) +
                 " m");
      }
    }
  }

  void checkOverlaps() {
    for (const auto& contact : contactList(m_, d_.get(), 20, true)) {
      const double depth = contact["depthM"].get<double>();
      if (depth < kDeepestTouch) continue;
      const std::string a = contact["a"], b = contact["b"];
      LogMessage message;
      message.severity = "warning";
      message.source = "check";
      message.code = "overlap-at-start";
      message.element = a;
      message.file = compiled_.file;
      message.text = a + " and " + b + " overlap by " + text(depth * 1000) +
                     " mm in the initial pose; the simulation will push them apart";
      found_.push_back(message);
    }
  }

  static bool isPositionControlled(const mjModel* m, int actuator) {
    return m->actuator_biastype[actuator] == mjBIAS_AFFINE &&
           m->actuator_biasprm[mjNBIAS * actuator + 1] != 0;
  }

  void checkJoints() {
    for (int i = 0; i < m_->njnt; ++i) {
      const int type = m_->jnt_type[i];
      if (type != mjJNT_HINGE && type != mjJNT_SLIDE) continue;
      bool driven = false, position = false, damped = false;
      for (int k = 0; k < m_->nactuator; ++k) {
        if (m_->actuator_trntype[k] != mjTRN_JOINT || m_->actuator_trnid[2 * k] != i) continue;
        driven = true;
        position = position || isPositionControlled(m_, k);
        damped = damped || m_->actuator_biasprm[mjNBIAS * k + 2] < 0 || m_->actuator_damping[k] > 0;
      }
      if (!m_->jnt_limited[i] && (type == mjJNT_SLIDE || position)) {
        warn("joint-no-limit", mjOBJ_JOINT, i,
             "has no range, so nothing stops it at the end of its travel");
      }
      const int dof = m_->jnt_dofadr[i];
      damped = damped || m_->dof_damping[dof] > 0 || m_->dof_frictionloss[dof] > 0;
      if (driven && !damped) {
        warn("joint-no-damping", mjOBJ_JOINT, i,
             "is driven but has no damping or friction loss, unlike any real gearbox; it may "
             "oscillate");
      }
    }
  }

  void checkMeshes() {
    std::vector<bool> reported(m_->nmesh, false);
    for (int i = 0; i < m_->ngeom; ++i) {
      if (m_->geom_type[i] != mjGEOM_MESH) continue;
      const int mesh = m_->geom_dataid[i];
      const mjtNum* half = m_->geom_aabb + 6 * i + 3;
      const double size = 2 * std::max({half[0], half[1], half[2]});
      if (reported[mesh] || size < kLargestPart) continue;
      reported[mesh] = true;
      warn("mesh-units", mjOBJ_MESH, mesh,
           "is " + text(size) +
               " m long. MuJoCo works in metres; if the file is in millimetres, "
               "set scale=\"0.001 0.001 0.001\"");
    }
  }

  // MuJoCo's default way to weigh a mesh is exact for convex shapes only.
  void checkMeshMasses() {
    mjSpec* spec = compiled_.spec.get();
    std::vector<bool> reported(m_->nmesh, false);
    for (mjsElement* e = mjs_firstElement(spec, mjOBJ_GEOM); e; e = mjs_nextElement(spec, e)) {
      const int id = mjs_getId(e);
      const mjsGeom* geom = mjs_asGeom(e);
      if (id < 0 || id >= m_->ngeom || m_->geom_type[id] != mjGEOM_MESH) continue;
      const int mesh = m_->geom_dataid[id], body = m_->geom_bodyid[id];
      if (reported[mesh] || !m_->body_weldid[body]) continue;  // fixed parts need no mass
      if (!std::isnan(geom->mass) || geom->density == 0) continue;
      if (mjs_getParent(e)->explicitinertial) continue;
      const mjsElement* asset =
          mjs_findElement(spec, mjOBJ_MESH, nameOf(m_, mjOBJ_MESH, mesh).c_str());
      if (!asset) continue;
      const mjtMeshInertia way = mjs_asMesh(const_cast<mjsElement*>(asset))->inertia;
      if (way != mjMESH_INERTIA_LEGACY && way != mjMESH_INERTIA_CONVEX) continue;
      const json shape = meshJson(m_, mesh);
      if (shape.value("hullFilledPercent", 100.0) > 95) continue;
      reported[mesh] = true;
      warn("mesh-mass", mjOBJ_MESH, mesh,
           "is not convex, so MuJoCo's default overestimates its mass; set inertia=\"exact\" on "
           "the mesh");
    }
  }

  // Compares the strongest pull of gravity, over the range of the joint with
  // the others in their initial pose, with what the actuator can deliver.
  void checkMotors() {
    for (int i = 0; i < m_->nactuator; ++i) {
      if (m_->actuator_trntype[i] != mjTRN_JOINT) continue;
      const int joint = m_->actuator_trnid[2 * i];
      const int type = m_->jnt_type[joint];
      if (type != mjJNT_HINGE && type != mjJNT_SLIDE) continue;
      double strongest = -1;  // unknown
      const double gear = std::abs(m_->actuator_gear[6 * m_->actuator_outadr[i]]);
      if (m_->actuator_forcelimited[i]) {
        const mjtNum* range = m_->actuator_forcerange + 2 * i;
        strongest = gear * std::max(std::abs(range[0]), std::abs(range[1]));
      } else if (m_->actuator_ctrllimited[m_->actuator_ctrladr[i]] &&
                 m_->actuator_biastype[i] == mjBIAS_NONE &&
                 m_->actuator_gaintype[i] == mjGAIN_FIXED &&
                 m_->actuator_dyntype[i] == mjDYN_NONE) {
        const mjtNum* range = m_->actuator_ctrlrange + 2 * m_->actuator_ctrladr[i];
        strongest = gear * std::abs(m_->actuator_gainprm[mjNGAIN * i]) *
                    std::max(std::abs(range[0]), std::abs(range[1]));
      }
      if (m_->jnt_actfrclimited[joint]) {
        const mjtNum* range = m_->jnt_actfrcrange + 2 * joint;
        const double limit = std::max(std::abs(range[0]), std::abs(range[1]));
        strongest = strongest < 0 ? limit : std::min(strongest, limit);
      }
      if (strongest < 0) continue;

      const int address = m_->jnt_qposadr[joint], dof = m_->jnt_dofadr[joint];
      double low = -mjPI, high = mjPI;
      if (m_->jnt_limited[joint]) {
        low = m_->jnt_range[2 * joint];
        high = m_->jnt_range[2 * joint + 1];
      } else if (type == mjJNT_SLIDE) {
        low = high = m_->qpos0[address];
      }
      double needed = 0, worst = 0;
      mj_resetData(m_, d_.get());
      for (int k = 0; k <= kPosesPerJoint; ++k) {
        const double q = low + (high - low) * k / kPosesPerJoint;
        d_->qpos[address] = q;
        guarded("computing gravity loads", [&] {
          mj_fwdPosition(m_, d_.get());
          mj_fwdVelocity(m_, d_.get());
        });
        const double load = std::abs(d_->qfrc_bias[dof] - d_->qfrc_passive[dof]);
        if (load > needed) {
          needed = load;
          worst = q;
        }
      }
      if (needed > strongest) {
        const char* unit = type == mjJNT_HINGE ? " N m" : " N";
        warn("motor-too-weak", mjOBJ_ACTUATOR, i,
             "can deliver " + text(strongest) + unit + ", but holding " +
                 describe(m_, mjOBJ_JOINT, joint) + " against gravity takes " + text(needed) +
                 unit + " at " + text(worst) + (type == mjJNT_HINGE ? " rad" : " m") +
                 " (other joints in their initial pose)");
      }
    }
    setPose(m_, d_.get(), json());
  }

  // Keyframes are in radians even when the file gives joint ranges in degrees.
  void checkKeyframes() {
    if (!compiled_.spec->compiler.degree) return;
    for (int key = 0; key < m_->nkey; ++key) {
      for (int i = 0; i < m_->njnt; ++i) {
        if (m_->jnt_type[i] != mjJNT_HINGE) continue;
        const double q = m_->key_qpos[m_->nq * key + m_->jnt_qposadr[i]];
        const mjtNum* range = m_->jnt_range + 2 * i;
        const bool limited = m_->jnt_limited[i];
        if (limited ? q >= range[0] - kLimitRounding && q <= range[1] + kLimitRounding
                    : std::abs(q) <= 2 * mjPI) {
          continue;
        }
        warn(
            "keyframe-degrees", mjOBJ_KEY, key,
            "puts " + describe(m_, mjOBJ_JOINT, i) + " at " + text(q) + " rad, " +
                (limited ? "outside its range of " + text(range[0]) + " to " + text(range[1])
                         : std::string("more than a full turn")) +
                ". Keyframes are always in radians, also when the compiler element says degrees: " +
                text(q) + " degrees are " + text(q * mjPI / 180) + " rad");
        break;  // one for each keyframe is enough
      }
    }
  }

  const Compiled& compiled_;
  const mjModel* m_;
  DataPtr d_;
  std::vector<LogMessage> found_;
};

}  // namespace

const std::vector<std::string>& designWarningCodes() {
  static const std::vector<std::string> kCodes{
      "mass-implausible", "inertia-implausible", "overlap-at-start",
      "joint-no-limit",   "joint-no-damping",    "mesh-units",
      "mesh-mass",        "motor-too-weak",      "keyframe-degrees"};
  return kCodes;
}

std::vector<LogMessage> designWarnings(const Compiled& compiled) { return Checker(compiled).run(); }

}  // namespace mcp::engine
