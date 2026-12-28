// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/engine/Balance.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "agentic/engine/Controllers.h"
#include "agentic/engine/ModelInfo.h"
#include "agentic/protocol/CallContext.h"

namespace mcp::engine {

namespace {

constexpr int kMostDofs = 80;

struct Matrix {
  int rows = 0, columns = 0;
  std::vector<double> a;

  Matrix() = default;
  Matrix(int r, int c) : rows(r), columns(c), a(static_cast<size_t>(r) * c, 0) {}
  static Matrix identity(int n) {
    Matrix m(n, n);
    for (int i = 0; i < n; ++i) m(i, i) = 1;
    return m;
  }
  double& operator()(int r, int c) { return a[static_cast<size_t>(r) * columns + c]; }
  double operator()(int r, int c) const { return a[static_cast<size_t>(r) * columns + c]; }

  Matrix transposed() const {
    Matrix t(columns, rows);
    for (int i = 0; i < rows; ++i) {
      for (int k = 0; k < columns; ++k) t(k, i) = (*this)(i, k);
    }
    return t;
  }
  double largest() const {
    double most = 0;
    for (double x : a) most = std::isfinite(x) ? std::max(most, std::abs(x)) : INFINITY;
    return most;
  }
};

Matrix operator*(const Matrix& x, const Matrix& y) {
  Matrix out(x.rows, y.columns);
  for (int i = 0; i < x.rows; ++i) {
    for (int k = 0; k < x.columns; ++k) {
      const double f = x(i, k);
      if (f == 0) continue;
      for (int j = 0; j < y.columns; ++j) out(i, j) += f * y(k, j);
    }
  }
  return out;
}

Matrix operator+(Matrix x, const Matrix& y) {
  for (size_t i = 0; i < x.a.size(); ++i) x.a[i] += y.a[i];
  return x;
}

Matrix operator-(Matrix x, const Matrix& y) {
  for (size_t i = 0; i < x.a.size(); ++i) x.a[i] -= y.a[i];
  return x;
}

// Solves m * x = b by elimination with row exchanges.
Matrix solve(Matrix m, Matrix b) {
  const int n = m.rows;
  for (int c = 0; c < n; ++c) {
    int pivot = c;
    for (int r = c + 1; r < n; ++r) {
      if (std::abs(m(r, c)) > std::abs(m(pivot, c))) pivot = r;
    }
    if (m(pivot, c) == 0 || !std::isfinite(m(pivot, c))) {
      throw ToolError("The balancing gains cannot be computed: the equations are singular");
    }
    if (pivot != c) {
      for (int k = 0; k < n; ++k) std::swap(m(c, k), m(pivot, k));
      for (int k = 0; k < b.columns; ++k) std::swap(b(c, k), b(pivot, k));
    }
    for (int r = c + 1; r < n; ++r) {
      const double f = m(r, c) / m(c, c);
      if (f == 0) continue;
      for (int k = c; k < n; ++k) m(r, k) -= f * m(c, k);
      for (int k = 0; k < b.columns; ++k) b(r, k) -= f * b(c, k);
    }
  }
  for (int r = n - 1; r >= 0; --r) {
    for (int k = 0; k < b.columns; ++k) {
      double sum = b(r, k);
      for (int j = r + 1; j < n; ++j) sum -= m(r, j) * b(j, k);
      b(r, k) = sum / m(r, r);
    }
  }
  return b;
}

// How fast the slowest-decaying motion of x' = M x grows in one step (its
// spectral radius), by repeated squaring.
double growth(Matrix m) {
  double logarithm = 0, weight = 1;
  for (int i = 0; i < 40; ++i) {
    const double size = m.largest();
    if (size == 0) return 0;
    for (double& x : m.a) x /= size;
    logarithm += weight * std::log(size);
    weight /= 2;
    m = m * m;
  }
  return std::exp(logarithm);
}

// Generalised forces that act on the joints when nothing accelerates and the
// actuators do nothing; the actuators have to supply them.
void neededForces(const mjModel* m, mjData* d, std::vector<double>* needed) {
  guarded("computing the balance of forces", [&] {
    mj_forward(m, d);
    mju_zero(d->qacc, m->nv);
    mj_inverse(m, d);
  });
  needed->assign(d->qfrc_inverse, d->qfrc_inverse + m->nv);
}

// A free body that stands on something has to sink in a little until the
// contacts carry its weight. Finds that height.
void settleHeight(const mjModel* m, mjData* d) {
  for (int j = 0; j < m->njnt; ++j) {
    if (m->jnt_type[j] != mjJNT_FREE) continue;
    const int z = m->jnt_qposadr[j] + 2, dof = m->jnt_dofadr[j] + 2;
    std::vector<double> needed;
    const double start = d->qpos[z];
    // the force that is missing falls as the body sinks
    double high = start + 2e-3, low = start - 5e-3;
    d->qpos[z] = low;
    neededForces(m, d, &needed);
    const bool carried = needed[dof] < 0;
    if (!carried) {
      d->qpos[z] = start;  // nothing below it
      neededForces(m, d, &needed);
      continue;
    }
    for (int i = 0; i < 60; ++i) {
      d->qpos[z] = (high + low) / 2;
      neededForces(m, d, &needed);
      (needed[dof] > 0 ? high : low) = d->qpos[z];
    }
  }
}

}  // namespace

json balance(const Compiled& compiled, const BalanceOptions& options) {
  const mjModel* m = compiled.model.get();
  if (m->nv > kMostDofs) {
    throw ToolError("The model has " + std::to_string(m->nv) + " degrees of freedom; at most " +
                    std::to_string(kMostDofs) + " are possible here");
  }
  if (!m->nv || !m->nactuator) throw ToolError("The model needs joints and actuators");
  if (m->na) {
    throw ToolError("Actuators with a state of their own (activation) are not supported here");
  }
  const DataPtr data = makeData(m);
  mjData* d = data.get();
  setPose(m, d, options.pose);
  settleHeight(m, d);

  std::vector<int> actuators;
  for (const auto& name : options.actuators) {
    actuators.push_back(findId(m, mjOBJ_ACTUATOR, name));
  }
  if (actuators.empty()) {
    for (int i = 0; i < m->nactuator; ++i) actuators.push_back(i);
  }
  for (int i : actuators) {
    if (!isDirect(m, i)) {
      throw ToolError("Actuator '" + nameOf(m, mjOBJ_ACTUATOR, i) +
                      "' is not a plain motor or servo, so it cannot be used for balancing");
    }
  }
  const int nv = m->nv, n = 2 * nv, nu = static_cast<int>(actuators.size());

  // 1. controls that hold the pose, by least squares
  std::vector<double> needed;
  neededForces(m, d, &needed);
  Matrix effect(nv, nu);  // force on each joint for a control of 1
  for (int k = 0; k < nu; ++k) {
    const int out = outputOf(m, actuators[k]);
    const double gain = m->actuator_gainprm[mjNGAIN * actuators[k]];
    for (int i = 0; i < d->moment_rownnz[out]; ++i) {
      const int at = d->moment_rowadr[out] + i;
      effect(d->moment_colind[at], k) += gain * d->actuator_moment[at];
    }
  }
  for (int i : actuators) d->ctrl[controlOf(m, i)] = 0;
  guarded("computing actuator forces", [&] { mj_forward(m, d); });
  Matrix missing(nv, 1);
  for (int i = 0; i < nv; ++i) missing(i, 0) = needed[i] - d->qfrc_actuator[i];
  Matrix normal = effect.transposed() * effect;
  const double scale = std::max(normal.largest(), 1e-12);
  for (int k = 0; k < nu; ++k) normal(k, k) += 1e-10 * scale;
  const Matrix hold = solve(normal, effect.transposed() * missing);
  const Matrix rest = missing - effect * hold;
  const double weight = std::max(1e-6, m->body_subtreemass[0] * mju_norm3(m->opt.gravity));
  int worst = 0;
  for (int i = 0; i < nv; ++i) {
    if (std::abs(rest(i, 0)) > std::abs(rest(worst, 0))) worst = i;
  }
  if (std::abs(rest(worst, 0)) > 2e-3 * weight) {
    throw ToolError("This pose is not an equilibrium: whatever the motors do, " +
                        number(rest(worst, 0)).dump() + " N or N m stay unbalanced at " +
                        describe(m, mjOBJ_JOINT, m->dof_jntid[worst]) +
                        ". Move the centre of mass over its support, or let more actuators help",
                    json{{"joint", nameOf(m, mjOBJ_JOINT, m->dof_jntid[worst])},
                         {"unbalanced", number(rest(worst, 0))}});
  }
  json control = json::array(), names = json::array();
  for (int k = 0; k < nu; ++k) {
    const int c = controlOf(m, actuators[k]);
    const double u = hold(k, 0);
    names.push_back(nameOf(m, mjOBJ_ACTUATOR, actuators[k]));
    if (m->actuator_ctrllimited[c] &&
        (u < m->actuator_ctrlrange[2 * c] || u > m->actuator_ctrlrange[2 * c + 1])) {
      throw ToolError("Holding this pose takes a control of " + number(u).dump() +
                      " from actuator '" + names.back().get<std::string>() +
                      "', outside its range " + numbers(m->actuator_ctrlrange + 2 * c, 2).dump());
    }
    d->ctrl[c] = u;
    control.push_back(u);
  }

  // 2. the model near this pose: x' = A x + B u
  std::vector<mjtNum> rawA(static_cast<size_t>(n) * n), rawB(static_cast<size_t>(n) * m->nu);
  mju_zero(d->qvel, nv);
  guarded("linearising the model", [&] {
    mj_forward(m, d);
    mjd_transitionFD(m, d, 1e-6, 1, rawA.data(), rawB.data(), nullptr, nullptr);
  });
  Matrix A(n, n), B(n, nu);
  for (int i = 0; i < n; ++i) {
    for (int k = 0; k < n; ++k) A(i, k) = rawA[static_cast<size_t>(i) * n + k];
    for (int k = 0; k < nu; ++k) {
      B(i, k) = rawB[static_cast<size_t>(i) * m->nu + controlOf(m, actuators[k])];
    }
  }

  // 3. costs: 0.2 rad or m, and 2 rad/s or 1 m/s, weigh as much as full control
  Matrix H(n, n), G(n, n);
  for (int i = 0; i < nv; ++i) {
    const int joint = m->dof_jntid[i];
    const bool turns = m->jnt_type[joint] == mjJNT_HINGE || m->jnt_type[joint] == mjJNT_BALL ||
                       (m->jnt_type[joint] == mjJNT_FREE && i - m->jnt_dofadr[joint] >= 3);
    H(i, i) = 1 / (0.2 * 0.2);
    H(nv + i, nv + i) = turns ? 1 / 4.0 : 1;
  }
  Matrix inverseCost(nu, nu);
  for (int k = 0; k < nu; ++k) {
    const int c = controlOf(m, actuators[k]);
    double full = 1;
    if (m->actuator_ctrllimited[c]) {
      full = std::max(std::abs(m->actuator_ctrlrange[2 * c] - hold(k, 0)),
                      std::abs(m->actuator_ctrlrange[2 * c + 1] - hold(k, 0)));
    } else if (m->actuator_forcelimited[actuators[k]]) {
      const mjtNum* range = m->actuator_forcerange + 2 * actuators[k];
      full = std::max(std::abs(range[0]), std::abs(range[1])) /
             std::abs(m->actuator_gainprm[mjNGAIN * actuators[k]]);
    }
    inverseCost(k, k) = std::max(full * full, 1e-12) * options.stiffness * options.stiffness;
  }
  G = B * inverseCost * B.transposed();

  // 4. the Riccati equation, by doubling. A little discount keeps motions that
  // nothing can influence, such as a wheeled robot moving sideways, finite.
  const double discount = std::exp(-0.02 * m->opt.timestep);
  Matrix Ak = A;
  for (double& x : Ak.a) x *= discount;
  const Matrix Q = H, eye = Matrix::identity(n);
  bool converged = false;
  for (int i = 0; i < 60 && !converged; ++i) {
    if (CallContext::isCancelled()) throw ToolError("Cancelled");
    const Matrix W = eye + G * H;
    const Matrix WA = solve(W, Ak);
    const Matrix WG = solve(W, G);
    const Matrix At = Ak.transposed();
    const Matrix added = At * H * WA;
    G = G + Ak * WG * At;
    H = H + added;
    Ak = Ak * WA;
    if (!std::isfinite(H.largest())) break;
    converged = added.largest() < 1e-10 * H.largest();
  }
  Matrix S = B.transposed() * H * B;
  for (int k = 0; k < nu; ++k) S(k, k) += 1 / inverseCost(k, k);
  if (!converged) {
    throw ToolError(
        "These actuators cannot keep the model in this pose: something falls that "
        "they do not influence");
  }
  const Matrix K = solve(S, B.transposed() * H * A);

  // 5. does it work, and how fast?
  const double open = std::log(growth(A)) / m->opt.timestep;
  const double closed = std::log(growth(A - B * K)) / m->opt.timestep;
  if (closed > 0.05) {
    throw ToolError(
        "These actuators cannot keep the model in this pose: with the best gains, a "
        "disturbance still grows by a factor e every " +
        number(1 / closed).dump() + " s");
  }

  json gain = json::array();
  for (int k = 0; k < nu; ++k) {
    json row = json::array();
    for (int i = 0; i < n; ++i) row.push_back(number(K(k, i)));
    gain.push_back(row);
  }
  json qpos = json::array();
  for (int i = 0; i < m->nq; ++i) qpos.push_back(static_cast<double>(d->qpos[i]));
  json result{{"controller",
               {{"type", "stateFeedback"},
                {"actuators", names},
                {"qpos", qpos},
                {"control", control},
                {"gain", gain}}},
              {"holdingControl", numbers(d->ctrl, m->nu)},
              {"unstableWithoutControl", open > 0.05}};
  if (open > 0.05) result["fallTimeConstantS"] = number(1 / open);
  return result;
}

}  // namespace mcp::engine
