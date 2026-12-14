#pragma once

#include <cmath>

#include "ct/ct.hpp"

namespace ct::models::pendulum {

constexpr int kStateDim =
    2;  // [theta, theta_dot] (0 = hanging down, pi = upright)
constexpr int kControlDim = 1;  // [torque]

struct Parameters {
  double mass = 1.0;
  double length = 0.5;
  double inertia = 0.083333;
  double damping = 0.1;
  double gravity = 9.81;
  double max_torque = 20.0;
};

inline void Ode(double /*t*/, const ct::ConstVectorRef& x,
                const ct::ConstVectorRef& u, ct::VectorRef x_dot,
                const Parameters& p = {}) {
  const double total_inertia = p.inertia + p.mass * p.length * p.length;
  x_dot(0) = x(1);
  x_dot(1) = (-p.mass * p.gravity * p.length * std::sin(x(0)) -
              p.damping * x(1) + u(0)) /
             total_inertia;
}

inline void Jacobian(double /*t*/, const ct::ConstVectorRef& x,
                     const ct::ConstVectorRef& /*u*/, ct::MatrixRef A,
                     ct::MatrixRef B, const Parameters& p = {}) {
  const double total_inertia = p.inertia + p.mass * p.length * p.length;
  A.setZero();
  B.setZero();
  A(0, 1) = 1.0;
  A(1, 0) = (-p.mass * p.gravity * p.length * std::cos(x(0))) / total_inertia;
  A(1, 1) = -p.damping / total_inertia;
  B(1, 0) = 1.0 / total_inertia;
}

inline ct::ContinuousOdeFn CreateContinuousOde(const Parameters& p = {}) {
  return [p](double t, const ct::ConstVectorRef& x, const ct::ConstVectorRef& u,
             ct::VectorRef x_dot) { Ode(t, x, u, x_dot, p); };
}

inline ct::LinearizeFn CreateJacobian(const Parameters& p = {}) {
  return [p](double t, const ct::ConstVectorRef& x, const ct::ConstVectorRef& u,
             ct::MatrixRef A, ct::MatrixRef B) { Jacobian(t, x, u, A, B, p); };
}

inline ct::DiscreteDynamics CreateDiscreteDynamics(double dt, int substeps = 1,
                                                   const Parameters& p = {}) {
  return ct::RK4Integrator(kStateDim, kControlDim, CreateContinuousOde(p),
                           CreateJacobian(p))
      .AsDiscreteDynamics(dt, substeps);
}

}  // namespace ct::models::pendulum
