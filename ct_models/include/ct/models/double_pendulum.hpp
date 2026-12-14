#pragma once

#include <Eigen/Dense>
#include <cmath>

#include "ct/ct.hpp"

namespace ct::models::double_pendulum {

constexpr int kStateDim = 4;    // [q1, q2, dq1, dq2] (q=0 hanging down)
constexpr int kControlDim = 2;  // [tau1, tau2]

struct Parameters {
  double m1 = 1.0;
  double m2 = 0.8;
  double l1 = 0.5;
  double l2 = 0.5;
  double lc1 = 0.25;
  double lc2 = 0.25;
  double i1 = 0.025;
  double i2 = 0.020;
  double d1 = 0.05;
  double d2 = 0.05;
  double gravity = 9.81;
  double max_torque = 30.0;
};

inline void Ode(double /*t*/, const ct::ConstVectorRef& x,
                const ct::ConstVectorRef& u, ct::VectorRef x_dot,
                const Parameters& p = {}) {
  const double q1 = x(0);
  const double q2 = x(1);
  const double dq1 = x(2);
  const double dq2 = x(3);

  const double c2 = std::cos(q2);
  const double s2 = std::sin(q2);
  const double s1 = std::sin(q1);
  const double s12 = std::sin(q1 + q2);

  const double m11 =
      p.i1 + p.i2 + p.m1 * p.lc1 * p.lc1 +
      p.m2 * (p.l1 * p.l1 + p.lc2 * p.lc2 + 2.0 * p.l1 * p.lc2 * c2);
  const double m12 = p.i2 + p.m2 * (p.lc2 * p.lc2 + p.l1 * p.lc2 * c2);
  const double m22 = p.i2 + p.m2 * p.lc2 * p.lc2;

  const double h = -p.m2 * p.l1 * p.lc2 * s2;
  const double c_term1 = h * (2.0 * dq1 * dq2 + dq2 * dq2);
  const double c_term2 = -h * dq1 * dq1;

  const double g1 = (p.m1 * p.lc1 + p.m2 * p.l1) * p.gravity * s1 +
                    p.m2 * p.lc2 * p.gravity * s12;
  const double g2 = p.m2 * p.lc2 * p.gravity * s12;

  const double rhs1 = u(0) - p.d1 * dq1 - c_term1 - g1;
  const double rhs2 = u(1) - p.d2 * dq2 - c_term2 - g2;

  const double det = m11 * m22 - m12 * m12;
  x_dot(0) = dq1;
  x_dot(1) = dq2;
  x_dot(2) = (m22 * rhs1 - m12 * rhs2) / det;
  x_dot(3) = (-m12 * rhs1 + m11 * rhs2) / det;
}

inline ct::ContinuousOdeFn CreateContinuousOde(const Parameters& p = {}) {
  return [p](double t, const ct::ConstVectorRef& x, const ct::ConstVectorRef& u,
             ct::VectorRef x_dot) { Ode(t, x, u, x_dot, p); };
}

inline ct::DiscreteDynamics CreateDiscreteDynamics(double dt, int substeps = 1,
                                                   const Parameters& p = {}) {
  return ct::RK4Integrator(kStateDim, kControlDim, CreateContinuousOde(p))
      .AsDiscreteDynamics(dt, substeps);
}

}  // namespace ct::models::double_pendulum
