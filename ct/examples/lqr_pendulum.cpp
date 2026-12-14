/// @file lqr_pendulum.cpp
/// @brief Minimal example: Infinite-horizon LQR stabilization of an inverted
///        pendulum simulated with RK4Integrator.
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target ct_ex_lqr_pendulum
///   ./build/ct/ct/ct_ex_lqr_pendulum

#include <cmath>
#include <iostream>

#include "ct/ct.hpp"

int main() {
  // Inverted pendulum linearized around upright equilibrium theta = 0.
  constexpr double g = 9.81;
  constexpr double l = 1.0;
  constexpr double b = 0.1;
  ct::Matrix A(2, 2);
  A << 0.0, 1.0, g / l, -b;
  ct::Matrix B(2, 1);
  B << 0.0, 1.0;
  ct::Matrix Q = (ct::Matrix(2, 2) << 10.0, 0.0, 0.0, 1.0).finished();
  ct::Matrix R = ct::Matrix::Constant(1, 1, 0.5);

  ct::LqrResult lqr = ct::Lqr(A, B, Q, R);
  ct::RK4Integrator rk4(2, 1,
                        [](double, const ct::ConstVectorRef& x,
                           const ct::ConstVectorRef& u, ct::VectorRef xd) {
                          xd(0) = x(1);
                          xd(1) = (g / l) * std::sin(x(0)) - b * x(1) + u(0);
                        });

  ct::Vector x(2);
  x << 0.35, 0.0;
  ct::Vector u(1);
  ct::Vector x_next(2);
  const double dt = 0.01;
  for (int k = 0; k < 400; ++k) {
    u.noalias() = -lqr.K * x;
    rk4.Step(k * dt, dt, x, u, x_next);
    x = x_next;
  }
  std::cout << "LQR final state: " << x.transpose() << "\n";
  return (lqr.converged && x.norm() < 1e-3) ? 0 : 1;
}
