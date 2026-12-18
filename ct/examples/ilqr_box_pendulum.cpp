/// @file ilqr_box_pendulum.cpp
/// @brief Minimal example: Input-bounded iLQR pendulum stabilization from
///        theta = 1.0 rad toward 0 via RK4Integrator and SetInputBounds.
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_ilqr_box_pendulum
///   ./build/ct/ct/ct_ex_ilqr_box_pendulum

#include <cmath>
#include <iostream>

#include "ct/ct.hpp"

int main() {
  const double dt = 0.04;
  ct::RK4Integrator rk4(2, 1,
                        [](double, const ct::ConstVectorRef& x,
                           const ct::ConstVectorRef& u, ct::VectorRef xd) {
                          xd(0) = x(1);
                          xd(1) = -9.81 * std::sin(x(0)) - 0.1 * x(1) + u(0);
                        });
  auto dyn = rk4.AsDiscreteDynamics(dt, 2);

  ct::Matrix Q = ct::Matrix::Zero(2, 2);
  Q.diagonal() << 10.0, 1.0;
  ct::Matrix R = ct::Matrix::Constant(1, 1, 0.05);
  ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Q * 100.0);

  ct::ILQR ilqr(dyn, cost, 60, dt);
  ilqr.SetInputBounds(ct::Vector::Constant(1, -6.0),
                      ct::Vector::Constant(1, 6.0));

  ct::Vector x0(2);
  x0 << 1.0, 0.0;
  ct::StateFeedbackPolicy policy;
  auto res = ilqr.Solve(x0, policy);
  std::cout << "iLQR iters=" << res.iterations << " cost=" << res.final_cost
            << " x_N=" << ilqr.x_trajectory().back().transpose() << "\n";
  return res.final_cost < res.initial_cost ? 0 : 1;
}
