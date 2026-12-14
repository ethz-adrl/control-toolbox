#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>

#include "ct/ct.hpp"
#include "ct/models/pendulum.hpp"

int main(int argc, char** argv) {
  std::string csv_path;
  if (argc > 2 && std::string(argv[1]) == "--csv") {
    csv_path = argv[2];
  }

  constexpr double dt = 0.02;
  constexpr int N = 60;  // 1.2s MPC preview horizon
  const ct::DiscreteDynamics dyn =
      ct::models::pendulum::CreateDiscreteDynamics(dt, 2);

  // Target upright state x_goal = [pi, 0]
  ct::Vector x_goal(2);
  x_goal << std::numbers::pi, 0.0;
  ct::Vector u_ref = ct::Vector::Zero(1);

  ct::Matrix Q = ct::Matrix::Zero(2, 2);
  Q.diagonal() << 12.0, 0.8;
  ct::Matrix R = ct::Matrix::Constant(1, 1, 0.05);
  ct::Matrix Qf = ct::Matrix::Zero(2, 2);
  Qf.diagonal() << 120.0, 12.0;

  ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf, x_goal, u_ref);

  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.qp_backend = ct::LQOCSolver::Backend::kBoxRiccati;
  opts.max_iterations = 8;

  ct::GnmsMPC mpc(dyn, cost, N, dt, opts);
  mpc.solver().SetInputBounds(ct::Vector::Constant(1, -14.0),
                              ct::Vector::Constant(1, 14.0));

  // Initial warm-start from hanging down x0 = [0, 0]
  ct::Vector x = ct::Vector::Zero(2);
  constexpr int kSimSteps = 150;  // 3.0s closed-loop MPC simulation

  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    csv << "t,theta,omega,tau,solve_ms\n";
  }

  ct::Vector u = ct::Vector::Zero(1);
  double total_solve_ms = 0.0;
  double max_solve_ms = 0.0;
  for (int k = 0; k < kSimSteps; ++k) {
    const double t = k * dt;
    const auto t0 = std::chrono::steady_clock::now();
    (void)mpc.Step(t, x, ct::VectorRef(u));
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
    total_solve_ms += ms;
    max_solve_ms = std::max(max_solve_ms, ms);
    if (csv.is_open()) {
      csv << std::setprecision(7) << t << "," << x(0) << "," << x(1) << ","
          << u(0) << "," << ms << "\n";
    }
    ct::Vector x_next(2);
    dyn.Evaluate(t, x, u, ct::VectorRef(x_next));
    x = x_next;
  }

  std::cout << "[01_pendulum_mpc] final theta=" << x(0)
            << " rad (target pi=" << std::numbers::pi << "), omega=" << x(1)
            << " rad/s, avg_mpc=" << (total_solve_ms / kSimSteps)
            << " ms, max_mpc=" << max_solve_ms << " ms\n";
  return (std::abs(x(0) - std::numbers::pi) < 0.05) ? 0 : 1;
}
