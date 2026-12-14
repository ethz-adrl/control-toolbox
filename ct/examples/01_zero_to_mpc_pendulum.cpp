/// @file 01_zero_to_mpc_pendulum.cpp
/// @brief Zero-to-MPC 01: Closed-loop pendulum swing-up with box-constrained
///        Gauss-Newton Multiple Shooting (GnmsMPC + BoxRiccati).
///
/// Model:     ct::models::pendulum (standalone analytical ODE)
/// State x:   [theta, omega] in R^2  (theta = 0 down, theta = pi upright)
/// Control u: [tau]          in R^1  (motor torque bounded to [-14, 14] Nm)
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_01_pendulum_mpc
///   ./build/ct/ct_ex_01_pendulum_mpc [--csv pendulum.csv]
///
/// Key knobs to modify: `Config::dt`, `Config::horizon`,
/// `Config::torque_limit`, `Config::q_diag`, and `Config::qf_diag`.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>

#include "ct/ct.hpp"
#include "ct/models/pendulum.hpp"

namespace {

struct Config {
  double dt = 0.02;
  int horizon = 60;     // 1.2 s MPC preview window
  int sim_steps = 150;  // 3.0 s closed-loop rollout
  int rk4_substeps = 2;
  double torque_limit = 14.0;
  int mpc_max_iters = 8;
  double q_theta = 12.0;
  double q_omega = 0.8;
  double r_tau = 0.05;
  double qf_theta = 120.0;
  double qf_omega = 12.0;
};

bool ParseArgs(int argc, char** argv, std::string& csv_path, bool& help_only) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      help_only = true;
      return true;
    }
    if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    }
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  std::string csv_path;
  bool help_only = false;
  ParseArgs(argc, argv, csv_path, help_only);
  if (help_only) {
    std::cout << "Usage: ct_ex_01_pendulum_mpc [--csv path.csv] [--help]\n";
    return 0;
  }

  const Config cfg;

  // 1. Model & Discrete Dynamics
  const ct::DiscreteDynamics dyn =
      ct::models::pendulum::CreateDiscreteDynamics(cfg.dt, cfg.rk4_substeps);

  // 2. Quadratic Swing-Up Cost around upright [pi, 0]
  ct::Vector x_goal(2);
  x_goal << std::numbers::pi, 0.0;
  const ct::Vector u_ref = ct::Vector::Zero(1);

  ct::Matrix Q = ct::Matrix::Zero(2, 2);
  Q.diagonal() << cfg.q_theta, cfg.q_omega;
  const ct::Matrix R = ct::Matrix::Constant(1, 1, cfg.r_tau);
  ct::Matrix Qf = ct::Matrix::Zero(2, 2);
  Qf.diagonal() << cfg.qf_theta, cfg.qf_omega;

  const ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf, x_goal, u_ref);

  // 3. Receding-Horizon GnmsMPC with Fast BoxRiccati QP Backend
  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.qp_backend = ct::LQOCSolver::Backend::kBoxRiccati;
  opts.max_iterations = cfg.mpc_max_iters;

  ct::GnmsMPC mpc(dyn, cost, cfg.horizon, cfg.dt, opts);
  mpc.solver().SetInputBounds(ct::Vector::Constant(1, -cfg.torque_limit),
                              ct::Vector::Constant(1, cfg.torque_limit));

  // 4. Closed-Loop MPC Rollout from Hanging-Down Start x = [0, 0]
  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    csv << "t,theta,omega,tau,solve_ms\n";
  }

  ct::Vector x = ct::Vector::Zero(2);
  ct::Vector x_next(2);
  ct::Vector u = ct::Vector::Zero(1);
  double total_solve_ms = 0.0;
  double max_solve_ms = 0.0;

  for (int k = 0; k < cfg.sim_steps; ++k) {
    const double t = k * cfg.dt;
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
    dyn.Evaluate(t, x, u, ct::VectorRef(x_next));
    x = x_next;
  }

  // 5. Diagnostics & Pass Check
  std::cout << "[01_pendulum_mpc] final theta=" << x(0)
            << " rad (target pi=" << std::numbers::pi << "), omega=" << x(1)
            << " rad/s, avg_mpc=" << (total_solve_ms / cfg.sim_steps)
            << " ms, max_mpc=" << max_solve_ms << " ms\n";
  return (std::abs(x(0) - std::numbers::pi) < 0.05) ? 0 : 1;
}
