/// @file 01_zero_to_mpc_pendulum.cpp
/// @brief Zero-to-MPC 01: Torque-constrained double pendulum swing-up via
///        receding-horizon GnmsMPC with BoxRiccati input bounds.
///
/// Model:     ct::models::double_pendulum (standalone analytical 4-state ODE)
/// State x:   [q1, q2, dq1, dq2] in R^4  (q = [0, 0] down, [pi, 0] upright)
/// Control u: [tau1, tau2]       in R^2
/// Constraints: |tau1| <= 2.8 Nm, |tau2| <= 1.1 Nm — strictly less than half
///              of horizontal static gravity torque (8.34 Nm, 1.96 Nm), forcing
///              energy-pumping back-and-forth swings along the torque bounds.
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_01_pendulum_mpc
///   ./build/ct/ct_ex_01_pendulum_mpc [--csv double_pendulum.csv]
///
/// Key knobs to modify: `Config::tau1_max`, `Config::tau2_max`,
/// `Config::horizon`, `Config::dt`, and `Config::q_diag` / `Config::qf_diag`.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>

#include "ct/ct.hpp"
#include "ct/models/double_pendulum.hpp"

namespace {

namespace dp = ct::models::double_pendulum;

struct Config {
  double dt = 0.025;
  int horizon = 96;     // 2.40 s MPC preview window
  int sim_steps = 160;  // 4.00 s closed-loop rollout
  int rk4_substeps = 2;
  double tau1_max = 2.8;  // < 35% of 8.34 Nm horizontal gravity torque
  double tau2_max = 1.1;  // < 60% of 1.96 Nm horizontal distal torque
  int mpc_max_iters = 4;
  int num_threads = 2;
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

  // 1. Double-Pendulum Model & RK4 Discrete Dynamics
  const ct::DiscreteDynamics dyn =
      dp::CreateDiscreteDynamics(cfg.dt, cfg.rk4_substeps);

  // 2. Quadratic Swing-Up Cost around upright equilibrium [pi, 0, 0, 0]
  ct::Vector x_goal(dp::kStateDim);
  x_goal << std::numbers::pi, 0.0, 0.0, 0.0;
  const ct::Vector u_ref = ct::Vector::Zero(dp::kControlDim);

  ct::Matrix Q = ct::Matrix::Zero(dp::kStateDim, dp::kStateDim);
  Q.diagonal() << 10.0, 6.0, 0.3, 0.2;
  ct::Matrix R = ct::Matrix::Zero(dp::kControlDim, dp::kControlDim);
  R.diagonal() << 0.01, 0.02;
  ct::Matrix Qf = ct::Matrix::Zero(dp::kStateDim, dp::kStateDim);
  Qf.diagonal() << 400.0, 250.0, 30.0, 20.0;

  const ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf, x_goal, u_ref);

  // 3. Box-Constrained Receding-Horizon GnmsMPC (BoxRiccati QP Backend)
  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.qp_backend = ct::LQOCSolver::Backend::kBoxRiccati;
  opts.max_iterations = cfg.mpc_max_iters;
  opts.num_threads = cfg.num_threads;

  ct::GnmsMPC mpc(dyn, cost, cfg.horizon, cfg.dt, opts);
  ct::Vector u_lim(dp::kControlDim);
  u_lim << cfg.tau1_max, cfg.tau2_max;
  mpc.solver().SetInputBounds(-u_lim, u_lim);

  // 4. Closed-Loop Swing-Up Rollout from Hanging-Down Start [0, 0, 0, 0]
  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    if (!csv.is_open()) {
      std::cerr << "Failed to open CSV output: " << csv_path << "\n";
      return 1;
    }
    csv << "t,q1,q2,dq1,dq2,tau1,tau2,solve_ms\n";
  }

  ct::Vector x = ct::Vector::Zero(dp::kStateDim);
  ct::Vector x_next(dp::kStateDim);
  ct::Vector u = ct::Vector::Zero(dp::kControlDim);
  double total_solve_ms = 0.0;
  double max_solve_ms = 0.0;
  int saturated_steps = 0;

  for (int k = 0; k < cfg.sim_steps; ++k) {
    const double t = k * cfg.dt;
    const auto t0 = std::chrono::steady_clock::now();
    (void)mpc.Step(t, x, ct::VectorRef(u));
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
    total_solve_ms += ms;
    max_solve_ms = std::max(max_solve_ms, ms);
    if (std::abs(u(0)) > 0.98 * cfg.tau1_max ||
        std::abs(u(1)) > 0.98 * cfg.tau2_max) {
      ++saturated_steps;
    }

    if (csv.is_open()) {
      csv << std::setprecision(7) << t << "," << x(0) << "," << x(1) << ","
          << x(2) << "," << x(3) << "," << u(0) << "," << u(1) << "," << ms
          << "\n";
    }
    dyn.Evaluate(t, x, u, ct::VectorRef(x_next));
    x = x_next;
  }

  // 5. Diagnostics & Pass Check
  const double upright_err = (x.head<2>() - x_goal.head<2>()).norm();
  std::cout << "[01_pendulum_mpc] final q=(" << x(0) << ", " << x(1)
            << ") rad (target pi, 0), upright_err=" << upright_err
            << " rad, sat_steps=" << saturated_steps << "/" << cfg.sim_steps
            << ", avg_mpc=" << (total_solve_ms / cfg.sim_steps)
            << " ms, max_mpc=" << max_solve_ms << " ms\n";
  return (upright_err < 0.05) ? 0 : 1;
}
