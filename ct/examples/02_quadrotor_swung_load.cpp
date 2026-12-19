/// @file 02_quadrotor_swung_load.cpp
/// @brief Zero-to-MPC 02: Agile 3D quadrotor + cable-suspended payload
///        trajectory optimization with swing suppression via multi-threaded
///        GNMS.
///
/// Model:     ct::models::quadrotor_with_load (16-state coupled Euler-Lagrange)
/// State x:   [px, py, pz, phi, theta, psi, ax, ay, vx, vy, vz, p, q, r, dax,
/// day]
///            where (ax, ay) are cable swing angles in R^2
/// Control u: [fz_thrust, mx, my, mz] in R^4
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_02_quadrotor_load
///   ./build/ct/ct_ex_02_quadrotor_load [--csv quad_load.csv]
///
/// Key knobs to modify: `Config::goal_pos`, `Config::horizon`, `Config::u_lb`,
/// `Config::u_ub`, and `Config::num_threads`.

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "ct/ct.hpp"
#include "ct/models/quadrotor_with_load.hpp"

namespace {

namespace ql = ct::models::quadrotor_with_load;

struct Config {
  double dt = 0.025;
  int horizon = 120;  // 3.0 s transport maneuver
  int rk4_substeps = 1;
  double start_z = 1.2;
  double goal_x = 2.5;
  double goal_y = 1.2;
  double goal_z = 2.0;
  int max_iterations = 45;
  int num_threads = 4;
};

void WriteTrajectoryCsv(const std::string& path, double dt,
                        const ql::Parameters& params,
                        const std::vector<ct::Vector>& xt,
                        const std::vector<ct::Vector>& ut,
                        const ct::Vector& u_hover) {
  std::ofstream csv(path);
  if (!csv.is_open()) {
    throw std::runtime_error("Failed to open CSV output: " + path);
  }
  csv << "t,px,py,pz,phi,theta,psi,ax,ay,lx,ly,lz,fz,mx,my,mz\n";
  const std::size_t N = ut.size();
  for (std::size_t k = 0; k <= N; ++k) {
    const Eigen::Vector3d pl = ql::PayloadPosition(xt[k], params);
    const ct::Vector& uk = (k < N) ? ut[k] : u_hover;
    csv << std::setprecision(7) << static_cast<double>(k) * dt << ","
        << xt[k](0) << "," << xt[k](1) << "," << xt[k](2) << "," << xt[k](3)
        << "," << xt[k](4) << "," << xt[k](5) << "," << xt[k](6) << ","
        << xt[k](7) << "," << pl(0) << "," << pl(1) << "," << pl(2) << ","
        << uk(0) << "," << uk(1) << "," << uk(2) << "," << uk(3) << "\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string csv_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: ct_ex_02_quadrotor_load [--csv path.csv] [--help]\n";
      return 0;
    }
    if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    }
  }

  const Config cfg;
  const ql::Parameters params;

  // 1. Model & Coupled 16-State Dynamics
  const ct::DiscreteDynamics dyn =
      ql::CreateDiscreteDynamics(cfg.dt, cfg.rk4_substeps, params);

  ct::Vector x0 = ct::Vector::Zero(ql::kStateDim);
  x0(2) = cfg.start_z;

  ct::Vector x_goal = ct::Vector::Zero(ql::kStateDim);
  x_goal(0) = cfg.goal_x;
  x_goal(1) = cfg.goal_y;
  x_goal(2) = cfg.goal_z;

  ct::Vector u_hover = ct::Vector::Zero(ql::kControlDim);
  u_hover(0) = params.hover_thrust();

  // 2. Stage & Terminal Weights (heavily damp cable swing angles ax, ay)
  ct::Matrix Q = ct::Matrix::Zero(ql::kStateDim, ql::kStateDim);
  Q.diagonal() << 10.0, 10.0, 14.0, 3.0, 3.0, 4.0, 18.0, 18.0, 1.5, 1.5, 2.0,
      0.5, 0.5, 0.5, 4.0, 4.0;
  ct::Matrix R = ct::Matrix::Zero(ql::kControlDim, ql::kControlDim);
  R.diagonal() << 0.05, 4.0, 4.0, 4.0;
  ct::Matrix Qf = ct::Matrix::Zero(ql::kStateDim, ql::kStateDim);
  Qf.diagonal() << 500.0, 500.0, 600.0, 60.0, 60.0, 60.0, 700.0, 700.0, 40.0,
      40.0, 50.0, 12.0, 12.0, 12.0, 80.0, 80.0;

  const ct::CostModel cost =
      ct::CostModel::Quadratic(Q, R, Qf, x_goal, u_hover);

  // 3. Input-Constrained Multi-Threaded GNMS (HPIPM Backend)
  ct::Vector u_lb(4), u_ub(4);
  u_lb << 1.0, -0.35, -0.35, -0.25;
  u_ub << 22.0, 0.35, 0.35, 0.25;

  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.max_iterations = cfg.max_iterations;
  opts.cost_tolerance = 1e-6;
  opts.defect_tolerance = 1e-5;
  opts.num_threads = cfg.num_threads;
  opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                        ? ct::LQOCSolver::Backend::kHpipm
                        : ct::LQOCSolver::Backend::kAuto;

  ct::GNMS gnms(dyn, cost, cfg.horizon, cfg.dt, opts);
  gnms.SetInputBounds(u_lb, u_ub);
  const auto h_sz = static_cast<std::size_t>(cfg.horizon);
  gnms.SetInitialGuess(std::vector<ct::Vector>(h_sz + 1, x0),
                       std::vector<ct::Vector>(h_sz, u_hover));

  // 4. Trajectory Optimization Solve
  ct::StateFeedbackPolicy policy(ql::kStateDim, ql::kControlDim, cfg.horizon);
  const auto t0 = std::chrono::steady_clock::now();
  const auto res = gnms.Solve(x0, policy);
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();

  // 5. Diagnostics & Optional CSV Export
  const ct::Vector& xf = gnms.x_trajectory().back();
  const double pos_err = (xf.head<3>() - x_goal.head<3>()).norm();
  const double swing_err = xf.segment<2>(6).norm();

  if (!csv_path.empty()) {
    WriteTrajectoryCsv(csv_path, cfg.dt, params, gnms.x_trajectory(),
                       gnms.u_trajectory(), u_hover);
  }

  std::cout << "[02_quadrotor_swung_load] converged=" << res.converged
            << ", iters=" << res.iterations << ", time=" << ms
            << " ms, final_pos_err=" << pos_err
            << " m, final_swing=" << swing_err
            << " rad, defect=" << res.final_defect_l1 << "\n";
  return (res.converged && pos_err < 0.05 && swing_err < 0.05) ? 0 : 1;
}
