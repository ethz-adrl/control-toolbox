/// @file 03_panda_taskspace_mpc.cpp
/// @brief Zero-to-MPC 03: Real-time SE(3) end-effector figure-8 tracking on the
///        7-DOF Franka Emika Panda arm using Pinocchio + GnmsMPC.
///
/// Model:     ct::models::UrdfPath("panda") via ct::PinocchioDynamics (nx=14,
/// nu=7) Cost:      TaskSpacePoseTimeVarying (SO(3) left-inverse-Jacobian
/// Gauss-Newton) Solver:    ct::GnmsMPC (HPIPM QP backend, ±pin.EffortLimits())
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target ct_ex_03_panda_mpc
///   ./build/ct/ct_ex_03_panda_mpc [--csv panda_mpc.csv]
///
/// Key knobs to modify: `Config::dt`, `Config::horizon`, `Config::w_lissajous`,
/// `Config::q_pos`, and `Config::q_rot`.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

#include "ct/ct.hpp"
#include "ct/models/assets.hpp"
#include "ct/pinocchio.hpp"

namespace {

struct Config {
  double dt = 0.02;
  int horizon = 22;     // 0.44 s MPC preview
  int sim_steps = 160;  // 3.20 s closed-loop tracking
  double joint_damping = 0.4;
  double w_lissajous = 2.0;  // figure-8 frequency (rad/s)
  double q_pos = 600.0;
  double q_rot = 20.0;
  int mpc_max_iters = 4;
  int num_threads = 2;
};

void WriteCsvHeader(std::ofstream& csv) {
  csv << "t,q0,q1,q2,q3,q4,q5,q6,ee_x,ee_y,ee_z,ref_x,ref_y,ref_z,solve_ms";
  for (int l = 0; l <= 7; ++l) {
    csv << ",l" << l << "_x,l" << l << "_y,l" << l << "_z";
  }
  csv << "\n";
}

void WriteCsvRow(std::ofstream& csv, const ct::PinocchioDynamics& pin, double t,
                 const ct::Vector& x, const ct::Vector& p_ee,
                 const ct::Vector& p_ref, double solve_ms) {
  const int nu = pin.nu();
  csv << std::setprecision(7) << t;
  for (int i = 0; i < nu; ++i) csv << "," << x(i);
  csv << "," << p_ee(0) << "," << p_ee(1) << "," << p_ee(2) << "," << p_ref(0)
      << "," << p_ref(1) << "," << p_ref(2) << "," << solve_ms;
  for (int l = 0; l <= 7; ++l) {
    const ct::Vector pl =
        pin.FramePosition(x.head(nu), pin.FrameId("link" + std::to_string(l)));
    csv << "," << pl(0) << "," << pl(1) << "," << pl(2);
  }
  csv << "\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string csv_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: ct_ex_03_panda_mpc [--csv path.csv] [--help]\n";
      return 0;
    }
    if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    }
  }

  const Config cfg;

  // 1. Model & Analytical Pinocchio ABA Dynamics
  ct::PinocchioDynamics pin =
      ct::PinocchioDynamics::FromUrdf(ct::models::UrdfPath("panda"), false);
  pin.set_joint_damping(cfg.joint_damping);
  const int nx = pin.nx();
  const int nu = pin.nu();
  const ct::DiscreteDynamics dyn = pin.AsDiscreteDynamics(cfg.dt, 1, true);

  // Ready posture (elbow bent forward, wrist down)
  ct::Vector x0 = ct::Vector::Zero(nx);
  x0.head(nu) << 0.0, -0.55, 0.0, -2.15, 0.0, 1.60, 0.785;
  const int ee_id = pin.FrameId("ee_frame");
  ct::Vector p_center(3);
  ct::Matrix R_nominal(3, 3);
  pin.FramePose(x0.head(nu), ee_id, ct::VectorRef(p_center),
                ct::MatrixRef(R_nominal));

  // 2. Time-Varying SE(3) Figure-8 Objective + Posture Regularization
  const double w = cfg.w_lissajous;
  auto ref_fn = [p_center, R_nominal, w](double t, ct::VectorRef p_ref,
                                         ct::MatrixRef R_ref) {
    p_ref(0) = p_center(0) + 0.08 * std::sin(2.0 * w * t);
    p_ref(1) = p_center(1) + 0.16 * std::sin(w * t);
    p_ref(2) = p_center(2) + 0.07 * (1.0 - std::cos(w * t));
    const Eigen::AngleAxisd tilt(0.22 * std::sin(w * t),
                                 Eigen::Vector3d::UnitY());
    R_ref = R_nominal * tilt.toRotationMatrix();
  };

  ct::CostModel cost = ct::CostModel::Composite(nx, nu);
  const ct::Matrix Q_pos = ct::Matrix::Identity(3, 3) * cfg.q_pos;
  const ct::Matrix Q_rot = ct::Matrix::Identity(3, 3) * cfg.q_rot;
  cost.AddStageTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "ee_frame", Q_pos, Q_rot, ref_fn, Q_pos * 2.5, Q_rot * 2.5));
  cost.AddTerminalTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "ee_frame", Q_pos, Q_rot, ref_fn, Q_pos * 2.5, Q_rot * 2.5));

  ct::Matrix Q_reg = ct::Matrix::Zero(nx, nx);
  Q_reg.diagonal().head(nu).setConstant(0.05);
  Q_reg.diagonal().tail(nu).setConstant(0.20);
  const ct::Matrix R_reg = ct::Matrix::Identity(nu, nu) * 5e-4;
  const ct::CostTerm reg = ct::CostTerm::Quadratic(
      Q_reg, R_reg, x0, ct::Vector::Zero(nu), ct::Matrix(), Q_reg * 2.0);
  cost.AddStageTerm(reg);
  cost.AddTerminalTerm(reg);

  // 3. Receding-Horizon GnmsMPC with Torque Bounds
  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.max_iterations = cfg.mpc_max_iters;
  opts.num_threads = cfg.num_threads;
  opts.lm_init = 1e-2;
  opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                        ? ct::LQOCSolver::Backend::kHpipm
                        : ct::LQOCSolver::Backend::kAuto;

  ct::GnmsMPC mpc(dyn, cost, cfg.horizon, cfg.dt, opts);
  mpc.solver().SetInputBounds(-pin.EffortLimits(), pin.EffortLimits());

  // 4. Closed-Loop Tracking Simulation
  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    if (!csv.is_open()) {
      std::cerr << "Failed to open CSV output: " << csv_path << "\n";
      return 1;
    }
    WriteCsvHeader(csv);
  }

  ct::Vector x = x0;
  ct::Vector xn(nx);
  ct::Vector u = ct::Vector::Zero(nu);
  ct::Vector p_ee(3), p_r(3);
  ct::Matrix R_ee(3, 3), R_r(3, 3);
  double sum_ms = 0.0;
  double max_err = 0.0;

  for (int k = 0; k < cfg.sim_steps; ++k) {
    const double t = k * cfg.dt;
    const auto t0 = std::chrono::steady_clock::now();
    (void)mpc.Step(t, x, ct::VectorRef(u));
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
    sum_ms += ms;

    pin.FramePose(x.head(nu), ee_id, ct::VectorRef(p_ee), ct::MatrixRef(R_ee));
    ref_fn(t, ct::VectorRef(p_r), ct::MatrixRef(R_r));
    if (k > 30) {
      max_err = std::max(max_err, (p_ee - p_r).norm());
    }
    if (csv.is_open()) {
      WriteCsvRow(csv, pin, t, x, p_ee, p_r, ms);
    }
    dyn.Evaluate(t, x, u, ct::VectorRef(xn));
    x = xn;
  }

  // 5. Diagnostics & Pass Check
  std::cout << "[03_panda_taskspace_mpc] avg_mpc=" << (sum_ms / cfg.sim_steps)
            << " ms, steady_pos_err=" << max_err << " m\n";
  return (max_err < 0.03) ? 0 : 1;
}
