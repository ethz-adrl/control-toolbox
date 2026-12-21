/// @file 08_panda_cluttered_reaching.cpp
/// @brief Zero-to-MPC 08: Single-arm 7-DOF Franka Panda reaching around 3D
///        obstacles using Pinocchio kinematics and GNMS.
///
/// Model:     Kinematic ZOH double integrator over Panda joints (nx=14, nu=7)
///            with ct::PinocchioDynamics FK & analytical frame Jacobians.
/// Solver:    ct::GNMS::Options::Offline() with box limits and 48 signed-
///            distance obstacle/tabletop constraints (`AddPathConstraint` /
///            `AddTerminalConstraint`), starting from a colliding straight-line
///            interpolation.
///
/// Build & run:
///   cmake --preset ct
///   cmake --build --preset ct --target ct_ex_08_panda_cluttered
///   ./build/ct/ct_ex_08_panda_cluttered [--csv panda_cluttered.csv]

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "ct/ct.hpp"
#include "ct/models/assets.hpp"
#include "ct/pinocchio.hpp"

namespace {

struct Config {
  double dt = 0.05;
  int horizon = 40;           // 2.0 s reaching motion
  double safe_margin = 0.02;  // 20 mm clearance buffer
  double z_table = 0.08;
  double acc_limit = 8.0;
  double vel_scale = 0.80;
  double tol_goal = 0.025;
  int max_iterations = 80;
};

struct Capsule {
  Eigen::Vector3d a;
  Eigen::Vector3d b;
  double radius = 0.0;
};

struct ArmSphere {
  int frame_id = 0;
  double radius = 0.0;
};

Eigen::Vector3d ClosestPointOnSegment(const Eigen::Vector3d& p,
                                      const Eigen::Vector3d& a,
                                      const Eigen::Vector3d& b) {
  const Eigen::Vector3d ab = b - a;
  const double denom = ab.squaredNorm();
  if (denom < 1e-12) {
    return a;
  }
  const double t = std::clamp((p - a).dot(ab) / denom, 0.0, 1.0);
  return a + t * ab;
}

class ClutteredScene {
 public:
  ClutteredScene(ct::PinocchioDynamics pin, const Config& cfg)
      : pin_(std::move(pin)),
        z_table_(cfg.z_table),
        safe_margin_(cfg.safe_margin),
        nq_(pin_.nq()),
        nx_(pin_.nx()) {
    const std::array<const char*, 6> link_names = {
        "link2", "link3", "link4", "link5", "link7", "ee_frame"};
    const std::array<double, 6> link_radii = {0.072, 0.075, 0.075,
                                              0.065, 0.058, 0.055};
    for (std::size_t i = 0; i < link_names.size(); ++i) {
      spheres_.push_back(ArmSphere{
          .frame_id = pin_.FrameId(link_names[i]),
          .radius = link_radii[i],
      });
    }

    // Seven 3D obstacles creating a dense central partition, overhead crossbar,
    // and flanking posts that cut directly across the straight-line reach.
    obstacles_ = {
        Capsule{
            .a = {0.40, 0.00, 0.08}, .b = {0.40, 0.00, 0.56}, .radius = 0.085},
        Capsule{
            .a = {0.26, -0.22, 0.44}, .b = {0.58, 0.20, 0.47}, .radius = 0.055},
        Capsule{.a = {0.48, -0.18, 0.08},
                .b = {0.48, -0.18, 0.40},
                .radius = 0.060},
        Capsule{
            .a = {0.36, 0.20, 0.08}, .b = {0.36, 0.20, 0.44}, .radius = 0.055},
        Capsule{
            .a = {0.54, 0.02, 0.26}, .b = {0.54, 0.02, 0.26}, .radius = 0.095},
        Capsule{
            .a = {0.28, 0.05, 0.10}, .b = {0.28, 0.05, 0.34}, .radius = 0.065},
        Capsule{
            .a = {0.46, -0.05, 0.62}, .b = {0.46, 0.12, 0.62}, .radius = 0.055},
    };

    x_buf_.setZero(nx_);
    p_buf_.resize(3);
    R_buf_.resize(3, 3);
    Jp_buf_.resize(3, nx_);
    Jr_buf_.resize(3, nx_);
  }

  [[nodiscard]] int num_constraints() const {
    return static_cast<int>(spheres_.size() * (obstacles_.size() + 1U));
  }

  void Evaluate(const ct::ConstVectorRef& q, ct::VectorRef* g,
                ct::MatrixRef* J_q) const {
    x_buf_.head(nq_) = q;
    if (J_q != nullptr) {
      J_q->setZero();
    }
    int row = 0;
    for (const ArmSphere& sp : spheres_) {
      pin_.StateFramePoseAndJacobian(
          x_buf_, sp.frame_id, ct::VectorRef(p_buf_), ct::MatrixRef(R_buf_),
          ct::MatrixRef(Jp_buf_), ct::MatrixRef(Jr_buf_));
      const Eigen::Vector3d p(p_buf_(0), p_buf_(1), p_buf_(2));
      const auto Jp = Jp_buf_.leftCols(nq_);

      for (const Capsule& obs : obstacles_) {
        const Eigen::Vector3d c = ClosestPointOnSegment(p, obs.a, obs.b);
        const Eigen::Vector3d diff = p - c;
        const double dist = std::max(1e-9, diff.norm());
        if (g != nullptr) {
          (*g)(row) = dist - (sp.radius + obs.radius + safe_margin_);
        }
        if (J_q != nullptr) {
          J_q->row(row).noalias() = (diff / dist).transpose() * Jp;
        }
        ++row;
      }

      // Tabletop floor clearance: p_z - (z_table + sp.radius + safe_margin) >=
      // 0.
      if (g != nullptr) {
        (*g)(row) = p.z() - (z_table_ + sp.radius + safe_margin_);
      }
      if (J_q != nullptr) {
        J_q->row(row).noalias() = Jp.row(2);
      }
      ++row;
    }
  }

 private:
  ct::PinocchioDynamics pin_;
  double z_table_ = 0.08;
  double safe_margin_ = 0.02;
  int nq_ = 0;
  int nx_ = 0;
  std::vector<ArmSphere> spheres_;
  std::vector<Capsule> obstacles_;
  mutable ct::Vector x_buf_;
  mutable ct::Vector p_buf_;
  mutable ct::Matrix R_buf_;
  mutable ct::Matrix Jp_buf_;
  mutable ct::Matrix Jr_buf_;
};

ct::DiscreteDynamics BuildJointDoubleIntegrator(int nq, double dt) {
  const int nx = 2 * nq;
  ct::Matrix Ac = ct::Matrix::Zero(nx, nx);
  ct::Matrix Bc = ct::Matrix::Zero(nx, nq);
  Ac.topRightCorner(nq, nq).setIdentity();
  Bc.bottomRows(nq).setIdentity();
  return ct::DiscreteDynamics::FromContinuousLTI(Ac, Bc, dt);
}

}  // namespace

int main(int argc, char** argv) {
  std::string csv_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      std::cout
          << "Usage: ct_ex_08_panda_cluttered [--csv path.csv] [--help]\n";
      return 0;
    }
    if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    }
  }

  const Config cfg;
  ct::PinocchioDynamics pin =
      ct::PinocchioDynamics::FromUrdf(ct::models::UrdfPath("panda"), false);
  const int nq = pin.nq();
  const int nx = 2 * nq;
  const int nu = nq;

  const ct::DiscreteDynamics dyn = BuildJointDoubleIntegrator(nq, cfg.dt);
  const ClutteredScene scene(pin, cfg);
  const int n_obs = scene.num_constraints();
  const int ee_id = pin.FrameId("ee_frame");

  // 1. Collision-free start/goal postures on opposite sides of the clutter.
  ct::Vector q_start(nq), q_goal(nq);
  q_start << -0.85, -0.25, -0.10, -2.05, 0.0, 1.80, 0.785;
  q_goal << 0.85, -0.25, 0.10, -1.95, 0.0, 1.70, 0.785;

  ct::Vector p_goal(3);
  ct::Matrix R_goal(3, 3);
  pin.FramePose(q_goal, ee_id, ct::VectorRef(p_goal), ct::MatrixRef(R_goal));

  ct::Vector x0 = ct::Vector::Zero(nx);
  ct::Vector x_goal = ct::Vector::Zero(nx);
  x0.head(nq) = q_start;
  x_goal.head(nq) = q_goal;

  ct::Vector x_lb(nx), x_ub(nx), u_lb(nu), u_ub(nu);
  x_lb << pin.LowerPositionLimits(), -cfg.vel_scale * pin.VelocityLimits();
  x_ub << pin.UpperPositionLimits(), cfg.vel_scale * pin.VelocityLimits();
  u_lb.setConstant(-cfg.acc_limit);
  u_ub.setConstant(cfg.acc_limit);

  // 2. Colliding straight-line quintic initial guess.
  std::vector<ct::Vector> x_init(static_cast<std::size_t>(cfg.horizon) + 1U,
                                 ct::Vector::Zero(nx));
  std::vector<ct::Vector> u_init(static_cast<std::size_t>(cfg.horizon),
                                 ct::Vector::Zero(nu));
  const ct::Vector dq = q_goal - q_start;
  const double total_time = cfg.horizon * cfg.dt;
  x_init[0] = x0;
  for (int k = 0; k < cfg.horizon; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    const double tau = ((k + 0.5) * cfg.dt) / total_time;
    const double a_scale =
        (60.0 * tau - 180.0 * tau * tau + 120.0 * tau * tau * tau) /
        (total_time * total_time);
    u_init[idx] = dq * a_scale;
    dyn.Evaluate(k * cfg.dt, x_init[idx], u_init[idx], x_init[idx + 1U]);
  }

  ct::Vector g_tmp(n_obs);
  ct::VectorRef g_tmp_ref(g_tmp);
  double init_min_clr = std::numeric_limits<double>::infinity();
  for (int k = 1; k <= cfg.horizon; ++k) {
    scene.Evaluate(x_init[static_cast<std::size_t>(k)].head(nq), &g_tmp_ref,
                   nullptr);
    init_min_clr = std::min(init_min_clr, g_tmp.minCoeff());
  }

  // 3. Smooth trajectory + terminal SE(3) task-space pose objective.
  ct::Vector q_diag = ct::Vector::Zero(nx);
  q_diag.tail(nq).setConstant(0.05);
  ct::Vector qf_diag = ct::Vector::Zero(nx);
  qf_diag.head(nq).setConstant(0.5);
  qf_diag.tail(nq).setConstant(20.0);
  const ct::Matrix Q = q_diag.asDiagonal();
  const ct::Matrix R = ct::Matrix::Identity(nu, nu) * 0.01;
  const ct::Matrix Qf = qf_diag.asDiagonal();

  ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf, x_goal);
  cost.AddTerminalTerm(pin.CreateTaskSpacePoseCost(
      "ee_frame", ct::Matrix(), ct::Matrix(), p_goal, R_goal,
      ct::Matrix::Identity(3, 3) * 800.0, ct::Matrix::Identity(3, 3) * 40.0));

  // 4. Configure GNMS with standard hard path constraints + Offline defaults.
  ct::GNMS::Options opts = ct::GNMS::Options::Offline();
  opts.max_iterations = cfg.max_iterations;

  ct::GNMS solver(dyn, cost, cfg.horizon, cfg.dt, opts);
  solver.SetInputBounds(u_lb, u_ub);
  solver.SetStateBounds(x_lb, x_ub);

  const ct::Vector g_lb = ct::Vector::Zero(n_obs);
  const ct::Vector g_ub =
      ct::Vector::Constant(n_obs, std::numeric_limits<double>::infinity());
  auto path_eval = [&scene, nq](double, const ct::ConstVectorRef& x,
                                const ct::ConstVectorRef&, ct::VectorRef g) {
    ct::VectorRef g_ref(g);
    scene.Evaluate(x.head(nq), &g_ref, nullptr);
  };
  auto path_jac = [&scene, nq](double, const ct::ConstVectorRef& x,
                               const ct::ConstVectorRef&, ct::MatrixRef C,
                               ct::MatrixRef D) {
    C.setZero();
    D.setZero();
    ct::MatrixRef Jq(C.leftCols(nq));
    scene.Evaluate(x.head(nq), nullptr, &Jq);
  };
  auto term_eval = [&scene, nq](double, const ct::ConstVectorRef& x,
                                ct::VectorRef g) {
    ct::VectorRef g_ref(g);
    scene.Evaluate(x.head(nq), &g_ref, nullptr);
  };
  auto term_jac = [&scene, nq](double, const ct::ConstVectorRef& x,
                               ct::MatrixRef C) {
    C.setZero();
    ct::MatrixRef Jq(C.leftCols(nq));
    scene.Evaluate(x.head(nq), nullptr, &Jq);
  };
  solver.AddPathConstraint(n_obs, path_eval, g_lb, g_ub, path_jac);
  solver.AddTerminalConstraint(n_obs, term_eval, g_lb, g_ub, term_jac);
  solver.SetInitialGuess(x_init, u_init);

  // 5. Solve and verify clearance, goal accuracy, and box bounds.
  ct::StateFeedbackPolicy policy;
  const auto t_start = std::chrono::steady_clock::now();
  const ct::GNMS::Result res = solver.Solve(x0, policy);
  const double solve_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t_start)
                              .count();

  double final_min_clr = std::numeric_limits<double>::infinity();
  for (int k = 1; k <= cfg.horizon; ++k) {
    scene.Evaluate(solver.x_trajectory()[static_cast<std::size_t>(k)].head(nq),
                   &g_tmp_ref, nullptr);
    final_min_clr = std::min(final_min_clr, g_tmp.minCoeff());
  }
  const ct::Vector p_final =
      pin.FramePosition(solver.x_trajectory().back().head(nq), ee_id);
  const double goal_err = (p_final - p_goal).norm();

  if (!csv_path.empty()) {
    std::ofstream csv(csv_path);
    if (!csv.is_open()) {
      std::cerr << "Failed to open CSV output: " << csv_path << "\n";
      return 1;
    }
    csv << "k,t,min_clr";
    for (int j = 0; j < nq; ++j) {
      csv << ",q" << j;
    }
    csv << ",ee_x,ee_y,ee_z\n";
    for (int k = 0; k <= cfg.horizon; ++k) {
      const ct::Vector& xk = solver.x_trajectory()[static_cast<std::size_t>(k)];
      scene.Evaluate(xk.head(nq), &g_tmp_ref, nullptr);
      const ct::Vector ee = pin.FramePosition(xk.head(nq), ee_id);
      csv << k << "," << (k * cfg.dt) << "," << g_tmp.minCoeff();
      for (int j = 0; j < nq; ++j) {
        csv << "," << xk(j);
      }
      csv << "," << ee(0) << "," << ee(1) << "," << ee(2) << "\n";
    }
  }

  std::cout << std::fixed << std::setprecision(4)
            << "[08_panda_cluttered] conv=" << res.converged
            << " iters=" << res.iterations << " solve_ms=" << solve_ms
            << " init_min_clr=" << init_min_clr
            << " m final_min_clr=" << final_min_clr
            << " m goal_err=" << goal_err
            << " m viol=" << res.max_constraint_violation << "\n";

  const bool passed = res.converged && goal_err < cfg.tol_goal &&
                      final_min_clr >= -1e-3 &&
                      res.max_constraint_violation < 1e-3;
  return passed ? 0 : 1;
}
