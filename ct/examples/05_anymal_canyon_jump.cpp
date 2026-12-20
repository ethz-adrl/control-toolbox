/// @file 05_anymal_canyon_jump.cpp
/// @brief Zero-to-MPC 05: Dynamic 1.1 m canyon jump for the 37-state ANYmal C
///        quadruped via Pinocchio ABA, analytical contact derivatives, & GNMS.
///
/// Model:     ct::models::UrdfPath("anymal_c") with floating base (nx=37,
/// nu=12)
///            x = [p_base(3), quat_xyzw(4), q_joints(12), v_base_local(6),
///            dq(12)]
/// Contact:   TerrainKind::kCanyon (gap in x in [0.95, 2.05] m, 1.5 m deep)
///            using two-stage contact stiffness continuation (8 -> 10
///            substeps).
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_05_anymal_canyon
///   ./build/ct/ct_ex_05_anymal_canyon [--csv anymal_canyon.csv]
///
/// Key knobs to modify: `Config::canyon_x0`, `Config::canyon_x1`,
/// `Config::x_land`, `Config::t_takeoff`, `Config::t_land`, and `stages`.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ct/ct.hpp"
#include "ct/models/assets.hpp"
#include "ct/pinocchio.hpp"

namespace {

struct Config {
  double horizon_sec = 2.60;
  double dt = 0.01;         // N = 260 shooting intervals
  double canyon_x0 = 0.95;  // canyon start (m)
  double canyon_x1 = 2.05;  // canyon end (m) -> 1.10 m gap
  double canyon_depth = 1.5;
  double x_takeoff = 0.68;
  double x_land = 2.38;
  double x_end = 3.00;
  double t_approach = 0.65;
  double t_takeoff = 0.85;
  double t_land = 1.50;
  double torque_limit = 200.0;
  int num_threads = 4;
};

struct LegIndices {
  int lf_haa, lf_hfe, lf_kfe;
  int rf_haa, rf_hfe, rf_kfe;
  int lh_haa, lh_hfe, lh_kfe;
  int rh_haa, rh_hfe, rh_kfe;
};

// Maps joint indices by name (URDF parsers order sibling subtrees
// alphabetically: LF, LH, RF, RH).
LegIndices ResolveLegJoints(const ct::PinocchioDynamics& pin) {
  const auto& names = pin.joint_names();
  auto idx = [&](const std::string& name) {
    for (int i = 0; i < pin.nu(); ++i) {
      if (names[static_cast<std::size_t>(i)] == name) return i;
    }
    throw std::runtime_error("Missing joint: " + name);
  };
  return {.lf_haa = idx("LF_HAA"),
          .lf_hfe = idx("LF_HFE"),
          .lf_kfe = idx("LF_KFE"),
          .rf_haa = idx("RF_HAA"),
          .rf_hfe = idx("RF_HFE"),
          .rf_kfe = idx("RF_KFE"),
          .lh_haa = idx("LH_HAA"),
          .lh_hfe = idx("LH_HFE"),
          .lh_kfe = idx("LH_KFE"),
          .rh_haa = idx("RH_HAA"),
          .rh_hfe = idx("RH_HFE"),
          .rh_kfe = idx("RH_KFE")};
}

double SmoothStep(double s) {
  s = std::clamp(s, 0.0, 1.0);
  return 0.5 * (1.0 - std::cos(std::numbers::pi * s));
}

// Solves static flat-ground standing height (pz), pitch, and holding torques.
std::pair<ct::Vector, ct::Vector> FindStaticEquilibrium(
    const ct::PinocchioDynamics& proto, const ct::Vector& q_joints) {
  ct::PinocchioDynamics dyn(proto);
  const int nx = dyn.nx();
  const int nq = dyn.nq();
  const int nu = dyn.nu();

  auto eval_eq = [&](double pz, double pitch, ct::Vector& u_out) {
    ct::Vector x = ct::Vector::Zero(nx);
    const Eigen::Quaterniond q(
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));
    x(2) = pz;
    x(3) = q.x();
    x(4) = q.y();
    x(5) = q.z();
    x(6) = q.w();
    x.segment(7, nu) = q_joints;

    const ct::Vector u0 = ct::Vector::Zero(nu);
    ct::Vector dx0(nx), dx1(nx);
    dyn.Evaluate(0.0, x, u0, ct::VectorRef(dx0));
    ct::Matrix Minv(nu, nu);
    for (int j = 0; j < nu; ++j) {
      ct::Vector up = u0;
      up(j) += 1.0;
      dyn.Evaluate(0.0, x, up, ct::VectorRef(dx1));
      Minv.col(j) = dx1.tail(nu) - dx0.tail(nu);
    }
    u_out = -Minv.colPivHouseholderQr().solve(dx0.tail(nu));
    dyn.Evaluate(0.0, x, u_out, ct::VectorRef(dx1));
    return std::make_pair(x, dx1);
  };

  double pz = 0.50;
  double pitch = 0.0;
  ct::Vector u_eq(nu);
  for (int it = 0; it < 12; ++it) {
    auto [x, dx] = eval_eq(pz, pitch, u_eq);
    const double az = dx(nq + 2);
    const double ap = dx(nq + 4);
    if (std::abs(az) < 1e-8 && std::abs(ap) < 1e-8) break;
    constexpr double kEps = 1e-5;
    auto [x1, dx1] = eval_eq(pz + kEps, pitch, u_eq);
    auto [x2, dx2] = eval_eq(pz, pitch + kEps, u_eq);
    Eigen::Matrix2d J;
    J << (dx1(nq + 2) - az) / kEps, (dx2(nq + 2) - az) / kEps,
        (dx1(nq + 4) - ap) / kEps, (dx2(nq + 4) - ap) / kEps;
    const Eigen::Vector2d step =
        -J.colPivHouseholderQr().solve(Eigen::Vector2d(az, ap));
    pz += std::clamp(step(0), -0.05, 0.05);
    pitch += std::clamp(step(1), -0.05, 0.05);
  }
  auto [x_eq, dx_eq] = eval_eq(pz, pitch, u_eq);
  (void)dx_eq;
  return {x_eq, u_eq};
}

void WriteAnymalCsv(const std::string& path, double dt,
                    const ct::PinocchioDynamics& pin,
                    const std::vector<ct::Vector>& x_traj,
                    const std::vector<ct::Vector>& u_traj,
                    const ct::Vector& u_stand) {
  const int nq = pin.nq();
  const int nu = pin.nu();
  const int N = static_cast<int>(u_traj.size());
  std::vector<int> vis_ids;
  std::ofstream out(path);
  if (!out.is_open()) {
    throw std::runtime_error("Failed to open CSV output: " + path);
  }
  out << std::setprecision(7) << "t,px,py,pz,qx,qy,qz,qw";
  for (int i = 0; i < nu; ++i) out << ",q" << i;
  for (int i = 0; i < nu; ++i) out << ",u" << i;
  for (const char* leg : {"LF", "RF", "LH", "RH"}) {
    for (const char* part : {"HAA", "THIGH", "SHANK", "FOOT"}) {
      const std::string tag = std::string(leg) + "_" + part;
      out << "," << tag << "_x," << tag << "_y," << tag << "_z";
      vis_ids.push_back(pin.FrameId(tag));
    }
  }
  out << "\n";

  const auto n_sz = static_cast<std::size_t>(N);
  for (std::size_t k = 0; k <= n_sz; ++k) {
    const ct::Vector& xk = x_traj[k];
    const ct::Vector& uk = (k < n_sz) ? u_traj[k] : u_stand;
    out << static_cast<double>(k) * dt << "," << xk(0) << "," << xk(1) << ","
        << xk(2) << "," << xk(3) << "," << xk(4) << "," << xk(5) << ","
        << xk(6);
    for (int i = 0; i < nu; ++i) out << "," << xk(7 + i);
    for (int i = 0; i < nu; ++i) out << "," << uk(i);
    for (const int fid : vis_ids) {
      const ct::Vector pf = pin.FramePosition(xk.head(nq), fid);
      out << "," << pf(0) << "," << pf(1) << "," << pf(2);
    }
    out << "\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string csv_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: ct_ex_05_anymal_canyon [--csv path.csv] [--help]\n";
      return 0;
    }
    if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    }
  }

  const Config cfg;
  const std::vector<std::string> feet = {"LF_FOOT", "RF_FOOT", "LH_FOOT",
                                         "RH_FOOT"};

  // 1. Model, Canyon Contact Terrain, and Static Equilibrium
  ct::ContactParams cp_base;
  cp_base.terrain = ct::TerrainKind::kCanyon;
  cp_base.canyon_x0 = cfg.canyon_x0;
  cp_base.canyon_x1 = cfg.canyon_x1;
  cp_base.canyon_depth = cfg.canyon_depth;
  cp_base.canyon_edge_k = 40.0;
  cp_base.k = 3500.0;
  cp_base.d_xy = 220.0;
  cp_base.d_z = 100.0;
  cp_base.alpha = 32.0;
  cp_base.alpha_n = 32.0;

  ct::PinocchioDynamics pin = ct::PinocchioDynamics::FromUrdf(
      ct::models::UrdfPath("anymal_c"), true, cp_base, feet);
  pin.set_joint_damping(0.3);
  cp_base.MatchEquilibriumHeight(pin.total_mass(), 4, 0.0);
  pin.set_contact_params(cp_base);

  const int nx = pin.nx();  // 37
  const int nq = pin.nq();  // 19
  const int nu = pin.nu();  // 12
  const LegIndices lj = ResolveLegJoints(pin);

  ct::Vector q_stand = ct::Vector::Zero(nu);
  for (int hi : {lj.lf_hfe, lj.rf_hfe}) q_stand(hi) = 0.42;
  for (int ki : {lj.lf_kfe, lj.rf_kfe}) q_stand(ki) = -0.84;
  for (int hi : {lj.lh_hfe, lj.rh_hfe}) q_stand(hi) = -0.42;
  for (int ki : {lj.lh_kfe, lj.rh_kfe}) q_stand(ki) = 0.84;

  const auto [x_stand, u_stand] = FindStaticEquilibrium(pin, q_stand);
  const double z0 = x_stand(2);
  const int N = static_cast<int>(std::round(cfg.horizon_sec / cfg.dt));

  // 2. Ballistic Leap Reference + Joint Barrier Cost Model
  auto make_ref = [&](double t, ct::VectorRef xr, ct::VectorRef ur) {
    xr = x_stand;
    ur = u_stand;
    double px = 0.0, pz = z0, vx = 0.0, vz = 0.0, pitch = 0.0, tuck = 0.0;
    const double t_fl = cfg.t_land - cfg.t_takeoff;
    const double v_to_z = 0.5 * 9.81 * t_fl;

    if (t < cfg.t_approach) {
      const double s = SmoothStep(t / cfg.t_approach);
      px = cfg.x_takeoff * s;
      vx = cfg.x_takeoff * 0.5 * std::numbers::pi / cfg.t_approach *
           std::sin(std::numbers::pi * t / cfg.t_approach);
    } else if (t < cfg.t_takeoff) {
      const double s = (t - cfg.t_approach) / (cfg.t_takeoff - cfg.t_approach);
      const double ss = SmoothStep(s);
      px = cfg.x_takeoff + 0.16 * s;
      vx = (cfg.x_land - cfg.x_takeoff) / t_fl * ss;
      pz = z0 - 0.10 * std::sin(std::numbers::pi * s) + 0.05 * ss;
      vz = v_to_z * ss;
      pitch = -0.18 * ss;
      tuck = 0.40 * std::sin(std::numbers::pi * s);
    } else if (t < cfg.t_land) {
      const double tau = t - cfg.t_takeoff;
      const double s = tau / t_fl;
      vx = (cfg.x_land - (cfg.x_takeoff + 0.16)) / t_fl;
      px = (cfg.x_takeoff + 0.16) + vx * tau;
      pz = (z0 + 0.05) + v_to_z * tau - 0.5 * 9.81 * tau * tau;
      vz = v_to_z - 9.81 * tau;
      pitch = -0.18 * (1.0 - 2.0 * s);
      tuck = 0.60 * std::sin(std::numbers::pi * s);
      ur.setZero();
    } else {
      const double tau = t - cfg.t_land;
      const double s = SmoothStep(tau / (cfg.horizon_sec - cfg.t_land));
      px = cfg.x_land + (cfg.x_end - cfg.x_land) * s;
      vx = (cfg.x_end - cfg.x_land) * 0.5 * std::numbers::pi /
           (cfg.horizon_sec - cfg.t_land) *
           std::sin(std::numbers::pi * tau / (cfg.horizon_sec - cfg.t_land));
      pz = z0 - 0.08 * std::sin(std::numbers::pi * std::min(1.0, tau / 0.30)) *
                    (1.0 - s);
      pitch = 0.16 * (1.0 - SmoothStep(tau / 0.35));
    }

    const Eigen::Quaterniond q(
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));
    xr.head<3>() << px, 0.0, pz;
    xr.segment<4>(3) << q.x(), q.y(), q.z(), q.w();
    for (int hi : {lj.lf_hfe, lj.rf_hfe}) xr(7 + hi) = 0.42 + 0.25 * tuck;
    for (int ki : {lj.lf_kfe, lj.rf_kfe}) xr(7 + ki) = -0.84 - 0.50 * tuck;
    for (int hi : {lj.lh_hfe, lj.rh_hfe}) xr(7 + hi) = -0.42 - 0.25 * tuck;
    for (int ki : {lj.lh_kfe, lj.rh_kfe}) xr(7 + ki) = 0.84 + 0.50 * tuck;
    xr.segment<3>(nq) =
        q.toRotationMatrix().transpose() * Eigen::Vector3d(vx, 0.0, vz);
  };

  auto cost = ct::CostModel::Composite(nx, nu);
  ct::Matrix Q_tv = ct::Matrix::Identity(nx, nx) * 1e-3;
  Q_tv.diagonal().head<7>() << 25.0, 30.0, 45.0, 60.0, 15.0, 60.0, 15.0;
  for (int hi : {lj.lf_haa, lj.rf_haa, lj.lh_haa, lj.rh_haa}) {
    Q_tv(7 + hi, 7 + hi) = 5.0;
  }
  for (int ji : {lj.lf_hfe, lj.lf_kfe, lj.rf_hfe, lj.rf_kfe, lj.lh_hfe,
                 lj.lh_kfe, lj.rh_hfe, lj.rh_kfe}) {
    Q_tv(7 + ji, 7 + ji) = 0.6;
  }
  Q_tv.diagonal().segment<6>(nq) << 4.0, 2.0, 1.5, 1.5, 0.5, 1.5;
  Q_tv.diagonal().tail(nu).setConstant(0.02);
  cost.AddStageTerm(ct::CostTerm::QuadraticTimeVarying(
      Q_tv, ct::Matrix::Identity(nu, nu) * 3e-4, make_ref));

  const double inf = std::numeric_limits<double>::infinity();
  ct::Vector x_lb = ct::Vector::Constant(nx, -inf);
  ct::Vector x_ub = ct::Vector::Constant(nx, inf);
  x_lb(2) = 0.28;
  x_ub(2) = 1.65;
  for (int hi : {lj.lf_haa, lj.rf_haa, lj.lh_haa, lj.rh_haa}) {
    x_lb(7 + hi) = -0.55;
    x_ub(7 + hi) = 0.55;
  }
  for (int hi : {lj.lf_hfe, lj.rf_hfe}) {
    x_lb(7 + hi) = -0.5;
    x_ub(7 + hi) = 1.4;
  }
  for (int ki : {lj.lf_kfe, lj.rf_kfe}) {
    x_lb(7 + ki) = -2.2;
    x_ub(7 + ki) = -0.35;
  }
  for (int hi : {lj.lh_hfe, lj.rh_hfe}) {
    x_lb(7 + hi) = -1.4;
    x_ub(7 + hi) = 0.5;
  }
  for (int ki : {lj.lh_kfe, lj.rh_kfe}) {
    x_lb(7 + ki) = 0.35;
    x_ub(7 + ki) = 2.2;
  }
  cost.AddStageTerm(ct::CostTerm::StateBarrier(x_lb, x_ub, 35.0, 0.04, 0.02));

  ct::Vector x_goal = x_stand;
  x_goal(0) = cfg.x_end;
  ct::Matrix Qf = ct::Matrix::Zero(nx, nx);
  Qf.diagonal().head<7>() << 1000.0, 500.0, 600.0, 500.0, 500.0, 500.0, 100.0;
  Qf.diagonal().segment(7, nu).setConstant(50.0);
  Qf.diagonal().segment(nq, 6).setConstant(60.0);
  Qf.diagonal().tail(nu).setConstant(12.0);
  cost.AddTerminalTerm(ct::CostTerm::Quadratic(ct::Matrix::Zero(nx, nx),
                                               ct::Matrix::Zero(nu, nu), x_goal,
                                               u_stand, ct::Matrix(), Qf));

  // 3. Two-Stage Contact Continuation + GNMS Solve
  const auto n_sz = static_cast<std::size_t>(N);
  std::vector<ct::Vector> x_traj(n_sz + 1, ct::Vector::Zero(nx));
  std::vector<ct::Vector> u_traj(n_sz, ct::Vector::Zero(nu));
  for (std::size_t k = 0; k <= n_sz; ++k) {
    ct::Vector ur(nu);
    make_ref(static_cast<double>(k) * cfg.dt, x_traj[k], ur);
    if (k < n_sz) u_traj[k] = ur;
  }

  const ct::Vector u_lb = ct::Vector::Constant(nu, -cfg.torque_limit);
  const ct::Vector u_ub = ct::Vector::Constant(nu, cfg.torque_limit);
  struct StageCfg {
    double k, d_xy, d_z, alpha, alpha_n;
    int sub, iters;
  };
  const std::vector<StageCfg> stages = {
      {3500.0, 220.0, 100.0, 32.0, 32.0, 8, 90},
      {3500.0, 360.0, 145.0, 60.0, 60.0, 10, 70},
  };

  ct::PinocchioDynamics final_pin(pin);
  ct::StateFeedbackPolicy policy(nx, nu, N);
  const auto t0 = std::chrono::steady_clock::now();

  for (std::size_t s = 0; s < stages.size(); ++s) {
    const auto& sc = stages[s];
    ct::PinocchioDynamics stage_pin(pin);
    ct::ContactParams cp = cp_base;
    cp.k = sc.k;
    cp.d_xy = sc.d_xy;
    cp.d_z = sc.d_z;
    cp.alpha = sc.alpha;
    cp.alpha_n = sc.alpha_n;
    cp.MatchEquilibriumHeight(pin.total_mass(), 4, 0.0);
    stage_pin.set_contact_params(cp);
    if (s + 1 == stages.size()) final_pin = stage_pin;

    const ct::DiscreteDynamics ddyn =
        stage_pin.AsDiscreteDynamics(cfg.dt, sc.sub, true);

    ct::GNMS::Options opts;
    opts.max_iterations = sc.iters;
    opts.cost_tolerance = 1e-5;
    opts.step_tolerance = 1e-5;
    opts.defect_tolerance = 1e-4;
    opts.num_threads = cfg.num_threads;
    opts.lm_init = 1e-2;
    opts.merit_penalty_init = 20.0;
    opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                          ? ct::LQOCSolver::Backend::kHpipm
                          : ct::LQOCSolver::Backend::kAuto;
    opts.qp_max_iterations = 80;
    opts.qp_tolerance = 1e-5;

    ct::GNMS gnms(ddyn, cost, N, cfg.dt, opts);
    gnms.SetInputBounds(u_lb, u_ub);
    gnms.SetInitialGuess(x_traj, u_traj);
    const auto res = gnms.Solve(x_stand, policy);
    x_traj = gnms.x_trajectory();
    u_traj = gnms.u_trajectory();
    std::cout << "[05_anymal_canyon] Stage " << s + 1
              << ": iters=" << res.iterations << ", cost=" << res.initial_cost
              << "->" << res.final_cost << ", def=" << res.initial_defect_l1
              << "->" << res.final_defect_l1 << ", end_px=" << x_traj.back()(0)
              << ", end_pz=" << x_traj.back()(2) << "\n";
  }

  const double sec =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
          .count();
  std::cout << "[05_anymal_canyon] TOTAL TIME: " << sec << " s (z0=" << z0
            << " m, total_mass=" << pin.total_mass() << " kg)\n";

  // 4. Optional CSV Export & Closed-Loop Verification Rollout
  if (!csv_path.empty()) {
    WriteAnymalCsv(csv_path, cfg.dt, final_pin, x_traj, u_traj, u_stand);
  }

  const ct::DiscreteDynamics final_ddyn =
      final_pin.AsDiscreteDynamics(cfg.dt, stages.back().sub, true);
  ct::Vector x_cl = x_stand;
  ct::Vector u_cl(nu), x_cl_next(nx);
  for (int k = 0; k < N; ++k) {
    policy.Evaluate(k * cfg.dt, x_cl, ct::VectorRef(u_cl));
    u_cl = u_cl.cwiseMax(-cfg.torque_limit).cwiseMin(cfg.torque_limit);
    final_ddyn.Evaluate(k * cfg.dt, x_cl, u_cl, ct::VectorRef(x_cl_next));
    x_cl = x_cl_next;
  }

  std::cout << "[05_anymal_canyon] closed-loop end_px=" << x_cl(0)
            << " m, end_pz=" << x_cl(2)
            << " m, ||x_cl(T)-x_traj(T)||=" << (x_cl - x_traj.back()).norm()
            << "\n";
  return (x_traj.back()(0) > 2.6 && x_cl(0) > 2.6 && x_cl(2) > 0.35) ? 0 : 1;
}
