/// @file 07_panda_gaze_mpc.cpp
/// @brief Zero-to-MPC 07: Reactive 7-DOF Franka Emika Panda visual gaze
///        tracking + hard stand-off range corridor on a stochastic 3D target.
///
/// Model:       ct::models::UrdfPath("panda") via ct::PinocchioDynamics
///              (nx=14, nu=7)
/// Cost:        Custom Gauss-Newton optical aiming residual (aligning ee_frame
///              +Z with line-of-sight) + soft inner distance buffer +
///              gravity-compensated torque regularization
/// Constraints: Hard HPIPM nonlinear path/terminal range corridor
///              d_min^2 <= ||p_hat(t) - p_ee(x)||^2 <= d_max^2,
///              joint limits & torque limits
/// Target:      Seeded stochastic Ornstein-Uhlenbeck + Poisson random
///              waypoint 3D motion; MPC observes only current (p_now, v_now)
///              causally (no future oracle knowledge)
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_07_panda_gaze
///   ./build/ct/ct_ex_07_panda_gaze [--seed 7] [--steps 400]
///                                  [--csv panda_gaze.csv]
///                                  [--json panda_gaze.json]
///
/// Key knobs to modify: `Config::d_min`, `Config::d_max`, `Config::w_gaze_xy`,
/// `Config::w_band`, `Config::horizon`, and `Config::seed`.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ct/ct.hpp"
#include "ct/models/assets.hpp"
#include "ct/pinocchio.hpp"

namespace {

struct Config {
  double dt = 0.02;
  int horizon = 25;     // 0.50 s causal MPC preview
  int sim_steps = 400;  // 8.00 s closed-loop reactive tracking
  double joint_damping = 0.20;
  double d_min = 0.28;  // minimum camera stand-off distance [m]
  double d_max = 0.44;  // maximum camera stand-off distance [m]
  double band_margin = 0.025;
  double w_gaze_xy = 700.0;
  double w_gaze_z = 60.0;
  double wf_gaze_xy = 2600.0;
  double wf_gaze_z = 240.0;
  double w_band = 480.0;
  double wf_band = 1800.0;
  double vel_decay = 2.0;  // exponential decay rate [1/s] for causal velocity
  int num_threads = 2;
  std::uint64_t seed = 7ULL;
};

struct TargetState {
  Eigen::Vector3d p;
  Eigen::Vector3d v;
};

Eigen::Matrix3d Skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d S;
  S << 0.0, -v(2), v(1), v(2), 0.0, -v(0), -v(1), v(0), 0.0;
  return S;
}

// Smooth, non-periodic 3D stochastic trajectory driven by Poisson-timed random
// waypoints + Ornstein-Uhlenbeck velocity noise inside Panda's frontal
// envelope.
std::vector<TargetState> GenerateRandomTrajectory(
    int num_steps, int horizon, double dt, std::uint64_t seed,
    const Eigen::Vector3d& p_start) {
  std::mt19937_64 rng(seed);
  std::normal_distribution<double> normal(0.0, 1.0);
  std::uniform_real_distribution<double> wx(0.50, 0.92);
  std::uniform_real_distribution<double> wy(-0.62, 0.62);
  std::uniform_real_distribution<double> wz(0.24, 0.88);
  std::uniform_real_distribution<double> hold_dist(0.25, 0.65);

  const Eigen::Vector3d p_min(0.46, -0.64, 0.22);
  const Eigen::Vector3d p_max(0.94, 0.64, 0.90);

  Eigen::Vector3d p = p_start;
  Eigen::Vector3d v(0.08, 0.28, -0.10);
  Eigen::Vector3d ou_acc = Eigen::Vector3d::Zero();
  Eigen::Vector3d waypoint(wx(rng), wy(rng), wz(rng));
  double next_switch = hold_dist(rng);

  constexpr int kSubsteps = 20;
  const double sub_dt = dt / static_cast<double>(kSubsteps);
  const double sqrt_sub_dt = std::sqrt(sub_dt);

  std::vector<TargetState> traj;
  traj.reserve(static_cast<std::size_t>(num_steps) +
               static_cast<std::size_t>(horizon) + 4U);

  double t_elapsed = 0.0;
  for (int k = 0; k < num_steps + horizon + 4; ++k) {
    traj.push_back(TargetState{.p = p, .v = v});
    for (int s = 0; s < kSubsteps; ++s) {
      t_elapsed += sub_dt;
      if (t_elapsed >= next_switch) {
        waypoint << wx(rng), wy(rng), wz(rng);
        next_switch = t_elapsed + hold_dist(rng);
      }
      constexpr double kTauOu = 0.28;
      constexpr double kSigmaOu = 2.35;
      for (int i = 0; i < 3; ++i) {
        ou_acc(i) += (-ou_acc(i) / kTauOu) * sub_dt +
                     kSigmaOu * sqrt_sub_dt * normal(rng);
      }
      Eigen::Vector3d a = 8.5 * (waypoint - p) - 2.6 * v + ou_acc;
      for (int i = 0; i < 3; ++i) {
        if (p(i) < p_min(i)) a(i) += 40.0 * (p_min(i) - p(i));
        if (p(i) > p_max(i)) a(i) += 40.0 * (p_max(i) - p(i));
      }
      const double a_norm = a.norm();
      if (a_norm > 3.2) a *= (3.2 / a_norm);

      v += a * sub_dt;
      const double v_norm = v.norm();
      if (v_norm > 0.85) v *= (0.85 / v_norm);
      p += v * sub_dt;
    }
  }
  return traj;
}

// Causal target observation at current control step t_now. Over the MPC
// preview horizon, future positions are extrapolated solely from (p_now, v_now)
// with exponential damping (no future target trajectory knowledge).
struct TargetPredictor {
  double t_now = 0.0;
  double decay = 2.0;
  Eigen::Vector3d p_now = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_now = Eigen::Vector3d::Zero();

  [[nodiscard]] Eigen::Vector3d Predict(double t) const {
    const double tau = std::max(0.0, t - t_now);
    const double eff_tau = (1.0 - std::exp(-decay * tau)) / decay;
    return p_now + v_now * eff_tau;
  }
};

// Preallocated workspace for optical gaze + soft stand-off distance residual.
struct PandaGazeWorkspace {
  ct::PinocchioDynamics dyn;
  int ee_id = -1;
  double d_min = 0.28;
  double d_max = 0.44;
  const TargetPredictor* predictor = nullptr;

  mutable Eigen::Vector3d p_ee = Eigen::Vector3d::Zero();
  mutable Eigen::Matrix3d R_ee = Eigen::Matrix3d::Identity();
  mutable ct::Matrix Jp;
  mutable ct::Matrix Jr;

  void Init(int nx) {
    Jp.resize(3, nx);
    Jr.resize(3, nx);
  }

  void Eval(double t, const ct::ConstVectorRef& x, Eigen::Vector3d* r_gaze,
            ct::Matrix* J_gaze, double* e_dist, ct::Vector* J_dist) const {
    dyn.StateFramePoseAndJacobian(x, ee_id, ct::VectorRef(p_ee),
                                  ct::MatrixRef(R_ee), ct::MatrixRef(Jp),
                                  ct::MatrixRef(Jr));
    const Eigen::Vector3d p_obj = predictor->Predict(t);
    const Eigen::Vector3d d_vec = p_obj - p_ee;
    const double dist = std::max(1e-4, d_vec.norm());
    const Eigen::Vector3d d_hat = d_vec / dist;

    // In Panda URDF, ee_frame +Z points outward along the tool optical axis.
    *r_gaze = R_ee.transpose() * d_hat - Eigen::Vector3d(0.0, 0.0, 1.0);
    if (J_gaze != nullptr) {
      const Eigen::Matrix3d P_perp =
          (Eigen::Matrix3d::Identity() - d_hat * d_hat.transpose()) / dist;
      ct::Matrix J_world = -P_perp * Jp;
      J_world.noalias() += Skew(d_hat) * Jr;
      J_gaze->noalias() = R_ee.transpose() * J_world;
    }

    double ed = 0.0;
    if (dist < d_min) {
      ed = dist - d_min;
    } else if (dist > d_max) {
      ed = dist - d_max;
    }
    *e_dist = ed;
    if (J_dist != nullptr) {
      if (ed != 0.0) {
        J_dist->noalias() = -(Jp.transpose() * d_hat);
      } else {
        J_dist->setZero();
      }
    }
  }
};

ct::CostTerm MakePandaGazeAndBandCost(PandaGazeWorkspace ws, int nx, int nu,
                                      const Eigen::Vector3d& w_gaze,
                                      const Eigen::Vector3d& wf_gaze,
                                      double w_band, double wf_band) {
  ws.Init(nx);
  const Eigen::Matrix3d W_stage = w_gaze.asDiagonal();
  const Eigen::Matrix3d W_term = wf_gaze.asDiagonal();

  PandaGazeWorkspace ws_s = ws;
  PandaGazeWorkspace ws_t = ws;
  PandaGazeWorkspace ws_sq = ws;
  PandaGazeWorkspace ws_tq = ws;
  auto stage_fn = [ws_s, W_stage, w_band](double t, const ct::ConstVectorRef& x,
                                          const ct::ConstVectorRef&) mutable {
    Eigen::Vector3d rg;
    double ed = 0.0;
    ws_s.Eval(t, x, &rg, nullptr, &ed, nullptr);
    return 0.5 * rg.dot(W_stage * rg) + 0.5 * w_band * ed * ed;
  };
  auto term_fn = [ws_t, W_term, wf_band](double t,
                                         const ct::ConstVectorRef& x) mutable {
    Eigen::Vector3d rg;
    double ed = 0.0;
    ws_t.Eval(t, x, &rg, nullptr, &ed, nullptr);
    return 0.5 * rg.dot(W_term * rg) + 0.5 * wf_band * ed * ed;
  };
  auto stage_quad = [ws_sq, W_stage, w_band, nx](
                        double t, const ct::ConstVectorRef& x,
                        const ct::ConstVectorRef&, ct::MatrixRef Q,
                        ct::MatrixRef R, ct::MatrixRef P, ct::VectorRef q,
                        ct::VectorRef r_vec) mutable {
    Eigen::Vector3d rg;
    ct::Matrix Jg(3, nx);
    double ed = 0.0;
    ct::Vector Jd(nx);
    ws_sq.Eval(t, x, &rg, &Jg, &ed, &Jd);
    Q.noalias() = Jg.transpose() * (W_stage * Jg);
    Q.noalias() += w_band * (Jd * Jd.transpose());
    q.noalias() = Jg.transpose() * (W_stage * rg) + (w_band * ed) * Jd;
    R.setZero();
    P.setZero();
    r_vec.setZero();
  };
  auto term_quad = [ws_tq, W_term, wf_band, nx](
                       double t, const ct::ConstVectorRef& x, ct::MatrixRef Qf,
                       ct::VectorRef qf) mutable {
    Eigen::Vector3d rg;
    ct::Matrix Jg(3, nx);
    double ed = 0.0;
    ct::Vector Jd(nx);
    ws_tq.Eval(t, x, &rg, &Jg, &ed, &Jd);
    Qf.noalias() = Jg.transpose() * (W_term * Jg);
    Qf.noalias() += wf_band * (Jd * Jd.transpose());
    qf.noalias() = Jg.transpose() * (W_term * rg) + (wf_band * ed) * Jd;
  };
  return ct::CostTerm::Custom(nx, nu, std::move(stage_fn), std::move(term_fn),
                              std::move(stage_quad), std::move(term_quad));
}

void WriteVec3Json(std::ofstream& os, const Eigen::Vector3d& v) {
  os << "[" << v(0) << "," << v(1) << "," << v(2) << "]";
}

void WritePoseJson(std::ofstream& os, const Eigen::Vector3d& p,
                   const Eigen::Matrix3d& R) {
  os << "{\"p\":";
  WriteVec3Json(os, p);
  os << ",\"R\":[" << R(0, 0) << "," << R(0, 1) << "," << R(0, 2) << ","
     << R(1, 0) << "," << R(1, 1) << "," << R(1, 2) << "," << R(2, 0) << ","
     << R(2, 1) << "," << R(2, 2) << "]}";
}

}  // namespace

int main(int argc, char** argv) {
  Config cfg;
  std::string csv_path;
  std::string json_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: ct_ex_07_panda_gaze [--seed N] [--steps N] "
                   "[--csv path.csv] [--json path.json] [--help]\n";
      return 0;
    }
    if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    } else if (arg == "--json" && i + 1 < argc) {
      json_path = argv[++i];
    } else if (arg == "--seed" && i + 1 < argc) {
      cfg.seed = static_cast<std::uint64_t>(std::stoull(argv[++i]));
    } else if (arg == "--steps" && i + 1 < argc) {
      cfg.sim_steps = std::max(1, std::stoi(argv[++i]));
    }
  }

  // 1. Model & Analytical Pinocchio ABA Dynamics
  ct::PinocchioDynamics pin =
      ct::PinocchioDynamics::FromUrdf(ct::models::UrdfPath("panda"), false);
  pin.set_joint_damping(cfg.joint_damping);
  const int nq = pin.nq();
  const int nx = pin.nx();
  const int nu = pin.nu();
  const ct::DiscreteDynamics dyn = pin.AsDiscreteDynamics(cfg.dt, 1, true);

  // Ready forward-gazing posture facing the initial random target
  ct::Vector x0 = ct::Vector::Zero(nx);
  x0.head(nq) << -0.10, -0.35, 0.0, -2.05, 0.0, 2.75, 0.785;

  const int ee_id = pin.FrameId("ee_frame");
  std::vector<int> link_ids;
  link_ids.reserve(8);
  for (int l = 0; l <= 7; ++l) {
    link_ids.push_back(pin.FrameId("link" + std::to_string(l)));
  }

  Eigen::Vector3d p_ee0;
  Eigen::Matrix3d R_ee0;
  pin.FramePose(x0.head(nq), ee_id, ct::VectorRef(p_ee0), ct::MatrixRef(R_ee0));
  const double mid_dist = 0.5 * (cfg.d_min + cfg.d_max);
  const std::vector<TargetState> target_traj =
      GenerateRandomTrajectory(cfg.sim_steps, cfg.horizon, cfg.dt, cfg.seed,
                               p_ee0 + mid_dist * R_ee0.col(2));

  TargetPredictor predictor;
  predictor.decay = cfg.vel_decay;
  predictor.p_now = target_traj[0].p;
  predictor.v_now = target_traj[0].v;

  // 2. Reactive Optical Aiming + Inner Distance Buffer + Gravity-Comp Cost
  ct::CostModel cost = ct::CostModel::Composite(nx, nu);
  ct::Vector Q_diag = ct::Vector::Zero(nx);
  Q_diag.head(nq) << 0.04, 0.35, 0.2, 0.25, 0.1, 0.2, 0.1;
  Q_diag.segment(nq, nq).setConstant(0.42);
  const ct::Matrix Q_reg = Q_diag.asDiagonal();
  const ct::Matrix R_reg = ct::Matrix::Identity(nu, nu) * 3.5e-3;
  const ct::Matrix R_zero = ct::Matrix::Zero(nu, nu);
  ct::Vector q_posture = ct::Vector::Zero(nx);
  q_posture.head(nq) << 0.0, -0.35, 0.0, -2.05, 0.0, 2.75, 0.785;
  cost.AddStageTerm(ct::CostTerm::Quadratic(
      Q_reg, R_zero, q_posture, ct::Vector(), ct::Matrix(), Q_reg * 2.0));
  cost.AddTerminalTerm(ct::CostTerm::Quadratic(
      Q_reg, R_zero, q_posture, ct::Vector(), ct::Matrix(), Q_reg * 2.0));
  cost.AddStageTerm(pin.CreateGravityCompCost(R_reg, true));

  PandaGazeWorkspace ws{.dyn = pin,
                        .ee_id = ee_id,
                        .d_min = cfg.d_min + cfg.band_margin,
                        .d_max = cfg.d_max - cfg.band_margin,
                        .predictor = &predictor};
  const Eigen::Vector3d w_gaze(cfg.w_gaze_xy, cfg.w_gaze_xy, cfg.w_gaze_z);
  const Eigen::Vector3d wf_gaze(cfg.wf_gaze_xy, cfg.wf_gaze_xy, cfg.wf_gaze_z);
  const ct::CostTerm gaze_term = MakePandaGazeAndBandCost(
      ws, nx, nu, w_gaze, wf_gaze, cfg.w_band, cfg.wf_band);
  cost.AddStageTerm(gaze_term);
  cost.AddTerminalTerm(gaze_term);

  // 3. Receding-Horizon GnmsMPC + Hard HPIPM Distance-Band Path Constraints
  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.max_iterations = 5;
  opts.num_threads = cfg.num_threads;
  opts.qp_backend = ct::LQOCSolver::Backend::kHpipm;

  ct::GnmsMPC mpc(dyn, cost, cfg.horizon, cfg.dt, opts);
  mpc.solver().SetInputBounds(-pin.EffortLimits(), pin.EffortLimits());
  ct::Vector x_lb(nx);
  ct::Vector x_ub(nx);
  x_lb << pin.LowerPositionLimits(), -pin.VelocityLimits();
  x_ub << pin.UpperPositionLimits(), pin.VelocityLimits();
  mpc.solver().SetStateBounds(x_lb, x_ub);

  PandaGazeWorkspace ws_c = ws;
  ws_c.Init(nx);
  const ct::Vector d2_lb = ct::Vector::Constant(1, cfg.d_min * cfg.d_min);
  const ct::Vector d2_ub = ct::Vector::Constant(1, cfg.d_max * cfg.d_max);
  mpc.solver().AddPathConstraint(
      1,
      [ws_c](double t, const ct::ConstVectorRef& x, const ct::ConstVectorRef&,
             ct::VectorRef g) mutable {
        const Eigen::Vector3d p_ee =
            ws_c.dyn.FramePosition(x.head(ws_c.dyn.nq()), ws_c.ee_id);
        g(0) = (ws_c.predictor->Predict(t) - p_ee).squaredNorm();
      },
      d2_lb, d2_ub,
      [ws_c](double t, const ct::ConstVectorRef& x, const ct::ConstVectorRef&,
             ct::MatrixRef C, ct::MatrixRef D) mutable {
        Eigen::Vector3d p_ee;
        Eigen::Matrix3d R_ee;
        ws_c.dyn.StateFramePoseAndJacobian(
            x, ws_c.ee_id, ct::VectorRef(p_ee), ct::MatrixRef(R_ee),
            ct::MatrixRef(ws_c.Jp), ct::MatrixRef(ws_c.Jr));
        C.row(0) =
            -2.0 * (ws_c.predictor->Predict(t) - p_ee).transpose() * ws_c.Jp;
        D.setZero();
      });
  mpc.solver().AddTerminalConstraint(
      1,
      [ws_c](double t, const ct::ConstVectorRef& x, ct::VectorRef g) mutable {
        const Eigen::Vector3d p_ee =
            ws_c.dyn.FramePosition(x.head(ws_c.dyn.nq()), ws_c.ee_id);
        g(0) = (ws_c.predictor->Predict(t) - p_ee).squaredNorm();
      },
      d2_lb, d2_ub,
      [ws_c](double t, const ct::ConstVectorRef& x, ct::MatrixRef C) mutable {
        Eigen::Vector3d p_ee;
        Eigen::Matrix3d R_ee;
        ws_c.dyn.StateFramePoseAndJacobian(
            x, ws_c.ee_id, ct::VectorRef(p_ee), ct::MatrixRef(R_ee),
            ct::MatrixRef(ws_c.Jp), ct::MatrixRef(ws_c.Jr));
        C.row(0) =
            -2.0 * (ws_c.predictor->Predict(t) - p_ee).transpose() * ws_c.Jp;
      });

  const ct::Vector u_eq = pin.GravityTorque(x0.head(nq));
  mpc.Reset(
      std::vector<ct::Vector>(static_cast<std::size_t>(cfg.horizon + 1), x0),
      std::vector<ct::Vector>(static_cast<std::size_t>(cfg.horizon), u_eq));

  // 4. Closed-Loop Reactive Tracking Simulation
  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    if (!csv.is_open()) {
      std::cerr << "Failed to open CSV output: " << csv_path << "\n";
      return 1;
    }
    csv << "t,ee_x,ee_y,ee_z,obj_x,obj_y,obj_z,dist_m,gaze_deg,band_viol_m,"
           "solve_ms\n";
  }
  std::ofstream json_os;
  if (!json_path.empty()) {
    json_os.open(json_path);
    if (!json_os.is_open()) {
      std::cerr << "Failed to open JSON output: " << json_path << "\n";
      return 1;
    }
    json_os << std::setprecision(6);
    json_os << "{\n  \"d_min\": " << cfg.d_min
            << ",\n  \"d_max\": " << cfg.d_max << ",\n  \"seed\": " << cfg.seed
            << ",\n  \"steps\": [\n";
  }

  ct::Vector x = x0;
  ct::Vector u = ct::Vector::Zero(nu);
  ct::Vector xn(nx);
  double sq_gaze = 0.0;
  double max_gaze = 0.0;
  double min_d = 1e9;
  double max_d = 0.0;
  double max_band_viol = 0.0;
  double sum_ms = 0.0;
  double max_ms = 0.0;
  std::vector<double> all_ms;
  all_ms.reserve(static_cast<std::size_t>(cfg.sim_steps));

  for (int k = 0; k < cfg.sim_steps; ++k) {
    const double t = static_cast<double>(k) * cfg.dt;
    const TargetState& tgt = target_traj[static_cast<std::size_t>(k)];
    predictor.t_now = t;
    predictor.p_now = tgt.p;
    predictor.v_now = tgt.v;

    const auto t0 = std::chrono::steady_clock::now();
    (void)mpc.Step(t, x, ct::VectorRef(u));
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
    all_ms.push_back(ms);
    sum_ms += ms;
    max_ms = std::max(max_ms, ms);

    Eigen::Vector3d p_ee;
    Eigen::Matrix3d R_ee;
    pin.FramePose(x.head(nq), ee_id, ct::VectorRef(p_ee), ct::MatrixRef(R_ee));
    const Eigen::Vector3d d_vec = tgt.p - p_ee;
    const double dist = d_vec.norm();
    const Eigen::Vector3d d_cam = R_ee.transpose() * d_vec.normalized();
    const double ang_deg =
        std::acos(std::clamp(d_cam(2), -1.0, 1.0)) * (180.0 / std::numbers::pi);
    const Eigen::Vector3d p_local = R_ee.transpose() * d_vec;
    const double denom = std::max(0.05, p_local(2));
    const double uv_x = p_local(0) / denom;
    const double uv_y = p_local(1) / denom;
    const double viol = std::max({0.0, cfg.d_min - dist, dist - cfg.d_max});

    sq_gaze += ang_deg * ang_deg;
    max_gaze = std::max(max_gaze, ang_deg);
    min_d = std::min(min_d, dist);
    max_d = std::max(max_d, dist);
    max_band_viol = std::max(max_band_viol, viol);

    if (csv.is_open()) {
      csv << std::setprecision(7) << t << "," << p_ee(0) << "," << p_ee(1)
          << "," << p_ee(2) << "," << tgt.p(0) << "," << tgt.p(1) << ","
          << tgt.p(2) << "," << dist << "," << ang_deg << "," << viol << ","
          << ms << "\n";
    }
    if (json_os.is_open()) {
      json_os << "    {\"t\":" << t << ",\"ms\":" << ms << ",\"dist\":" << dist
              << ",\"viol\":" << viol << ",\"gaze_deg\":" << ang_deg
              << ",\"uv\":[" << uv_x << "," << uv_y << "]"
              << ",\"obj\":";
      WriteVec3Json(json_os, tgt.p);
      json_os << ",\"obj_v\":";
      WriteVec3Json(json_os, tgt.v);
      json_os << ",\"ee\":";
      WritePoseJson(json_os, p_ee, R_ee);
      json_os << ",\"links\":[";
      for (std::size_t l = 0; l < link_ids.size(); ++l) {
        Eigen::Vector3d pl;
        Eigen::Matrix3d Rl;
        pin.FramePose(x.head(nq), link_ids[l], ct::VectorRef(pl),
                      ct::MatrixRef(Rl));
        if (l > 0) json_os << ",";
        WritePoseJson(json_os, pl, Rl);
      }
      json_os << "]}" << (k + 1 < cfg.sim_steps ? "," : "") << "\n";
    }

    dyn.Evaluate(t, x, u, ct::VectorRef(xn));
    x = xn;
  }

  if (json_os.is_open()) {
    json_os << "  ]\n}\n";
  }

  std::ranges::sort(all_ms);
  const double med_ms = all_ms[all_ms.size() / 2];
  const double rms_deg =
      std::sqrt(sq_gaze / static_cast<double>(cfg.sim_steps));
  std::cout << "Example 07 (Panda Reactive Gaze + Range Corridor): "
            << cfg.sim_steps << " steps (seed=" << cfg.seed << ")\n"
            << "  MPC avg=" << (sum_ms / static_cast<double>(cfg.sim_steps))
            << " ms  med=" << med_ms << " ms  max=" << max_ms << " ms\n"
            << "  Gaze RMS=" << rms_deg << " deg  max=" << max_gaze << " deg\n"
            << "  Distance=[" << min_d << ", " << max_d << "] m"
            << " (corridor [" << cfg.d_min << ", " << cfg.d_max
            << "] m, max_viol=" << max_band_viol << " m)\n";
  return 0;
}
