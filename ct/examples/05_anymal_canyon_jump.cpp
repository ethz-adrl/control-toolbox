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

double SmoothStep(double s) {
  s = std::clamp(s, 0.0, 1.0);
  return 0.5 * (1.0 - std::cos(std::numbers::pi * s));
}

// Solves static standing base height (pz), base pitch, and torques for a
// crouching ANYmal C configuration on flat terrain.
std::pair<ct::Vector, ct::Vector> FindStaticEquilibrium(
    const ct::PinocchioDynamics& proto, const ct::Vector& q_joints) {
  ct::PinocchioDynamics d(proto);
  const int nx = d.nx();
  const int nq = d.nq();
  const int nu = d.nu();

  auto eval_eq = [&](double pz, double pitch, ct::Vector& u_out) {
    ct::Vector x = ct::Vector::Zero(nx);
    const Eigen::Quaterniond q(
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));
    x(0) = 0.0;
    x(1) = 0.0;
    x(2) = pz;
    x(3) = q.x();
    x(4) = q.y();
    x(5) = q.z();
    x(6) = q.w();
    x.segment(7, nu) = q_joints;

    ct::Vector u0 = ct::Vector::Zero(nu);
    ct::Vector dx0(nx), dx1(nx);
    d.Evaluate(0.0, x, u0, ct::VectorRef(dx0));
    ct::Matrix Minv(nu, nu);
    for (int j = 0; j < nu; ++j) {
      ct::Vector up = u0;
      up(j) += 1.0;
      d.Evaluate(0.0, x, up, ct::VectorRef(dx1));
      Minv.col(j) = dx1.tail(nu) - dx0.tail(nu);
    }
    u_out = -Minv.colPivHouseholderQr().solve(dx0.tail(nu));
    d.Evaluate(0.0, x, u_out, ct::VectorRef(dx1));
    return std::make_pair(x, dx1);
  };

  double pz = 0.50;
  double pitch = 0.0;
  ct::Vector u_eq(nu);
  for (int it = 0; it < 12; ++it) {
    auto [x, dx] = eval_eq(pz, pitch, u_eq);
    const double az = dx(nq + 2);
    const double ap = dx(nq + 4);
    if (std::abs(az) < 1e-8 && std::abs(ap) < 1e-8) {
      break;
    }
    constexpr double kEps = 1e-5;
    auto [x1, dx1] = eval_eq(pz + kEps, pitch, u_eq);
    auto [x2, dx2] = eval_eq(pz, pitch + kEps, u_eq);
    Eigen::Matrix2d J;
    J(0, 0) = (dx1(nq + 2) - az) / kEps;
    J(0, 1) = (dx2(nq + 2) - az) / kEps;
    J(1, 0) = (dx1(nq + 4) - ap) / kEps;
    J(1, 1) = (dx2(nq + 4) - ap) / kEps;
    const Eigen::Vector2d step =
        -J.colPivHouseholderQr().solve(Eigen::Vector2d(az, ap));
    pz += std::clamp(step(0), -0.05, 0.05);
    pitch += std::clamp(step(1), -0.05, 0.05);
  }
  auto [x_eq, dx_eq] = eval_eq(pz, pitch, u_eq);
  (void)dx_eq;
  return {x_eq, u_eq};
}

}  // namespace

int main(int argc, char** argv) {
  std::string csv_path;
  if (argc > 2 && std::string(argv[1]) == "--csv") {
    csv_path = argv[2];
  }

  const std::vector<std::string> feet = {"LF_FOOT", "RF_FOOT", "LH_FOOT",
                                         "RH_FOOT"};
  ct::ContactParams cp_base;
  cp_base.terrain = ct::TerrainKind::kCanyon;
  cp_base.canyon_x0 = 0.95;
  cp_base.canyon_x1 = 2.05;
  cp_base.canyon_depth = 1.5;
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

  // Map joint names explicitly (Pinocchio URDF parser orders sibling legs
  // alphabetically: LF, LH, RF, RH).
  const auto& jnames = pin.joint_names();
  auto jidx = [&](const std::string& jn) {
    for (int i = 0; i < nu; ++i) {
      if (jnames[static_cast<std::size_t>(i)] == jn) return i;
    }
    throw std::runtime_error("Missing joint: " + jn);
  };
  const int lf_haa = jidx("LF_HAA"), lf_hfe = jidx("LF_HFE"),
            lf_kfe = jidx("LF_KFE");
  const int rf_haa = jidx("RF_HAA"), rf_hfe = jidx("RF_HFE"),
            rf_kfe = jidx("RF_KFE");
  const int lh_haa = jidx("LH_HAA"), lh_hfe = jidx("LH_HFE"),
            lh_kfe = jidx("LH_KFE");
  const int rh_haa = jidx("RH_HAA"), rh_hfe = jidx("RH_HFE"),
            rh_kfe = jidx("RH_KFE");

  ct::Vector q_stand = ct::Vector::Zero(nu);
  q_stand(lf_hfe) = 0.42;
  q_stand(lf_kfe) = -0.84;
  q_stand(rf_hfe) = 0.42;
  q_stand(rf_kfe) = -0.84;
  q_stand(lh_hfe) = -0.42;
  q_stand(lh_kfe) = 0.84;
  q_stand(rh_hfe) = -0.42;
  q_stand(rh_kfe) = 0.84;

  auto [x_stand, u_stand] = FindStaticEquilibrium(pin, q_stand);
  const double z0 = x_stand(2);

  constexpr double T = 2.60;
  constexpr double dt = 0.01;
  const int N = static_cast<int>(std::round(T / dt));  // 260

  const double t_app = 0.65;
  const double t_to = 0.85;
  const double t_land = 1.50;
  auto make_ref = [&](double t, ct::VectorRef xr, ct::VectorRef ur) {
    xr = x_stand;
    ur = u_stand;
    double px = 0.0;
    double pz = z0;
    double vx = 0.0;
    double vz = 0.0;
    double pitch = 0.0;
    double tuck = 0.0;
    const double x_to = 0.68;
    const double x_land = 2.38;
    const double x_end = 3.00;
    const double t_fl = t_land - t_to;
    const double v_to_z = 0.5 * 9.81 * t_fl;

    if (t < t_app) {
      const double s = SmoothStep(t / t_app);
      px = x_to * s;
      vx = x_to * 0.5 * std::numbers::pi / t_app *
           std::sin(std::numbers::pi * t / t_app);
    } else if (t < t_to) {
      const double s = (t - t_app) / (t_to - t_app);
      const double ss = SmoothStep(s);
      px = x_to + 0.16 * s;
      vx = (x_land - x_to) / t_fl * ss;
      pz = z0 - 0.10 * std::sin(std::numbers::pi * s) + 0.05 * ss;
      vz = v_to_z * ss;
      pitch = -0.18 * ss;
      tuck = 0.40 * std::sin(std::numbers::pi * s);
    } else if (t < t_land) {
      const double tau = t - t_to;
      const double s = tau / t_fl;
      vx = (x_land - (x_to + 0.16)) / t_fl;
      px = (x_to + 0.16) + vx * tau;
      pz = (z0 + 0.05) + v_to_z * tau - 0.5 * 9.81 * tau * tau;
      vz = v_to_z - 9.81 * tau;
      pitch = -0.18 * (1.0 - 2.0 * s);
      tuck = 0.60 * std::sin(std::numbers::pi * s);
      ur.setZero();
    } else {
      const double tau = t - t_land;
      const double s = SmoothStep(tau / (T - t_land));
      px = x_land + (x_end - x_land) * s;
      vx = (x_end - x_land) * 0.5 * std::numbers::pi / (T - t_land) *
           std::sin(std::numbers::pi * tau / (T - t_land));
      pz = z0 - 0.08 * std::sin(std::numbers::pi * std::min(1.0, tau / 0.30)) *
                    (1.0 - s);
      pitch = 0.16 * (1.0 - SmoothStep(tau / 0.35));
    }

    const Eigen::Quaterniond q(
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));
    xr(0) = px;
    xr(1) = 0.0;
    xr(2) = pz;
    xr(3) = q.x();
    xr(4) = q.y();
    xr(5) = q.z();
    xr(6) = q.w();
    xr(7 + lf_hfe) = 0.42 + 0.25 * tuck;
    xr(7 + lf_kfe) = -0.84 - 0.50 * tuck;
    xr(7 + rf_hfe) = 0.42 + 0.25 * tuck;
    xr(7 + rf_kfe) = -0.84 - 0.50 * tuck;
    xr(7 + lh_hfe) = -0.42 - 0.25 * tuck;
    xr(7 + lh_kfe) = 0.84 + 0.50 * tuck;
    xr(7 + rh_hfe) = -0.42 - 0.25 * tuck;
    xr(7 + rh_kfe) = 0.84 + 0.50 * tuck;

    const Eigen::Vector3d v_body =
        q.toRotationMatrix().transpose() * Eigen::Vector3d(vx, 0.0, vz);
    xr.segment<3>(nq) = v_body;
  };

  auto cost = ct::CostModel::Composite(nx, nu);
  ct::Matrix Q_tv = ct::Matrix::Identity(nx, nx) * 1e-3;
  Q_tv(0, 0) = 25.0;
  Q_tv(1, 1) = 30.0;
  Q_tv(2, 2) = 45.0;
  Q_tv(3, 3) = 60.0;
  Q_tv(4, 4) = 15.0;
  Q_tv(5, 5) = 60.0;
  Q_tv(6, 6) = 15.0;
  for (int hi : {lf_haa, rf_haa, lh_haa, rh_haa}) Q_tv(7 + hi, 7 + hi) = 5.0;
  for (int ji :
       {lf_hfe, lf_kfe, rf_hfe, rf_kfe, lh_hfe, lh_kfe, rh_hfe, rh_kfe}) {
    Q_tv(7 + ji, 7 + ji) = 0.6;
  }
  Q_tv(nq + 0, nq + 0) = 4.0;
  Q_tv(nq + 1, nq + 1) = 2.0;
  Q_tv(nq + 2, nq + 2) = 1.5;
  Q_tv(nq + 3, nq + 3) = 1.5;
  Q_tv(nq + 4, nq + 4) = 0.5;
  Q_tv(nq + 5, nq + 5) = 1.5;
  Q_tv.diagonal().tail(nu).setConstant(0.02);

  const ct::Matrix R_tv = ct::Matrix::Identity(nu, nu) * 3e-4;
  cost.AddStageTerm(ct::CostTerm::QuadraticTimeVarying(Q_tv, R_tv, make_ref));

  const double inf = std::numeric_limits<double>::infinity();
  ct::Vector x_lb = ct::Vector::Constant(nx, -inf);
  ct::Vector x_ub = ct::Vector::Constant(nx, inf);
  x_lb(2) = 0.28;
  x_ub(2) = 1.65;
  for (int hi : {lf_haa, rf_haa, lh_haa, rh_haa}) {
    x_lb(7 + hi) = -0.55;
    x_ub(7 + hi) = 0.55;
  }
  for (int hi : {lf_hfe, rf_hfe}) {
    x_lb(7 + hi) = -0.5;
    x_ub(7 + hi) = 1.4;
  }
  for (int ki : {lf_kfe, rf_kfe}) {
    x_lb(7 + ki) = -2.2;
    x_ub(7 + ki) = -0.35;
  }
  for (int hi : {lh_hfe, rh_hfe}) {
    x_lb(7 + hi) = -1.4;
    x_ub(7 + hi) = 0.5;
  }
  for (int ki : {lh_kfe, rh_kfe}) {
    x_lb(7 + ki) = 0.35;
    x_ub(7 + ki) = 2.2;
  }
  cost.AddStageTerm(ct::CostTerm::StateBarrier(x_lb, x_ub, 35.0, 0.04, 0.02));

  ct::Vector x_goal = x_stand;
  x_goal(0) = 3.00;
  ct::Matrix Qf = ct::Matrix::Zero(nx, nx);
  Qf(0, 0) = 1000.0;
  Qf(1, 1) = 500.0;
  Qf(2, 2) = 600.0;
  Qf(3, 3) = 500.0;
  Qf(4, 4) = 500.0;
  Qf(5, 5) = 500.0;
  Qf(6, 6) = 100.0;
  Qf.diagonal().segment(7, nu).setConstant(50.0);
  Qf.diagonal().segment(nq, 6).setConstant(60.0);
  Qf.diagonal().tail(nu).setConstant(12.0);
  cost.AddTerminalTerm(ct::CostTerm::Quadratic(ct::Matrix::Zero(nx, nx),
                                               ct::Matrix::Zero(nu, nu), x_goal,
                                               u_stand, ct::Matrix(), Qf));

  std::vector<ct::Vector> x_traj(N + 1, ct::Vector::Zero(nx));
  std::vector<ct::Vector> u_traj(N, ct::Vector::Zero(nu));
  for (int k = 0; k <= N; ++k) {
    ct::Vector ur(nu);
    make_ref(k * dt, x_traj[k], ur);
    if (k < N) {
      u_traj[k] = ur;
    }
  }

  const ct::Vector u_lb = ct::Vector::Constant(nu, -200.0);
  const ct::Vector u_ub = ct::Vector::Constant(nu, 200.0);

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
  ct::GNMS::Result res;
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
    if (s + 1 == stages.size()) {
      final_pin = stage_pin;
    }

    const ct::DiscreteDynamics ddyn =
        stage_pin.AsDiscreteDynamics(dt, sc.sub, true);

    ct::GNMS::Options opts;
    opts.max_iterations = sc.iters;
    opts.cost_tolerance = 1e-5;
    opts.step_tolerance = 1e-5;
    opts.defect_tolerance = 1e-4;
    opts.num_threads = 4;
    opts.lm_init = 1e-2;
    opts.merit_penalty_init = 20.0;
    opts.qp_backend = ct::LQOCSolver::Backend::kHpipm;
    opts.hpipm_max_iter = 80;
    opts.hpipm_tol = 1e-5;

    ct::GNMS gnms(ddyn, cost, N, dt, opts);
    gnms.SetInputBounds(u_lb, u_ub);
    gnms.SetInitialGuess(x_traj, u_traj);
    res = gnms.Solve(x_stand, policy);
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

  if (!csv_path.empty()) {
    std::ofstream out(csv_path);
    out << std::setprecision(7);
    out << "t,px,py,pz,qx,qy,qz,qw";
    for (int i = 0; i < nu; ++i) out << ",q" << i;
    for (int i = 0; i < nu; ++i) out << ",u" << i;
    for (const char* leg : {"LF", "RF", "LH", "RH"}) {
      for (const char* part : {"HAA", "THIGH", "SHANK", "FOOT"}) {
        const std::string tag = std::string(leg) + "_" + part;
        out << "," << tag << "_x," << tag << "_y," << tag << "_z";
      }
    }
    out << "\n";

    std::vector<int> vis_ids;
    for (const char* leg : {"LF", "RF", "LH", "RH"}) {
      for (const char* part : {"HAA", "THIGH", "SHANK", "FOOT"}) {
        vis_ids.push_back(final_pin.FrameId(std::string(leg) + "_" + part));
      }
    }
    for (int k = 0; k <= N; ++k) {
      const ct::Vector& xk = x_traj[k];
      const ct::Vector uk = (k < N) ? u_traj[k] : u_stand;
      out << k * dt << "," << xk(0) << "," << xk(1) << "," << xk(2) << ","
          << xk(3) << "," << xk(4) << "," << xk(5) << "," << xk(6);
      for (int i = 0; i < nu; ++i) out << "," << xk(7 + i);
      for (int i = 0; i < nu; ++i) out << "," << uk(i);
      for (const int fid : vis_ids) {
        const ct::Vector pf = final_pin.FramePosition(xk.head(nq), fid);
        out << "," << pf(0) << "," << pf(1) << "," << pf(2);
      }
      out << "\n";
    }
  }

  // Closed-loop forward rollout under feedback policy to check real trajectory
  // fidelity.
  const ct::DiscreteDynamics final_ddyn =
      final_pin.AsDiscreteDynamics(dt, stages.back().sub, true);
  ct::Vector x_cl = x_stand;
  ct::Vector u_cl(nu), x_cl_next(nx);
  for (int k = 0; k < N; ++k) {
    policy.Evaluate(k * dt, x_cl, ct::VectorRef(u_cl));
    u_cl = u_cl.cwiseMax(-200.0).cwiseMin(200.0);
    final_ddyn.Evaluate(k * dt, x_cl, u_cl, ct::VectorRef(x_cl_next));
    x_cl = x_cl_next;
  }
  std::cout << "[05_anymal_canyon] closed-loop end_px=" << x_cl(0)
            << " m, end_pz=" << x_cl(2)
            << " m, ||x_cl(T)-x_traj(T)||=" << (x_cl - x_traj.back()).norm()
            << "\n";
  return (x_traj.back()(0) > 2.6 && x_cl(0) > 2.6 && x_cl(2) > 0.35) ? 0 : 1;
}
