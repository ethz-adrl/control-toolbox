/// @file dob_stiction_robot.cpp
/// @brief 2D Planar Robot with Nonlinear Stribeck Stiction + Coulomb Friction
///        Compensated by `ct::DisturbanceObserver::Mode::kInputDisturbance`.
///
/// Compares two closed-loop controllers under noisy state measurements on a
/// slow rounded-square trajectory with repeated velocity zero-crossings:
///   1. Nominal LQR feedback + nominal feedforward (no DOB): suffers stick-slip
///      stalls at each reversal due to 5.0 N static breakaway friction.
///   2. Nominal LQR + Input Disturbance Observer (`u = u_nom - d_est`):
///   estimates
///      the unmodeled Stribeck + Coulomb + slope force at the input channel and
///      cancels it online.
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_dob_stiction_robot
///   ./build/ct/ct/ct_ex_dob_stiction_robot [--csv dob_stiction.csv]

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>

#include "ct/ct.hpp"

namespace {

struct Config {
  double dt = 0.01;
  int steps = 1600;  // 16.0 s (two full rounded-square cycles)

  // Nominal linear planar robot parameters
  double mass = 4.0;
  double c_nom = 0.8;  // nominal viscous damping (N*s/m)

  // Unmodeled physical friction + Stribeck stiction + gentle slope load
  double f_static = 5.0;     // static breakaway stiction (N)
  double f_coulomb = 2.6;    // Coulomb kinetic friction (N)
  double v_stribeck = 0.07;  // Stribeck transition speed (m/s)
  double c_extra = 0.45;     // unmodeled extra viscous drag (N*s/m)
  double slope_fx = 0.60;    // constant unmodeled bias X (N)
  double slope_fy = -0.45;   // constant unmodeled bias Y (N)

  // Noisy full-state measurements y = [px, py, vx, vy] + noise
  double sigma_pos = 0.0015;
  double sigma_vel = 0.015;
};

void ReferenceAt(double t, ct::VectorRef x_ref, ct::VectorRef a_ref) {
  // Rounded-square Lissajous-like trajectory with strong slow-downs & reversals
  // at corners so each axis repeatedly crosses v = 0 into the stiction zone.
  const double w = 0.7853981633974483;  // pi / 4 -> 8.0 s period
  const double s1 = std::sin(w * t);
  const double c1 = std::cos(w * t);
  const double s3 = std::sin(3.0 * w * t);
  const double c3 = std::cos(3.0 * w * t);

  const double amp = 0.70;
  const double shape = 0.16;  // 3rd harmonic flattens & pauses near +/-amp

  x_ref(0) = amp * (c1 + shape * c3);
  x_ref(1) = amp * (s1 - shape * s3);

  x_ref(2) = amp * (-w * s1 - 3.0 * w * shape * s3);
  x_ref(3) = amp * (w * c1 - 3.0 * w * shape * c3);

  a_ref(0) = amp * (-w * w * c1 - 9.0 * w * w * shape * c3);
  a_ref(1) = amp * (-w * w * s1 + 9.0 * w * w * shape * s3);
}

ct::Vector NonlinearFrictionDisturbance(const ct::ConstVectorRef& x,
                                        const ct::ConstVectorRef& u,
                                        const Config& cfg) {
  const double vx = x(2);
  const double vy = x(3);
  const double v_mag = std::hypot(vx, vy);

  // Stribeck curve transitioning from F_static at v=0 down to F_coulomb.
  const double f_env =
      cfg.f_coulomb + (cfg.f_static - cfg.f_coulomb) *
                          std::exp(-std::pow(v_mag / cfg.v_stribeck, 2));

  ct::Vector f_fric(2);
  const double v_stick_thresh = 0.005;
  const double ux_net = u(0) + cfg.slope_fx;
  const double uy_net = u(1) + cfg.slope_fy;
  const double u_net_mag = std::hypot(ux_net, uy_net);

  if (v_mag < v_stick_thresh && u_net_mag <= cfg.f_static) {
    // True static lockup: stiction cancels net applied force + slope bias.
    f_fric(0) = -ux_net;
    f_fric(1) = -uy_net;
  } else {
    const double denom = std::sqrt(vx * vx + vy * vy + 0.004 * 0.004);
    f_fric(0) = -f_env * (vx / denom) - cfg.c_extra * vx;
    f_fric(1) = -f_env * (vy / denom) - cfg.c_extra * vy;
  }

  ct::Vector d_true(2);
  d_true(0) = f_fric(0) + cfg.slope_fx;
  d_true(1) = f_fric(1) + cfg.slope_fy;
  return d_true;
}

}  // namespace

int main(int argc, char** argv) {
  Config cfg;
  std::string csv_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    } else if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: " << argv[0] << " [--csv path]\n";
      return 0;
    }
  }

  // 1. Exact continuous -> discrete nominal linear plant.
  //    x = [px, py, vx, vy], u = [Fx, Fy]
  ct::Matrix A_c = ct::Matrix::Zero(4, 4);
  A_c(0, 2) = 1.0;
  A_c(1, 3) = 1.0;
  A_c(2, 2) = -cfg.c_nom / cfg.mass;
  A_c(3, 3) = -cfg.c_nom / cfg.mass;

  ct::Matrix B_c = ct::Matrix::Zero(4, 2);
  B_c(2, 0) = 1.0 / cfg.mass;
  B_c(3, 1) = 1.0 / cfg.mass;

  const auto disc = ct::ExactDiscretize(A_c, B_c, cfg.dt);
  const ct::Matrix& A_d = disc.A_d;
  const ct::Matrix& B_d = disc.B_d;
  const ct::Matrix C = ct::Matrix::Identity(4, 4);

  // 2. Design nominal DLQR tracking feedback gain.
  ct::Matrix Q_lqr = ct::Matrix::Zero(4, 4);
  Q_lqr.diagonal() << 140.0, 140.0, 18.0, 18.0;
  ct::Matrix R_lqr = ct::Matrix::Identity(2, 2) * 0.12;
  const auto lqr = ct::Dlqr(A_d, B_d, Q_lqr, R_lqr);
  if (!lqr.converged) {
    std::cerr << "Dlqr failed to converge\n";
    return 1;
  }
  const ct::Matrix& K = lqr.K;

  // 3. Configure Input Disturbance Observer:
  //    x_{k+1} = A_d x_k + B_d (u_k + d_k),  d_{k+1} = gamma * d_k.
  ct::Matrix Q_x = ct::Matrix::Zero(4, 4);
  Q_x.diagonal() << 1e-6, 1e-6, 5e-4, 5e-4;
  ct::Matrix Q_d = ct::Matrix::Identity(2, 2) * 0.45;  // fast friction tracking
  ct::Matrix R_meas = ct::Matrix::Zero(4, 4);
  R_meas.diagonal() << cfg.sigma_pos * cfg.sigma_pos,
      cfg.sigma_pos * cfg.sigma_pos, cfg.sigma_vel * cfg.sigma_vel,
      cfg.sigma_vel * cfg.sigma_vel;

  ct::Vector x_init(4), a_init(2);
  ReferenceAt(0.0, ct::VectorRef(x_init), ct::VectorRef(a_init));
  ct::Matrix P0 = ct::Matrix::Identity(6, 6);
  P0.topLeftCorner(4, 4) *= 0.01;
  P0.bottomRightCorner(2, 2) *= 10.0;

  ct::DisturbanceObserver dob;
  dob.ConfigureLinear(
      A_d, B_d, C, Q_x, Q_d, R_meas, x_init, ct::Vector::Zero(2), P0,
      ct::DisturbanceObserver::Mode::kInputDisturbance, ct::Matrix(), 0.999);

  // 4. Simulate baseline LQR vs LQR + Input-DOB on identical noise realization.
  std::mt19937 rng(7);
  std::normal_distribution<double> n_pos(0.0, cfg.sigma_pos);
  std::normal_distribution<double> n_vel(0.0, cfg.sigma_vel);

  ct::Vector x_base = x_init;
  ct::Vector x_dob = x_init;
  ct::Vector x_ref(4), a_ref(2), u_ff(2), u_base(2), u_dob(2), noise(4), y(4);

  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    if (!csv.is_open()) {
      std::cerr << "Failed to open CSV output: " << csv_path << "\n";
      return 1;
    }
    csv << "t,ref_x,ref_y,ref_vx,ref_vy,"
           "base_x,base_y,base_vx,base_vy,"
           "dob_x,dob_y,dob_vx,dob_vy,"
           "d_true_x,d_true_y,d_est_x,d_est_y,u_base_x,u_dob_x\n";
  }

  double base_pos_sq = 0.0;
  double dob_pos_sq = 0.0;
  double base_max_err = 0.0;
  double dob_max_err = 0.0;
  double d_err_sq = 0.0;

  for (int k = 0; k < cfg.steps; ++k) {
    const double t = k * cfg.dt;
    ReferenceAt(t, ct::VectorRef(x_ref), ct::VectorRef(a_ref));

    noise << n_pos(rng), n_pos(rng), n_vel(rng), n_vel(rng);
    u_ff << cfg.mass * a_ref(0) + cfg.c_nom * x_ref(2),
        cfg.mass * a_ref(1) + cfg.c_nom * x_ref(3);

    // Baseline LQR (using noisy measurements without DOB).
    const ct::Vector y_base = x_base + noise;
    u_base = u_ff - K * (y_base - x_ref);
    const ct::Vector d_true_base =
        NonlinearFrictionDisturbance(x_base, u_base, cfg);
    x_base = A_d * x_base + B_d * (u_base + d_true_base);

    // LQR + Input Disturbance Observer (u = u_nom - d_est).
    const ct::Vector& x_hat = dob.state();
    const ct::Vector& d_est_prev = dob.disturbance();
    u_dob = u_ff - K * (x_hat - x_ref) - d_est_prev;

    const ct::Vector d_true_dob =
        NonlinearFrictionDisturbance(x_dob, u_dob, cfg);
    dob.Predict(t, u_dob);
    x_dob = A_d * x_dob + B_d * (u_dob + d_true_dob);
    // Clamp sub-millimeter creep in pure static stick regime for realism.
    if (x_dob.tail(2).norm() < 0.002 &&
        std::hypot(u_dob(0) + cfg.slope_fx, u_dob(1) + cfg.slope_fy) <=
            cfg.f_static) {
      x_dob.tail(2).setZero();
    }
    if (x_base.tail(2).norm() < 0.002 &&
        std::hypot(u_base(0) + cfg.slope_fx, u_base(1) + cfg.slope_fy) <=
            cfg.f_static) {
      x_base.tail(2).setZero();
    }
    y = x_dob + noise;
    dob.Update(t + cfg.dt, y);

    ct::Vector x_ref_next(4), a_ref_next(2);
    ReferenceAt(t + cfg.dt, ct::VectorRef(x_ref_next),
                ct::VectorRef(a_ref_next));
    const double eb = (x_base.head(2) - x_ref_next.head(2)).norm();
    const double ed = (x_dob.head(2) - x_ref_next.head(2)).norm();
    base_pos_sq += eb * eb;
    dob_pos_sq += ed * ed;
    base_max_err = std::max(base_max_err, eb);
    dob_max_err = std::max(dob_max_err, ed);

    if (k > 30) {
      d_err_sq += (dob.disturbance() - d_true_dob).squaredNorm();
    }

    if (csv.is_open()) {
      csv << std::setprecision(7) << (t + cfg.dt) << "," << x_ref_next(0) << ","
          << x_ref_next(1) << "," << x_ref_next(2) << "," << x_ref_next(3)
          << "," << x_base(0) << "," << x_base(1) << "," << x_base(2) << ","
          << x_base(3) << "," << x_dob(0) << "," << x_dob(1) << "," << x_dob(2)
          << "," << x_dob(3) << "," << d_true_dob(0) << "," << d_true_dob(1)
          << "," << dob.disturbance()(0) << "," << dob.disturbance()(1) << ","
          << u_base(0) << "," << u_dob(0) << "\n";
    }
  }

  const auto n = static_cast<double>(cfg.steps);
  const double rmse_base = std::sqrt(base_pos_sq / n);
  const double rmse_dob = std::sqrt(dob_pos_sq / n);
  const double rmse_dist =
      std::sqrt(d_err_sq / static_cast<double>(cfg.steps - 31));

  std::cout << std::fixed << std::setprecision(4) << "dob_stiction_robot:\n"
            << "  Baseline LQR (no DOB): pos RMSE=" << rmse_base * 100.0
            << " cm, max err=" << base_max_err * 100.0 << " cm\n"
            << "  LQR + Input DOB:       pos RMSE=" << rmse_dob * 100.0
            << " cm, max err=" << dob_max_err * 100.0 << " cm\n"
            << "  Disturbance RMSE ||d_est - d_true||=" << rmse_dist << " N\n";

  if (rmse_dob >= 0.4 * rmse_base) {
    return 1;
  }
  return 0;
}
