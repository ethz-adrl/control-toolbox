/// @file ekf_diff_drive.cpp
/// @brief Joint Pose + Parameter EKF on a 2D Differential Drive Robot with
///        Uncertain Wheel Base and Time-Varying Wheel Slip.
///
/// Compares on the exact same noisy range-bearing + compass realization:
///   1. Nominal open-loop odometry (wrong wheel base b_nom, zero slip).
///   2. Pose-only 3-state EKF ([px, py, theta] with wrong nominal parameters).
///   3. Augmented 6-state EKF ([px, py, theta, b, s_L, s_R]) that estimates
///      unknown wheel base b and per-wheel traction factors (s_L, s_R),
///      including a sudden left-wheel slick patch at t = 9.0 s.
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_ekf_diff_drive
///   ./build/ct/ct/ct_ex_ekf_diff_drive [--csv ekf_diff_drive.csv]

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
  double dt = 0.02;
  int steps = 900;  // 18.0 s figure-8 / slalom drive

  // Nominal physical model known to dead-reckoning & 3-state EKF
  double r_wheel = 0.10;
  double b_nom = 0.50;

  // True unknown physical parameters
  double b_true = 0.58;        // +16% actual wheelbase mismatch
  double sL_true_pre = 0.93;   // initial left traction factor
  double sL_true_post = 0.78;  // slick patch at t = t_slip
  double t_slip = 9.0;
  double sR_true = 0.96;  // right traction factor

  // Two UWB range beacons + noisy magnetometer heading
  double b1_x = 3.5;
  double b1_y = 2.5;
  double b2_x = -2.5;
  double b2_y = 2.0;
  double sigma_range = 0.07;
  double sigma_heading = 0.035;
};

void DiffDriveCommand(double t, double* u_L, double* u_R) {
  // Smooth multi-frequency steering keeps heading in [-1.8, 1.8] rad while
  // exciting both forward velocity and positive/negative angular rate.
  const double v_cmd = 0.70 + 0.35 * std::sin(0.45 * t);
  const double w_cmd = 1.35 * std::sin(0.85 * t) + 0.45 * std::cos(1.50 * t);
  // Nominal inverse kinematics for reference wheel speeds (rad/s)
  const double r = 0.10;
  const double b = 0.50;
  *u_L = (v_cmd - 0.5 * b * w_cmd) / r;
  *u_R = (v_cmd + 0.5 * b * w_cmd) / r;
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

  // 1. Define true nonlinear plant (nx=3) with time-varying wheel slip.
  auto true_ode = [&cfg](double t, const ct::ConstVectorRef& x,
                         const ct::ConstVectorRef& u, ct::VectorRef xdot) {
    const double sL = (t >= cfg.t_slip) ? cfg.sL_true_post : cfg.sL_true_pre;
    const double vL = sL * cfg.r_wheel * u(0);
    const double vR = cfg.sR_true * cfg.r_wheel * u(1);
    const double v = 0.5 * (vL + vR);
    const double w = (vR - vL) / cfg.b_true;
    xdot(0) = v * std::cos(x(2));
    xdot(1) = v * std::sin(x(2));
    xdot(2) = w;
  };
  ct::RK4Integrator true_rk4(3, 2, true_ode);
  ct::DiscreteDynamics true_dyn = true_rk4.AsDiscreteDynamics(cfg.dt, 2);

  // 2. Nominal 3-state pose dynamics (for dead reckoning and 3-state EKF).
  auto nom_ode = [&cfg](double /*t*/, const ct::ConstVectorRef& x,
                        const ct::ConstVectorRef& u, ct::VectorRef xdot) {
    const double vL = cfg.r_wheel * u(0);
    const double vR = cfg.r_wheel * u(1);
    const double v = 0.5 * (vL + vR);
    const double w = (vR - vL) / cfg.b_nom;
    xdot(0) = v * std::cos(x(2));
    xdot(1) = v * std::sin(x(2));
    xdot(2) = w;
  };
  ct::RK4Integrator nom_rk4(3, 2, nom_ode);
  ct::DiscreteDynamics nom_dyn = nom_rk4.AsDiscreteDynamics(cfg.dt, 2);

  // 3. Augmented 6-state dynamics: x = [px, py, theta, b, sL, sR].
  auto aug_ode = [&cfg](double /*t*/, const ct::ConstVectorRef& x,
                        const ct::ConstVectorRef& u, ct::VectorRef xdot) {
    const double b = std::clamp(x(3), 0.25, 1.20);
    const double sL = std::clamp(x(4), 0.35, 1.35);
    const double sR = std::clamp(x(5), 0.35, 1.35);
    const double vL = sL * cfg.r_wheel * u(0);
    const double vR = sR * cfg.r_wheel * u(1);
    const double v = 0.5 * (vL + vR);
    const double w = (vR - vL) / b;
    xdot(0) = v * std::cos(x(2));
    xdot(1) = v * std::sin(x(2));
    xdot(2) = w;
    xdot(3) = 0.0;
    xdot(4) = 0.0;
    xdot(5) = 0.0;
  };
  ct::RK4Integrator aug_rk4(6, 2, aug_ode);
  ct::DiscreteDynamics aug_dyn = aug_rk4.AsDiscreteDynamics(cfg.dt, 2);

  // 4. Measurement model: 2 range beacons + noisy magnetometer heading (ny=3).
  auto meas_fn = [&cfg](double /*t*/, const ct::ConstVectorRef& x,
                        ct::VectorRef y) {
    y(0) = std::hypot(x(0) - cfg.b1_x, x(1) - cfg.b1_y);
    y(1) = std::hypot(x(0) - cfg.b2_x, x(1) - cfg.b2_y);
    y(2) = x(2);
  };
  auto meas_jac3 = [&cfg](double /*t*/, const ct::ConstVectorRef& x,
                          ct::MatrixRef H) {
    H.setZero();
    const double d1 =
        std::max(1e-6, std::hypot(x(0) - cfg.b1_x, x(1) - cfg.b1_y));
    const double d2 =
        std::max(1e-6, std::hypot(x(0) - cfg.b2_x, x(1) - cfg.b2_y));
    H(0, 0) = (x(0) - cfg.b1_x) / d1;
    H(0, 1) = (x(1) - cfg.b1_y) / d1;
    H(1, 0) = (x(0) - cfg.b2_x) / d2;
    H(1, 1) = (x(1) - cfg.b2_y) / d2;
    H(2, 2) = 1.0;
  };

  // Measurement noise covariance R.
  ct::Matrix R = ct::Matrix::Zero(3, 3);
  R.diagonal() << cfg.sigma_range * cfg.sigma_range,
      cfg.sigma_range * cfg.sigma_range, cfg.sigma_heading * cfg.sigma_heading;

  // Pose-only EKF (3 states) with nominal parameters.
  ct::Matrix Q3 = ct::Matrix::Zero(3, 3);
  Q3.diagonal() << 2e-4, 2e-4, 2e-4;
  ct::Vector x0_3(3);
  x0_3 << 0.0, 0.0, 0.25;
  ct::Matrix P0_3 = ct::Matrix::Zero(3, 3);
  P0_3.diagonal() << 0.04, 0.04, 0.02;
  ct::ExtendedKalmanFilter ekf3(nom_dyn, 3, meas_fn, Q3, R, x0_3, P0_3,
                                meas_jac3);

  // Joint pose + parameter EKF (6 states).
  ct::Matrix Q6 = ct::Matrix::Zero(6, 6);
  // Small pose process noise + slow parameter random walk to track slip steps.
  Q6.diagonal() << 1e-5, 1e-5, 1e-5, 2e-6, 1.5e-5, 1.5e-5;
  ct::Vector x0_6(6);
  x0_6 << 0.0, 0.0, 0.25, cfg.b_nom, 1.0, 1.0;
  ct::Matrix P0_6 = ct::Matrix::Zero(6, 6);
  P0_6.diagonal() << 0.04, 0.04, 0.02, 0.015, 0.025, 0.025;
  ct::ExtendedKalmanFilter ekf6(aug_dyn, 3, meas_fn, Q6, R, x0_6, P0_6,
                                meas_jac3);

  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    if (!csv.is_open()) {
      std::cerr << "Failed to open CSV output: " << csv_path << "\n";
      return 1;
    }
    csv << "t,true_x,true_y,true_th,true_b,true_sL,true_sR,"
           "odom_x,odom_y,odom_th,"
           "ekf3_x,ekf3_y,ekf3_th,"
           "ekf6_x,ekf6_y,ekf6_th,ekf6_b,ekf6_sL,ekf6_sR,"
           "std_b,std_sL,std_sR\n";
  }

  // 5. Simulate plant + estimators with deterministic RNG seed.
  std::mt19937 rng(42);
  std::normal_distribution<double> n_r(0.0, cfg.sigma_range);
  std::normal_distribution<double> n_h(0.0, cfg.sigma_heading);

  ct::Vector x_true = x0_3;
  ct::Vector x_odom = x0_3;
  ct::Vector x_next(3), odom_next(3), u(2), y(3);

  double odom_sq = 0.0;
  double ekf3_sq = 0.0;
  double ekf6_sq = 0.0;

  for (int k = 0; k < cfg.steps; ++k) {
    const double t = k * cfg.dt;
    double uL = 0.0, uR = 0.0;
    DiffDriveCommand(t, &uL, &uR);
    u << uL, uR;

    true_dyn.Evaluate(t, x_true, u, ct::VectorRef(x_next));
    nom_dyn.Evaluate(t, x_odom, u, ct::VectorRef(odom_next));
    x_true = x_next;
    x_odom = odom_next;

    meas_fn(t + cfg.dt, x_true, ct::VectorRef(y));
    y(0) += n_r(rng);
    y(1) += n_r(rng);
    y(2) += n_h(rng);

    ekf3.Predict(t, u);
    ekf3.Update(t + cfg.dt, y);

    ekf6.Predict(t, u);
    ekf6.Update(t + cfg.dt, y);

    const double e_odom = (x_odom.head(2) - x_true.head(2)).squaredNorm();
    const double e_ekf3 = (ekf3.state().head(2) - x_true.head(2)).squaredNorm();
    const double e_ekf6 = (ekf6.state().head(2) - x_true.head(2)).squaredNorm();
    odom_sq += e_odom;
    ekf3_sq += e_ekf3;
    ekf6_sq += e_ekf6;

    if (csv.is_open()) {
      const double sL_true =
          (t + cfg.dt >= cfg.t_slip) ? cfg.sL_true_post : cfg.sL_true_pre;
      const ct::Vector& s6 = ekf6.state();
      const ct::Matrix& P6 = ekf6.covariance();
      csv << std::setprecision(7) << (t + cfg.dt) << "," << x_true(0) << ","
          << x_true(1) << "," << x_true(2) << "," << cfg.b_true << ","
          << sL_true << "," << cfg.sR_true << "," << x_odom(0) << ","
          << x_odom(1) << "," << x_odom(2) << "," << ekf3.state()(0) << ","
          << ekf3.state()(1) << "," << ekf3.state()(2) << "," << s6(0) << ","
          << s6(1) << "," << s6(2) << "," << s6(3) << "," << s6(4) << ","
          << s6(5) << "," << std::sqrt(std::max(0.0, P6(3, 3))) << ","
          << std::sqrt(std::max(0.0, P6(4, 4))) << ","
          << std::sqrt(std::max(0.0, P6(5, 5))) << "\n";
    }
  }

  const auto n = static_cast<double>(cfg.steps);
  const double rmse_odom = std::sqrt(odom_sq / n);
  const double rmse_ekf3 = std::sqrt(ekf3_sq / n);
  const double rmse_ekf6 = std::sqrt(ekf6_sq / n);
  const ct::Vector& s6 = ekf6.state();

  std::cout << std::fixed << std::setprecision(4) << "ekf_diff_drive:\n"
            << "  Pose RMSE: odometry=" << rmse_odom
            << " m, EKF(3-state)=" << rmse_ekf3
            << " m, EKF(6-state joint)=" << rmse_ekf6 << " m\n"
            << "  Params (true vs est):\n"
            << "    wheel_base b: " << cfg.b_true << " vs " << s6(3) << " m\n"
            << "    slip sL(post): " << cfg.sL_true_post << " vs " << s6(4)
            << "\n"
            << "    slip sR:       " << cfg.sR_true << " vs " << s6(5) << "\n";

  if (rmse_ekf6 >= rmse_ekf3 || std::abs(s6(3) - cfg.b_true) > 0.03 ||
      std::abs(s6(4) - cfg.sL_true_post) > 0.05 ||
      std::abs(s6(5) - cfg.sR_true) > 0.05) {
    return 1;
  }
  return 0;
}
