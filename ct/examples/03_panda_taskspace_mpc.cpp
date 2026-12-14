#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

#include "ct/ct.hpp"
#include "ct/models/assets.hpp"
#include "ct/pinocchio.hpp"

int main(int argc, char** argv) {
  std::string csv_path;
  if (argc > 2 && std::string(argv[1]) == "--csv") {
    csv_path = argv[2];
  }

  ct::PinocchioDynamics pin =
      ct::PinocchioDynamics::FromUrdf(ct::models::UrdfPath("panda"), false);
  pin.set_joint_damping(0.4);
  const int nx = pin.nx();
  const int nu = pin.nu();
  constexpr double dt = 0.02;
  constexpr int N = 22;  // 0.44s MPC preview

  const ct::DiscreteDynamics dyn = pin.AsDiscreteDynamics(dt, 1, true);

  // Natural ready pose (elbow bent forward, wrist down)
  ct::Vector x0 = ct::Vector::Zero(nx);
  x0.head(nu) << 0.0, -0.55, 0.0, -2.15, 0.0, 1.60, 0.785;
  const int ee_id = pin.FrameId("ee_frame");
  ct::Vector p_center(3);
  ct::Matrix R_nominal(3, 3);
  pin.FramePose(x0.head(nu), ee_id, ct::VectorRef(p_center),
                ct::MatrixRef(R_nominal));

  // Tilted 3D figure-8 (Lissajous) reference trajectory
  auto ref_fn = [p_center, R_nominal](double t, ct::VectorRef p_ref,
                                      ct::MatrixRef R_ref) {
    const double w = 2.0;  // rad/s
    p_ref(0) = p_center(0) + 0.08 * std::sin(2.0 * w * t);
    p_ref(1) = p_center(1) + 0.16 * std::sin(w * t);
    p_ref(2) = p_center(2) + 0.07 * (1.0 - std::cos(w * t));
    const Eigen::AngleAxisd tilt(0.22 * std::sin(w * t),
                                 Eigen::Vector3d::UnitY());
    R_ref = R_nominal * tilt.toRotationMatrix();
  };

  ct::CostModel cost = ct::CostModel::Composite(nx, nu);
  const ct::Matrix Q_pos = ct::Matrix::Identity(3, 3) * 600.0;
  const ct::Matrix Q_rot = ct::Matrix::Identity(3, 3) * 20.0;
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

  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.max_iterations = 4;
  opts.num_threads = 2;
  opts.lm_init = 1e-2;
  opts.qp_backend = ct::LQOCSolver::Backend::kHpipm;

  ct::GnmsMPC mpc(dyn, cost, N, dt, opts);
  mpc.solver().SetInputBounds(-pin.EffortLimits(), pin.EffortLimits());

  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    csv << "t,q0,q1,q2,q3,q4,q5,q6,ee_x,ee_y,ee_z,ref_x,ref_y,ref_z,solve_ms";
    for (int l = 0; l <= 7; ++l)
      csv << ",l" << l << "_x,l" << l << "_y,l" << l << "_z";
    csv << "\n";
  }

  ct::Vector x = x0;
  ct::Vector u = ct::Vector::Zero(nu);
  constexpr int kSteps = 160;  // 3.2s receding-horizon tracking
  double sum_ms = 0.0;
  double max_err = 0.0;
  for (int k = 0; k < kSteps; ++k) {
    const double t = k * dt;
    const auto t0 = std::chrono::steady_clock::now();
    (void)mpc.Step(t, x, ct::VectorRef(u));
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
    sum_ms += ms;

    ct::Vector p_ee(3), p_r(3);
    ct::Matrix R_ee(3, 3), R_r(3, 3);
    pin.FramePose(x.head(nu), ee_id, ct::VectorRef(p_ee), ct::MatrixRef(R_ee));
    ref_fn(t, ct::VectorRef(p_r), ct::MatrixRef(R_r));
    if (k > 30) {
      max_err = std::max(max_err, (p_ee - p_r).norm());
    }

    if (csv.is_open()) {
      csv << std::setprecision(7) << t;
      for (int i = 0; i < nu; ++i) csv << "," << x(i);
      csv << "," << p_ee(0) << "," << p_ee(1) << "," << p_ee(2) << "," << p_r(0)
          << "," << p_r(1) << "," << p_r(2) << "," << ms;
      for (int l = 0; l <= 7; ++l) {
        const ct::Vector pl = pin.FramePosition(
            x.head(nu), pin.FrameId("link" + std::to_string(l)));
        csv << "," << pl(0) << "," << pl(1) << "," << pl(2);
      }
      csv << "\n";
    }

    ct::Vector xn(nx);
    dyn.Evaluate(t, x, u, ct::VectorRef(xn));
    x = xn;
  }

  std::cout << "[03_panda_taskspace_mpc] avg_mpc=" << (sum_ms / kSteps)
            << " ms, steady_pos_err=" << max_err << " m\n";
  return (max_err < 0.03) ? 0 : 1;
}
