#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>

#include "ct/ct.hpp"
#include "ct/models/assets.hpp"
#include "ct/pinocchio.hpp"

int main(int argc, char** argv) {
  std::string csv_path;
  if (argc > 2 && std::string(argv[1]) == "--csv") {
    csv_path = argv[2];
  }

  ct::PinocchioDynamics pin = ct::PinocchioDynamics::FromUrdf(
      ct::models::UrdfPath("humanoid_dual_arm"), false);
  pin.set_joint_damping(0.28);
  const int nx = pin.nx();
  const int nu = pin.nu();  // 15: waist_yaw + 7 left + 7 right
  constexpr double dt = 0.025;
  constexpr int N = 100;  // 2.5s barbell clean, press & overhead twist
  const ct::DiscreteDynamics dyn = pin.AsDiscreteDynamics(dt, 1, true);

  // Start in deep hang posture gripping the barbell at hip height.
  ct::Vector x0 = ct::Vector::Zero(nx);
  x0(1) = 0.42;   // left_shoulder_pitch_joint
  x0(2) = 0.14;   // left_shoulder_roll_joint
  x0(4) = 0.55;   // left_elbow_joint
  x0(8) = 0.42;   // right_shoulder_pitch_joint
  x0(9) = -0.14;  // right_shoulder_roll_joint
  x0(11) = 0.55;  // right_elbow_joint

  const int l_id = pin.FrameId("left_rubber_hand");
  const int r_id = pin.FrameId("right_rubber_hand");
  ct::Vector p_l0(3), p_r0(3);
  ct::Matrix R_l0(3, 3), R_r0(3, 3);
  pin.FramePose(x0.head(nu), l_id, ct::VectorRef(p_l0), ct::MatrixRef(R_l0));
  pin.FramePose(x0.head(nu), r_id, ct::VectorRef(p_r0), ct::MatrixRef(R_r0));
  const Eigen::Vector3d p_hang = 0.5 * (p_l0 + p_r0);
  const double half_grip = 0.5 * (p_l0(1) - p_r0(1));
  const double grip_span = 2.0 * half_grip;
  const Eigen::Vector3d p_rack(0.24, 0.0, 0.27);
  const Eigen::Vector3d p_overhead(0.14, 0.0, 0.62);

  auto smoothstep = [](double a, double b, double t) {
    const double u = std::clamp((t - a) / (b - a), 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
  };

  // Barbell center (in world frame), waist yaw twist, and hand elevation pitch.
  auto lift_state = [p_hang, p_rack, p_overhead, smoothstep](
                        double t, Eigen::Vector3d& center, double& yaw,
                        double& pitch_delta) {
    if (t < 0.55) {
      const double s = smoothstep(0.0, 0.55, t);
      center = (1.0 - s) * p_hang + s * p_rack;
      center(0) += 0.07 * std::sin(std::numbers::pi * s);  // pull past thighs
      yaw = 0.0;
      pitch_delta = -0.75 * s;
    } else if (t < 1.20) {
      const double s = smoothstep(0.55, 1.20, t);
      center = (1.0 - s) * p_rack + s * p_overhead;
      center(0) += 0.07 * std::sin(std::numbers::pi * s);  // clear chin & head
      yaw = 0.0;
      pitch_delta = -0.75 - 1.15 * s;
    } else if (t < 1.95) {
      const double s = (t - 1.20) / 0.75;
      center = p_overhead;
      center(2) += 0.03 * std::sin(2.0 * std::numbers::pi * s);
      yaw = 0.55 * std::sin(2.0 * std::numbers::pi * s);
      pitch_delta = -1.90;
    } else {
      const double s = smoothstep(1.95, 2.50, t);
      center = (1.0 - s) * p_overhead + s * p_hang;
      center(0) += 0.10 * std::sin(std::numbers::pi * s);
      yaw = 0.0;
      pitch_delta = -1.90 * (1.0 - s);
    }
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    center = Eigen::Vector3d(cy * center(0) - sy * center(1),
                             sy * center(0) + cy * center(1), center(2));
  };

  auto left_ref = [lift_state, half_grip, R_l0](double t, ct::VectorRef p,
                                                ct::MatrixRef R) {
    Eigen::Vector3d c;
    double yaw = 0.0, pitch = 0.0;
    lift_state(t, c, yaw, pitch);
    const Eigen::Matrix3d R_yaw =
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d R_bar =
        R_yaw *
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
    p = c + R_yaw * Eigen::Vector3d(0.0, half_grip, 0.0);
    R = R_bar * R_l0;
  };

  auto right_ref = [lift_state, half_grip, R_r0](double t, ct::VectorRef p,
                                                 ct::MatrixRef R) {
    Eigen::Vector3d c;
    double yaw = 0.0, pitch = 0.0;
    lift_state(t, c, yaw, pitch);
    const Eigen::Matrix3d R_yaw =
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d R_bar =
        R_yaw *
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
    p = c - R_yaw * Eigen::Vector3d(0.0, half_grip, 0.0);
    R = R_bar * R_r0;
  };

  ct::CostModel cost = ct::CostModel::Composite(nx, nu);
  const ct::Matrix Q_pos = ct::Matrix::Identity(3, 3) * 320.0;
  const ct::Matrix Q_rot = ct::Matrix::Identity(3, 3) * 3.0;
  cost.AddStageTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "left_rubber_hand", Q_pos, Q_rot, left_ref, Q_pos * 2.0, Q_rot * 2.0));
  cost.AddStageTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "right_rubber_hand", Q_pos, Q_rot, right_ref, Q_pos * 2.0, Q_rot * 2.0));
  cost.AddTerminalTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "left_rubber_hand", Q_pos, Q_rot, left_ref, Q_pos * 2.0, Q_rot * 2.0));
  cost.AddTerminalTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "right_rubber_hand", Q_pos, Q_rot, right_ref, Q_pos * 2.0, Q_rot * 2.0));

  ct::Matrix Q_reg = ct::Matrix::Zero(nx, nx);
  Q_reg.diagonal().head(nu).setConstant(0.03);
  Q_reg.diagonal()(0) = 0.002;  // encourage waist yaw twist
  Q_reg.diagonal().tail(nu).setConstant(0.06);
  ct::Matrix R_reg = ct::Matrix::Identity(nu, nu) * 2.5e-3;
  R_reg(0, 0) = 5e-4;
  const ct::CostTerm reg = ct::CostTerm::Quadratic(Q_reg, R_reg, x0);
  cost.AddStageTerm(reg);
  cost.AddTerminalTerm(reg);

  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.max_iterations = 45;
  opts.num_threads = 4;
  opts.lm_init = 1e-2;
  opts.qp_backend = ct::LQOCSolver::Backend::kHpipm;

  ct::GNMS gnms(dyn, cost, N, dt, opts);
  gnms.SetInputBounds(-pin.EffortLimits(), pin.EffortLimits());
  ct::StateFeedbackPolicy pol(nx, nu, N);

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = gnms.Solve(x0, pol);
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();

  const auto& xt = gnms.x_trajectory();
  double max_span_err = 0.0;
  double max_bar_z = -1e9;
  double min_bar_z = 1e9;
  for (int k = 0; k <= N; ++k) {
    const ct::Vector pl = pin.FramePosition(xt[k].head(nu), l_id);
    const ct::Vector pr = pin.FramePosition(xt[k].head(nu), r_id);
    max_span_err =
        std::max(max_span_err, std::abs((pl - pr).norm() - grip_span));
    const double bz = 0.5 * (pl(2) + pr(2));
    max_bar_z = std::max(max_bar_z, bz);
    min_bar_z = std::min(min_bar_z, bz);
  }
  const ct::Vector pl_f = pin.FramePosition(xt.back().head(nu), l_id);
  const ct::Vector pr_f = pin.FramePosition(xt.back().head(nu), r_id);
  const double span_err = std::abs((pl_f - pr_f).norm() - grip_span);

  if (!csv_path.empty()) {
    std::ofstream csv(csv_path);
    csv << "t,lx,ly,lz,rx,ry,rz,lref_x,lref_y,lref_z,rref_x,rref_y,rref_z";
    for (int i = 0; i < nu; ++i) csv << ",q" << i;
    const std::vector<std::string> g1_vis_frames = {
        "pelvis",           "torso_link",
        "head_link",        "left_shoulder_pitch_link",
        "left_elbow_link",  "left_wrist_roll_link",
        "left_rubber_hand", "right_shoulder_pitch_link",
        "right_elbow_link", "right_wrist_roll_link",
        "right_rubber_hand"};
    for (const auto& fn : g1_vis_frames)
      csv << "," << fn << "_x," << fn << "_y," << fn << "_z";
    csv << "\n";
    for (int k = 0; k <= N; ++k) {
      const double t = k * dt;
      const ct::Vector pl = pin.FramePosition(xt[k].head(nu), l_id);
      const ct::Vector pr = pin.FramePosition(xt[k].head(nu), r_id);
      ct::Vector pr1(3), pr2(3);
      ct::Matrix rr(3, 3);
      left_ref(t, ct::VectorRef(pr1), ct::MatrixRef(rr));
      right_ref(t, ct::VectorRef(pr2), ct::MatrixRef(rr));
      csv << std::setprecision(7) << t << "," << pl(0) << "," << pl(1) << ","
          << pl(2) << "," << pr(0) << "," << pr(1) << "," << pr(2) << ","
          << pr1(0) << "," << pr1(1) << "," << pr1(2) << "," << pr2(0) << ","
          << pr2(1) << "," << pr2(2);
      for (int i = 0; i < nu; ++i) csv << "," << xt[k](i);
      for (const auto& fn : g1_vis_frames) {
        const ct::Vector pf =
            pin.FramePosition(xt[k].head(nu), pin.FrameId(fn));
        csv << "," << pf(0) << "," << pf(1) << "," << pf(2);
      }
      csv << "\n";
    }
  }

  std::cout << "[04_dual_arm_bimanual] converged=" << res.converged
            << ", iters=" << res.iterations << ", time=" << ms
            << " ms, lift_stroke=" << (max_bar_z - min_bar_z)
            << " m, max_span_err=" << max_span_err
            << " m, span_err=" << span_err
            << " m, defect=" << res.final_defect_l1 << "\n";
  return (res.converged && span_err < 0.05) ? 0 : 1;
}
