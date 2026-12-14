#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>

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
  pin.set_joint_damping(0.35);
  const int nx = pin.nx();
  const int nu = pin.nu();  // 15: waist_yaw + 7 left + 7 right
  constexpr double dt = 0.025;
  constexpr int N = 40;  // 1.0s bimanual horizon
  const ct::DiscreteDynamics dyn = pin.AsDiscreteDynamics(dt, 1, true);

  // Ready bimanual posture: elbows slightly bent in front of chest
  ct::Vector x0 = ct::Vector::Zero(nx);
  x0(4) = 0.85;   // left_elbow_joint
  x0(11) = 0.85;  // right_elbow_joint
  const int l_id = pin.FrameId("left_rubber_hand");
  const int r_id = pin.FrameId("right_rubber_hand");
  ct::Vector p_l0(3), p_r0(3);
  ct::Matrix R_l0(3, 3), R_r0(3, 3);
  pin.FramePose(x0.head(nu), l_id, ct::VectorRef(p_l0), ct::MatrixRef(R_l0));
  pin.FramePose(x0.head(nu), r_id, ct::VectorRef(p_r0), ct::MatrixRef(R_r0));
  const ct::Vector mid0 = 0.5 * (p_l0 + p_r0);
  const Eigen::Vector3d half_sep(0.0, 0.16, 0.0);  // 32cm bimanual grasp width

  // Bimanual coordinated circular lift-and-yaw motion
  auto bimanual_center = [mid0](double t) {
    const double s = std::min(1.0, t / 1.5);
    const double w = 2.0 * std::numbers::pi * 0.5;
    Eigen::Vector3d c = mid0;
    c(0) += 0.10 * s;
    c(1) += 0.10 * std::sin(w * t);
    c(2) += 0.14 * (1.0 - std::cos(w * t)) * 0.5;
    return c;
  };

  auto left_ref = [bimanual_center, half_sep, R_l0](double t, ct::VectorRef p,
                                                    ct::MatrixRef R) {
    p = bimanual_center(t) + half_sep;
    R = R_l0;
  };
  auto right_ref = [bimanual_center, half_sep, R_r0](double t, ct::VectorRef p,
                                                     ct::MatrixRef R) {
    p = bimanual_center(t) - half_sep;
    R = R_r0;
  };

  ct::CostModel cost = ct::CostModel::Composite(nx, nu);
  const ct::Matrix Q_pos = ct::Matrix::Identity(3, 3) * 180.0;
  const ct::Matrix Q_rot = ct::Matrix::Identity(3, 3) * 12.0;
  cost.AddStageTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "left_rubber_hand", Q_pos, Q_rot, left_ref, Q_pos * 3.0, Q_rot * 3.0));
  cost.AddStageTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "right_rubber_hand", Q_pos, Q_rot, right_ref, Q_pos * 3.0, Q_rot * 3.0));
  cost.AddTerminalTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "left_rubber_hand", Q_pos, Q_rot, left_ref, Q_pos * 3.0, Q_rot * 3.0));
  cost.AddTerminalTerm(pin.CreateTaskSpacePoseTimeVaryingCost(
      "right_rubber_hand", Q_pos, Q_rot, right_ref, Q_pos * 3.0, Q_rot * 3.0));

  ct::Matrix Q_reg = ct::Matrix::Zero(nx, nx);
  Q_reg.diagonal().head(nu).setConstant(0.08);
  Q_reg.diagonal().tail(nu).setConstant(0.15);
  const ct::Matrix R_reg = ct::Matrix::Identity(nu, nu) * 5e-3;
  const ct::CostTerm reg = ct::CostTerm::Quadratic(Q_reg, R_reg, x0);
  cost.AddStageTerm(reg);
  cost.AddTerminalTerm(reg);

  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.max_iterations = 25;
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

  const ct::Vector& xf = gnms.x_trajectory().back();
  const ct::Vector pl_f = pin.FramePosition(xf.head(nu), l_id);
  const ct::Vector pr_f = pin.FramePosition(xf.head(nu), r_id);
  const double span_err = std::abs((pl_f - pr_f).norm() - 0.32);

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
    const auto& xt = gnms.x_trajectory();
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
            << " ms, span_err=" << span_err
            << " m, defect=" << res.final_defect_l1 << "\n";
  return (res.converged && span_err < 0.05) ? 0 : 1;
}
