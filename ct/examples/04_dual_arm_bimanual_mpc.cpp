#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "ct/ct.hpp"
#include "ct/models/assets.hpp"
#include "ct/pinocchio.hpp"

namespace {

std::string LoadTextFile(const std::string& path) {
  std::ifstream ifs(path);
  if (!ifs) {
    throw std::runtime_error("Failed to open URDF: " + path);
  }
  std::ostringstream ss;
  ss << ifs.rdbuf();
  return ss.str();
}

// Attaches a rigid payload body (mass_kg) to either left or right hand link
// so Pinocchio ABA + computeABADerivatives capture true load transfer.
std::string AttachPayloadToHand(const std::string& urdf_xml,
                                const std::string& hand_link, double mass_kg) {
  const std::string addon =
      "\n  <link name=\"handover_payload\">\n"
      "    <inertial>\n"
      "      <origin xyz=\"0 0 0\" rpy=\"0 0 0\" />\n"
      "      <mass value=\"" +
      std::to_string(mass_kg) +
      "\" />\n"
      "      <inertia ixx=\"0.004\" ixy=\"0\" ixz=\"0\" "
      "iyy=\"0.004\" iyz=\"0\" izz=\"0.004\" />\n"
      "    </inertial>\n"
      "  </link>\n"
      "  <joint name=\"handover_payload_joint\" type=\"fixed\">\n"
      "    <origin xyz=\"0.045 0 0\" rpy=\"0 0 0\" />\n"
      "    <parent link=\"" +
      hand_link +
      "\" />\n"
      "    <child link=\"handover_payload\" />\n"
      "  </joint>\n</robot>\n";
  const std::size_t pos = urdf_xml.rfind("</robot>");
  if (pos == std::string::npos) {
    throw std::runtime_error("Invalid URDF XML: missing </robot>");
  }
  return urdf_xml.substr(0, pos) + addon;
}

}  // namespace

int main(int argc, char** argv) {
  std::string csv_path;
  if (argc > 2 && std::string(argv[1]) == "--csv") {
    csv_path = argv[2];
  }

  // Build Mode 0 (2.0 kg payload on left hand) and Mode 1 (2.0 kg on right).
  const std::string base_urdf =
      LoadTextFile(ct::models::UrdfPath("humanoid_dual_arm"));
  ct::PinocchioDynamics pin_left = ct::PinocchioDynamics::FromUrdfString(
      AttachPayloadToHand(base_urdf, "left_rubber_hand", 2.0), false);
  ct::PinocchioDynamics pin_right = ct::PinocchioDynamics::FromUrdfString(
      AttachPayloadToHand(base_urdf, "right_rubber_hand", 2.0), false);
  pin_left.set_joint_damping(0.30);
  pin_right.set_joint_damping(0.30);

  const int nx = pin_left.nx();
  const int nu = pin_left.nu();  // 15: waist_yaw + 7 left + 7 right
  constexpr double dt = 0.025;
  constexpr int N = 100;  // 2.50 s total horizon
  constexpr double t_handover = 1.25;

  ct::PhaseSequence schedule(0);
  schedule.AddSwitch(t_handover, 1);
  const ct::DiscreteDynamics dyn = ct::DiscreteDynamics::FromSwitched(
      nx, nu,
      {pin_left.AsDiscreteDynamics(dt, 1, true),
       pin_right.AsDiscreteDynamics(dt, 1, true)},
      schedule);

  // Start posture: torso turned left (+0.45 rad), left arm holding payload
  // low on the left side, right arm relaxed at right side.
  ct::Vector x0 = ct::Vector::Zero(nx);
  x0(0) = 0.48;   // waist_yaw_joint (turned left)
  x0(1) = 0.25;   // left_shoulder_pitch
  x0(2) = 0.65;   // left_shoulder_roll (out left)
  x0(4) = 0.25;   // left_elbow
  x0(8) = 0.30;   // right_shoulder_pitch
  x0(9) = -0.25;  // right_shoulder_roll
  x0(11) = 0.35;  // right_elbow

  // Rest posture target for whichever arm is currently unloaded.
  ct::Vector x_rest = ct::Vector::Zero(nx);
  x_rest(1) = 0.20;
  x_rest(2) = 0.25;
  x_rest(4) = 0.55;
  x_rest(8) = 0.20;
  x_rest(9) = -0.25;
  x_rest(11) = 0.55;

  const int l_id = pin_left.FrameId("left_rubber_hand");
  const int r_id = pin_left.FrameId("right_rubber_hand");
  const Eigen::Vector3d p_pickup = pin_left.FramePosition(x0.head(nu), l_id);
  const Eigen::Vector3d p_dropoff(0.20, -0.35, 0.44);
  const Eigen::Vector3d p_right_wait(0.16, -0.28, 0.02);
  const Eigen::Vector3d p_left_retract(0.16, 0.32, 0.04);

  ct::CostModel cost = ct::CostModel::Composite(nx, nu);

  // 1. Handover rendezvous at t = t_handover (discover meeting point in 3D):
  //    Pull relative hand offset p_L(q) - p_R(q) -> (0, 0.07, 0) at t_h,
  //    and gently damp velocities during the transfer window.
  const ct::Matrix Q_meet = ct::Matrix::Identity(3, 3) * 1400.0;
  const Eigen::Vector3d d_grasp(0.0, 0.07, 0.0);
  auto rel_pos_fn = [pin_left, l_id, r_id, nx](const ct::ConstVectorRef& x,
                                               ct::VectorRef p,
                                               ct::MatrixRef J_pos) {
    ct::Vector pl(3), pr(3);
    ct::Matrix Rl(3, 3), Rr(3, 3);
    ct::Matrix Jl_pos = ct::Matrix::Zero(3, nx);
    ct::Matrix Jr_pos = ct::Matrix::Zero(3, nx);
    ct::Matrix J_rot_tmp(3, nx);
    pin_left.StateFramePoseAndJacobian(x, l_id, ct::VectorRef(pl),
                                       ct::MatrixRef(Rl), ct::MatrixRef(Jl_pos),
                                       ct::MatrixRef(J_rot_tmp));
    pin_left.StateFramePoseAndJacobian(x, r_id, ct::VectorRef(pr),
                                       ct::MatrixRef(Rr), ct::MatrixRef(Jr_pos),
                                       ct::MatrixRef(J_rot_tmp));
    p = pl - pr;
    J_pos = Jl_pos - Jr_pos;
  };
  cost.AddStageTerm(
      ct::CostTerm::TaskSpacePosition(nx, nu, rel_pos_fn, Q_meet, d_grasp),
      ct::TimeActivation::RBFGauss({t_handover}, 0.09, 1.0));

  ct::Matrix Q_vh = ct::Matrix::Zero(nx, nx);
  Q_vh.diagonal().tail(nu).setConstant(14.0);
  cost.AddStageTerm(ct::CostTerm::Quadratic(Q_vh, ct::Matrix::Zero(nu, nu)),
                    ct::TimeActivation::RBFGauss({t_handover}, 0.08, 1.0));

  // 2. Mode 0 guidance: left lifts from pickup while right pre-positions.
  cost.AddStageTerm(
      pin_left.CreateTaskSpacePositionCost(
          "left_rubber_hand", ct::Matrix::Identity(3, 3) * 180.0, p_pickup),
      ct::TimeActivation::Single(0.0, 0.25, 1.0));
  cost.AddStageTerm(
      pin_left.CreateTaskSpacePositionCost(
          "right_rubber_hand", ct::Matrix::Identity(3, 3) * 35.0, p_right_wait),
      ct::TimeActivation::Single(0.0, 0.35, 1.0));

  // Soft chest-front bias around handover so arms meet cleanly in front.
  cost.AddStageTerm(pin_left.CreateTaskSpacePositionCost(
                        "left_rubber_hand", ct::Matrix::Identity(3, 3) * 45.0,
                        Eigen::Vector3d(0.28, 0.04, 0.26)),
                    ct::TimeActivation::RBFGauss({t_handover}, 0.25, 1.0));

  // 3. Mode 1 goal: right hand hoists transferred payload to high right shelf,
  //    while left hand retracts smoothly out of the way.
  const ct::Matrix Q_place = ct::Matrix::Identity(3, 3) * 420.0;
  cost.AddStageTerm(pin_right.CreateTaskSpacePositionCost(
                        "right_rubber_hand", Q_place, p_dropoff, Q_place * 3.0),
                    ct::TimeActivation::Barrier(1.85, 2.55, 12.0, 1.0));
  cost.AddTerminalTerm(pin_right.CreateTaskSpacePositionCost(
      "right_rubber_hand", Q_place, p_dropoff, Q_place * 3.0));

  cost.AddStageTerm(pin_left.CreateTaskSpacePositionCost(
                        "left_rubber_hand", ct::Matrix::Identity(3, 3) * 90.0,
                        p_left_retract, ct::Matrix::Identity(3, 3) * 180.0),
                    ct::TimeActivation::Barrier(1.85, 2.55, 12.0, 1.0));
  cost.AddTerminalTerm(pin_left.CreateTaskSpacePositionCost(
      "left_rubber_hand", ct::Matrix::Identity(3, 3) * 90.0, p_left_retract,
      ct::Matrix::Identity(3, 3) * 180.0));

  // 4. Joint/velocity/torque regularization across the 15-DOF upper body.
  ct::Matrix Q_reg = ct::Matrix::Zero(nx, nx);
  Q_reg.diagonal().head(nu).setConstant(0.25);
  Q_reg.diagonal()(0) =
      0.05;  // allow natural waist turn left -> center -> right
  Q_reg.diagonal().tail(nu).setConstant(0.15);
  const ct::Matrix R_reg = ct::Matrix::Identity(nu, nu) * 4e-3;
  const ct::CostTerm reg = ct::CostTerm::Quadratic(Q_reg, R_reg, x_rest);
  cost.AddStageTerm(reg);
  cost.AddTerminalTerm(reg);

  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.max_iterations = 60;
  opts.num_threads = 4;
  opts.lm_init = 1e-2;
  opts.qp_backend = ct::LQOCSolver::Backend::kHpipm;

  ct::GNMS gnms(dyn, cost, N, dt, opts);
  gnms.SetInputBounds(-pin_left.EffortLimits(), pin_left.EffortLimits());
  ct::StateFeedbackPolicy pol(nx, nu, N);

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = gnms.Solve(x0, pol);
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();

  const auto& xt = gnms.x_trajectory();
  const auto& ut = gnms.u_trajectory();
  const int k_h = static_cast<int>(std::llround(t_handover / dt));
  const ct::Vector pl_h = pin_left.FramePosition(xt[k_h].head(nu), l_id);
  const ct::Vector pr_h = pin_left.FramePosition(xt[k_h].head(nu), r_id);
  const double handover_gap = (pl_h - pr_h - d_grasp).norm();
  const ct::Vector pr_f = pin_right.FramePosition(xt.back().head(nu), r_id);
  const double dropoff_err = (pr_f - p_dropoff).norm();

  if (!csv_path.empty()) {
    std::ofstream csv(csv_path);
    csv << "t,mode,lx,ly,lz,rx,ry,rz";
    for (int i = 0; i < nu; ++i) csv << ",q" << i;
    for (int i = 0; i < nu; ++i) csv << ",u" << i;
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
      const int mode = schedule.ModeAt(t);
      const ct::Vector pl = pin_left.FramePosition(xt[k].head(nu), l_id);
      const ct::Vector pr = pin_left.FramePosition(xt[k].head(nu), r_id);
      const ct::Vector uk = (k < N) ? ut[k] : ut[N - 1];
      csv << std::setprecision(7) << t << "," << mode << "," << pl(0) << ","
          << pl(1) << "," << pl(2) << "," << pr(0) << "," << pr(1) << ","
          << pr(2);
      for (int i = 0; i < nu; ++i) csv << "," << xt[k](i);
      for (int i = 0; i < nu; ++i) csv << "," << uk(i);
      for (const auto& fn : g1_vis_frames) {
        const ct::Vector pf =
            pin_left.FramePosition(xt[k].head(nu), pin_left.FrameId(fn));
        csv << "," << pf(0) << "," << pf(1) << "," << pf(2);
      }
      csv << "\n";
    }
  }

  std::cout << "[04_dual_arm_bimanual] converged=" << res.converged
            << ", iters=" << res.iterations << ", time=" << ms
            << " ms, handover_gap=" << handover_gap
            << " m, dropoff_err=" << dropoff_err
            << " m, defect=" << res.final_defect_l1 << "\n";
  return (res.converged && handover_gap < 0.05 && dropoff_err < 0.05) ? 0 : 1;
}
