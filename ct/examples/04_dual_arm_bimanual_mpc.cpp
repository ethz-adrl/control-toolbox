/// @file 04_dual_arm_bimanual_mpc.cpp
/// @brief Zero-to-MPC 04: Switched-system 15-DOF Unitree G1 bimanual payload
///        handover (Mode 0: left carry -> Mode 1: right carry) via GNMS.
///
/// Model:     ct::models::UrdfPath("humanoid_dual_arm") via FromSwitched
///            (nx=30, nu=15: waist_yaw + 7 left arm + 7 right arm)
/// Physics:   PinocchioDynamics::FromUrdfString attaches a 2.0 kg payload link
///            to left_rubber_hand (t < t_handover) and right_rubber_hand (t >=
///            t_handover), so ABA + computeABADerivatives capture true load
///            transfer without closed-chain KKT approximation.
/// Rendezvous: TimeActivation::RBFGauss on relative hand offset p_L - p_R lets
///             GNMS discover the optimal 3D handover spot automatically.
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_04_dual_arm_mpc
///   ./build/ct/ct_ex_04_dual_arm_mpc [--csv handover.csv]
///
/// Key knobs to modify: `Config::payload_mass_kg`, `Config::t_handover`,
/// `Config::q_meet`, and `Config::q_place`.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "ct/ct.hpp"
#include "ct/models/assets.hpp"
#include "ct/pinocchio.hpp"

namespace {

struct Config {
  double dt = 0.025;
  int horizon = 100;             // 2.50 s horizon
  double t_handover = 1.25;      // discrete payload transfer time (s)
  double payload_mass_kg = 2.0;  // rigid parcel mass attached to active hand
  double joint_damping = 0.30;
  double q_meet = 1400.0;  // relative hand alignment weight at handover
  double q_place = 420.0;  // terminal right-hand shelf placement weight
  int max_iterations = 60;
  int num_threads = 4;
};

std::string LoadTextFile(const std::string& path) {
  std::ifstream ifs(path);
  if (!ifs) {
    throw std::runtime_error("Failed to open URDF: " + path);
  }
  std::ostringstream ss;
  ss << ifs.rdbuf();
  return ss.str();
}

// Appends a rigid payload link onto `hand_link` in URDF XML so Pinocchio
// analytical ABA derivatives model gravitational & inertial load transfer.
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

void WriteHandoverCsv(const std::string& path, double dt,
                      const ct::PhaseSequence& schedule,
                      const ct::PinocchioDynamics& pin,
                      const std::vector<ct::Vector>& xt,
                      const std::vector<ct::Vector>& ut) {
  const int nu = pin.nu();
  const int N = static_cast<int>(ut.size());
  const int l_id = pin.FrameId("left_rubber_hand");
  const int r_id = pin.FrameId("right_rubber_hand");
  const std::vector<std::string> vis_frames = {
      "pelvis",           "torso_link",
      "head_link",        "left_shoulder_pitch_link",
      "left_elbow_link",  "left_wrist_roll_link",
      "left_rubber_hand", "right_shoulder_pitch_link",
      "right_elbow_link", "right_wrist_roll_link",
      "right_rubber_hand"};

  std::ofstream csv(path);
  if (!csv.is_open()) {
    throw std::runtime_error("Failed to open CSV output: " + path);
  }
  csv << "t,mode,lx,ly,lz,rx,ry,rz";
  for (int i = 0; i < nu; ++i) csv << ",q" << i;
  for (int i = 0; i < nu; ++i) csv << ",u" << i;
  for (const auto& fn : vis_frames) {
    csv << "," << fn << "_x," << fn << "_y," << fn << "_z";
  }
  csv << "\n";

  const auto n_sz = static_cast<std::size_t>(N);
  for (std::size_t k = 0; k <= n_sz; ++k) {
    const double t = static_cast<double>(k) * dt;
    const ct::Vector pl = pin.FramePosition(xt[k].head(nu), l_id);
    const ct::Vector pr = pin.FramePosition(xt[k].head(nu), r_id);
    const ct::Vector& uk = (k < n_sz) ? ut[k] : ut[n_sz - 1];
    csv << std::setprecision(7) << t << "," << schedule.ModeAt(t) << ","
        << pl(0) << "," << pl(1) << "," << pl(2) << "," << pr(0) << "," << pr(1)
        << "," << pr(2);
    for (int i = 0; i < nu; ++i) csv << "," << xt[k](i);
    for (int i = 0; i < nu; ++i) csv << "," << uk(i);
    for (const auto& fn : vis_frames) {
      const ct::Vector pf = pin.FramePosition(xt[k].head(nu), pin.FrameId(fn));
      csv << "," << pf(0) << "," << pf(1) << "," << pf(2);
    }
    csv << "\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string csv_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: ct_ex_04_dual_arm_mpc [--csv path.csv] [--help]\n";
      return 0;
    }
    if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    }
  }

  const Config cfg;

  // 1. Switched Payload Dynamics (Mode 0: left carry -> Mode 1: right carry)
  const std::string base_urdf =
      LoadTextFile(ct::models::UrdfPath("humanoid_dual_arm"));
  ct::PinocchioDynamics pin_left = ct::PinocchioDynamics::FromUrdfString(
      AttachPayloadToHand(base_urdf, "left_rubber_hand", cfg.payload_mass_kg),
      false);
  ct::PinocchioDynamics pin_right = ct::PinocchioDynamics::FromUrdfString(
      AttachPayloadToHand(base_urdf, "right_rubber_hand", cfg.payload_mass_kg),
      false);
  pin_left.set_joint_damping(cfg.joint_damping);
  pin_right.set_joint_damping(cfg.joint_damping);

  const int nx = pin_left.nx();
  const int nu = pin_left.nu();

  ct::PhaseSequence schedule(0);
  schedule.AddSwitch(cfg.t_handover, 1);
  const ct::DiscreteDynamics dyn = ct::DiscreteDynamics::FromSwitched(
      nx, nu,
      {pin_left.AsDiscreteDynamics(cfg.dt, 1, true),
       pin_right.AsDiscreteDynamics(cfg.dt, 1, true)},
      schedule);

  // Initial posture: torso yawed left (+0.48 rad), left hand holding payload,
  // right arm relaxed at right side.
  ct::Vector x0 = ct::Vector::Zero(nx);
  x0(0) = 0.48;   // waist_yaw_joint
  x0(1) = 0.25;   // left_shoulder_pitch_joint
  x0(2) = 0.65;   // left_shoulder_roll_joint
  x0(4) = 0.25;   // left_elbow_joint
  x0(8) = 0.30;   // right_shoulder_pitch_joint
  x0(9) = -0.25;  // right_shoulder_roll_joint
  x0(11) = 0.35;  // right_elbow_joint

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
  const Eigen::Vector3d d_grasp(0.0, 0.07, 0.0);

  // 2. Composite Time-Varying Cost: Handover Rendezvous + Shelf Placement
  ct::CostModel cost = ct::CostModel::Composite(nx, nu);

  // Relative hand alignment p_L(q) - p_R(q) -> d_grasp around t = t_handover;
  // GNMS automatically selects the 3D meeting spot.
  const ct::Matrix Q_meet = ct::Matrix::Identity(3, 3) * cfg.q_meet;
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
      ct::TimeActivation::RBFGauss({cfg.t_handover}, 0.09, 1.0));

  ct::Matrix Q_vh = ct::Matrix::Zero(nx, nx);
  Q_vh.diagonal().tail(nu).setConstant(14.0);
  cost.AddStageTerm(ct::CostTerm::Quadratic(Q_vh, ct::Matrix::Zero(nu, nu)),
                    ct::TimeActivation::RBFGauss({cfg.t_handover}, 0.08, 1.0));

  // Mode 0 guidance: hold early pickup pose, wait on right, meet in front.
  cost.AddStageTerm(
      pin_left.CreateTaskSpacePositionCost(
          "left_rubber_hand", ct::Matrix::Identity(3, 3) * 180.0, p_pickup),
      ct::TimeActivation::Single(0.0, 0.25, 1.0));
  cost.AddStageTerm(
      pin_left.CreateTaskSpacePositionCost(
          "right_rubber_hand", ct::Matrix::Identity(3, 3) * 35.0, p_right_wait),
      ct::TimeActivation::Single(0.0, 0.35, 1.0));
  cost.AddStageTerm(pin_left.CreateTaskSpacePositionCost(
                        "left_rubber_hand", ct::Matrix::Identity(3, 3) * 45.0,
                        Eigen::Vector3d(0.28, 0.04, 0.26)),
                    ct::TimeActivation::RBFGauss({cfg.t_handover}, 0.25, 1.0));

  // Mode 1 goal: right hand hoists payload to shelf while left arm retracts.
  const ct::Matrix Q_place = ct::Matrix::Identity(3, 3) * cfg.q_place;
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

  ct::Matrix Q_reg = ct::Matrix::Zero(nx, nx);
  Q_reg.diagonal().head(nu).setConstant(0.25);
  Q_reg.diagonal()(0) = 0.05;
  Q_reg.diagonal().tail(nu).setConstant(0.15);
  const ct::CostTerm reg = ct::CostTerm::Quadratic(
      Q_reg, ct::Matrix::Identity(nu, nu) * 4e-3, x_rest);
  cost.AddStageTerm(reg);
  cost.AddTerminalTerm(reg);

  // 3. Multi-Threaded GNMS Solver Setup with URDF Effort Limits
  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.max_iterations = cfg.max_iterations;
  opts.num_threads = cfg.num_threads;
  opts.lm_init = 1e-2;
  opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                        ? ct::LQOCSolver::Backend::kHpipm
                        : ct::LQOCSolver::Backend::kAuto;

  ct::GNMS gnms(dyn, cost, cfg.horizon, cfg.dt, opts);
  gnms.SetInputBounds(-pin_left.EffortLimits(), pin_left.EffortLimits());
  ct::StateFeedbackPolicy pol(nx, nu, cfg.horizon);

  // 4. Solve Trajectory Optimization
  const auto t0 = std::chrono::steady_clock::now();
  const auto res = gnms.Solve(x0, pol);
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();

  // 5. Diagnostics & Optional CSV Export
  const auto& xt = gnms.x_trajectory();
  const auto k_h =
      static_cast<std::size_t>(std::llround(cfg.t_handover / cfg.dt));
  const double handover_gap =
      (pin_left.FramePosition(xt[k_h].head(nu), l_id) -
       pin_left.FramePosition(xt[k_h].head(nu), r_id) - d_grasp)
          .norm();
  const double dropoff_err =
      (pin_right.FramePosition(xt.back().head(nu), r_id) - p_dropoff).norm();

  if (!csv_path.empty()) {
    WriteHandoverCsv(csv_path, cfg.dt, schedule, pin_left, xt,
                     gnms.u_trajectory());
  }

  std::cout << "[04_dual_arm_bimanual] converged=" << res.converged
            << ", iters=" << res.iterations << ", time=" << ms
            << " ms, handover_gap=" << handover_gap
            << " m, dropoff_err=" << dropoff_err
            << " m, defect=" << res.final_defect_l1 << "\n";
  return (res.converged && handover_gap < 0.05 && dropoff_err < 0.05) ? 0 : 1;
}
