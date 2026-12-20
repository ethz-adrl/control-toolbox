#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ct/cost.hpp"
#include "ct/dynamics.hpp"
#include "ct/types.hpp"

namespace ct {

/// Built-in smooth analytical terrain profiles for multi-foot contact models.
enum class TerrainKind : std::uint8_t {
  kFlat = 0,
  kCanyon = 1,
  kStairs = 2,
  kCustom = 3,
};

/// Result of querying ground elevation and surface slopes at horizontal (x, y).
struct TerrainSample {
  double height = 0.0;
  double slope_x = 0.0;  // dz / dx
  double slope_y = 0.0;  // dz / dy
};

using TerrainFn = std::function<TerrainSample(double x, double y)>;

/// Smooth penalty-based multi-foot contact and terrain parameters for
/// differentiable legged rigid-body trajectory optimization.
struct ContactParams {
  double k = 5000.0;        // Normal spring stiffness [N/m or scaled exp]
  double d_xy = 350.0;      // Tangential damping coefficient [N*s/m]
  double d_z = 150.0;       // Normal damping coefficient [N*s/m]
  double alpha = 32.0;      // Sigmoid activation sharpness [1/m]
  double alpha_n = 32.0;    // Normal exponential penetration sharpness [1/m]
  double z_offset = -0.02;  // Equilibrium contact penetration offset [m]

  TerrainKind terrain = TerrainKind::kFlat;

  // Canyon geometry along world +x: smooth depression in [canyon_x0,
  // canyon_x1].
  double canyon_x0 = 0.95;
  double canyon_x1 = 2.05;
  double canyon_depth = 1.5;
  double canyon_edge_k = 40.0;

  // Staircase geometry along world +x.
  int stair_count = 4;
  double stair_x0 = 0.70;
  double stair_run = 0.45;
  double stair_rise = 0.11;
  double stair_edge_k = 35.0;

  // Optional custom terrain profile (used when terrain ==
  // TerrainKind::kCustom).
  TerrainFn custom_terrain;

  /// Adjusts `z_offset` so `num_feet` equal contacts support `total_mass` at
  /// height `z_eq` with zero vertical acceleration under gravity.
  void MatchEquilibriumHeight(double total_mass, int num_feet = 4,
                              double z_eq = 0.0);

  /// Evaluates terrain height and slopes (dz/dx, dz/dy) at (x, y).
  [[nodiscard]] TerrainSample SampleTerrain(double x, double y) const;
};

/// Fast rigid-body dynamics & kinematics wrapper backed by Pinocchio v3 (ABA +
/// analytical ABA derivatives + smooth point-foot contact derivatives).
///
/// State convention x = [q (nq), v (nv)]:
/// - Fixed-base robots: q in R^{nj}, v = q_dot in R^{nj}, nu = nv.
/// - Floating-base robots (Pinocchio JointModelFreeFlyer):
///     q = [px, py, pz, qx, qy, qz, qw, q_joints...] (quaternion in xyzw
///     order), v = [v_body_x, v_body_y, v_body_z, w_body_x, w_body_y, w_body_z,
///          q_dot_joints...],
///     nu = nv - 6 (unactuated 6-DOF base).
///
/// Copying PinocchioDynamics shares the immutable model and allocates an
/// independent scratch Data workspace per copy (safe for multithreaded GNMS),
/// with zero heap allocations during Evaluate() and Linearize().
class PinocchioDynamics {
 public:
  PinocchioDynamics() = default;
  ~PinocchioDynamics();
  PinocchioDynamics(const PinocchioDynamics& other);
  PinocchioDynamics& operator=(const PinocchioDynamics& other);
  PinocchioDynamics(PinocchioDynamics&& other) noexcept;
  PinocchioDynamics& operator=(PinocchioDynamics&& other) noexcept;

  [[nodiscard]] static PinocchioDynamics FromUrdf(
      const std::string& urdf_path, bool floating_base = false,
      const ContactParams& contact = {},
      const std::vector<std::string>& contact_frames = {});

  [[nodiscard]] static PinocchioDynamics FromUrdfString(
      const std::string& urdf_xml, bool floating_base = false,
      const ContactParams& contact = {},
      const std::vector<std::string>& contact_frames = {});

  [[nodiscard]] static PinocchioDynamics FromMjcf(
      const std::string& mjcf_path, bool floating_base = false,
      const ContactParams& contact = {},
      const std::vector<std::string>& contact_frames = {});

  [[nodiscard]] int nq() const { return nq_; }
  [[nodiscard]] int nv() const { return nv_; }
  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] bool is_floating_base() const { return floating_base_; }
  [[nodiscard]] double total_mass() const { return total_mass_; }
  [[nodiscard]] const std::vector<std::string>& joint_names() const {
    return joint_names_;
  }
  [[nodiscard]] const std::vector<std::string>& contact_frames() const {
    return contact_frame_names_;
  }

  [[nodiscard]] Vector NeutralConfiguration() const;
  [[nodiscard]] Vector NeutralState() const;
  [[nodiscard]] Vector LowerPositionLimits() const;
  [[nodiscard]] Vector UpperPositionLimits() const;
  [[nodiscard]] Vector VelocityLimits() const;
  [[nodiscard]] Vector EffortLimits() const;

  void set_contact_params(const ContactParams& params) { contact_ = params; }
  [[nodiscard]] const ContactParams& contact_params() const { return contact_; }
  void set_joint_damping(double damping) { joint_damping_ = damping; }
  [[nodiscard]] double joint_damping() const { return joint_damping_; }
  void set_quat_stabilization(double gain) { quat_stab_gain_ = gain; }
  [[nodiscard]] double quat_stabilization() const { return quat_stab_gain_; }

  /// Returns frame index or throws if `frame_name` does not exist.
  [[nodiscard]] int FrameId(const std::string& frame_name) const;

  /// Evaluates world placement (p in R^3, R in SO(3)) for configuration `q`.
  void FramePose(const ConstVectorRef& q, int frame_id, VectorRef p,
                 MatrixRef R) const;
  [[nodiscard]] Vector FramePosition(const ConstVectorRef& q,
                                     int frame_id) const;

  /// Generalized gravity torques g(q) projected onto actuated controls (nu).
  [[nodiscard]] Vector GravityTorque(const ConstVectorRef& q) const;

  /// Evaluates world-aligned geometric Jacobian wrt full state x = [q, v]
  /// (3 x nx matrices: spatial velocity cols over q-part mapped via T(q),
  /// zeros over v-part). Suitable for CostTerm::TaskSpacePosition / Pose.
  void StateFramePoseAndJacobian(const ConstVectorRef& x, int frame_id,
                                 VectorRef p, MatrixRef R, MatrixRef J_pos,
                                 MatrixRef J_rot) const;

  /// Computes world-frame contact force at a foot frame for diagnostics.
  [[nodiscard]] Vector ComputeContactForce(const ConstVectorRef& p_world,
                                           const ConstVectorRef& v_world) const;

  /// Convenience CostTerm factories for operational frames in Pinocchio models.
  /// Returned CostTerms carry independent Pinocchio workspaces so multithreaded
  /// GNMS evaluations never contend.
  [[nodiscard]] CostTerm CreateTaskSpacePositionCost(
      const std::string& frame_name, const ConstMatrixRef& Q_pos,
      const ConstVectorRef& p_ref = Vector(),
      const ConstMatrixRef& Qf_pos = Matrix()) const;

  [[nodiscard]] CostTerm CreateTaskSpacePositionTimeVaryingCost(
      const std::string& frame_name, const ConstMatrixRef& Q_pos,
      CostTerm::TaskPosRefFn ref_fn,
      const ConstMatrixRef& Qf_pos = Matrix()) const;

  [[nodiscard]] CostTerm CreateTaskSpacePoseCost(
      const std::string& frame_name, const ConstMatrixRef& Q_pos,
      const ConstMatrixRef& Q_rot, const ConstVectorRef& p_ref = Vector(),
      const ConstMatrixRef& R_ref = Matrix(),
      const ConstMatrixRef& Qf_pos = Matrix(),
      const ConstMatrixRef& Qf_rot = Matrix()) const;

  [[nodiscard]] CostTerm CreateTaskSpacePoseTimeVaryingCost(
      const std::string& frame_name, const ConstMatrixRef& Q_pos,
      const ConstMatrixRef& Q_rot, CostTerm::TaskPoseRefFn ref_fn,
      const ConstMatrixRef& Qf_pos = Matrix(),
      const ConstMatrixRef& Qf_rot = Matrix()) const;

  /// Builds a thread-safe Gauss-Newton gravity-compensated effort cost:
  ///   0.5 * (u - g(q))^T R (u - g(q))
  /// for any fixed-base or floating-base Pinocchio model.
  [[nodiscard]] CostTerm CreateGravityCompCost(
      const ConstMatrixRef& R, bool include_jacobian = true) const;

  /// Continuous forward dynamics x_dot = f(t, x, u). Zero runtime allocations.
  void Evaluate(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                VectorRef x_dot) const;

  /// Analytical continuous linearization A = df/dx (nx x nx), B = df/du (nx x
  /// nu) using pinocchio::computeABADerivatives + analytical free-flyer &
  /// contact chain rule. Zero runtime allocations.
  void Linearize(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                 MatrixRef A, MatrixRef B) const;

  /// Fused forward dynamics and analytical continuous linearization in a
  /// single ABA-derivatives pass (computeABADerivatives populates both ddq and
  /// its derivatives). Zero runtime allocations.
  void EvaluateAndLinearize(double t, const ConstVectorRef& x,
                            const ConstVectorRef& u, VectorRef x_dot,
                            MatrixRef A, MatrixRef B) const;

  /// Continuous ODE callback owning an independent copy of this model.
  [[nodiscard]] ContinuousOdeFn AsContinuousOde() const;

  /// Analytical continuous linearizer callback owning an independent copy.
  [[nodiscard]] LinearizeFn AsContinuousLinearizer() const;

  /// Fused ODE + analytical continuous linearizer callback owning an
  /// independent copy.
  [[nodiscard]] EvalAndLinearizeFn AsContinuousEvalAndLinearizer() const;

  /// Variational RK4 integrator preconfigured with ODE and analytical Jacobian.
  [[nodiscard]] RK4Integrator AsRK4Integrator() const;

  /// Variational Semi-Implicit Euler integrator preconfigured with ODE and
  /// analytical Jacobian.
  [[nodiscard]] SemiImplicitEulerIntegrator AsSemiImplicitEulerIntegrator()
      const;

  /// Discretized RK4 or Semi-Implicit Euler Dynamics wrapper with analytical
  /// variational state/input sensitivities.
  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(
      double dt, int substeps = 1, bool use_semi_implicit = false) const;

  struct Impl;

 private:
  explicit PinocchioDynamics(std::shared_ptr<Impl> impl);
  struct ModelHolder;
  static PinocchioDynamics FromLoadedModel(
      const std::shared_ptr<ModelHolder>& holder, bool floating_base,
      const ContactParams& contact,
      const std::vector<std::string>& contact_frames);

  void LinearizeImpl(const ConstVectorRef& x, const ConstVectorRef& u,
                     VectorRef* x_dot_out, MatrixRef A, MatrixRef B) const;

  std::shared_ptr<Impl> impl_;
  ContactParams contact_;
  double joint_damping_ = 0.0;
  double quat_stab_gain_ = 10.0;
  int nq_ = 0;
  int nv_ = 0;
  int nx_ = 0;
  int nu_ = 0;
  bool floating_base_ = false;
  double total_mass_ = 0.0;
  std::vector<std::string> joint_names_;
  std::vector<std::string> contact_frame_names_;
};

}  // namespace ct
