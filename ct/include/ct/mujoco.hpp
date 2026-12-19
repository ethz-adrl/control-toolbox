#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "ct/cost.hpp"
#include "ct/dynamics.hpp"
#include "ct/types.hpp"

struct mjModel_;
struct mjData_;
struct mjSpec_;
using mjModel = mjModel_;
using mjData = mjData_;
using mjSpec = mjSpec_;

namespace ct {

/// Active contact point and world-frame force extracted from mjData.
struct MuJoCoContactInfo {
  std::string geom1;
  std::string geom2;
  std::string body1;
  std::string body2;
  std::array<double, 3> pos{0.0, 0.0, 0.0};
  std::array<double, 3> force_world{0.0, 0.0, 0.0};
  double dist = 0.0;
};

/// Bridges a MuJoCo mjModel/mjData physics model into ct::DiscreteDynamics for
/// real-time iLQR, GNMS, MPC, and Kalman filtering.
/// State ordering is [qpos; qvel; act] (dimension nq + nv + na); controls are
/// ctrl (dimension nu). Uses native MuJoCo mjd_transitionFD when nq == nv and
/// substeps == 1, with automatic central FD fallback otherwise.
/// Thread-safe across worker threads (maintains a per-thread mjData workspace).
class MuJoCoDynamics {
 public:
  static MuJoCoDynamics FromXmlString(const std::string& xml);
  static MuJoCoDynamics FromXmlPath(const std::string& path);
  static MuJoCoDynamics FromSpec(mjSpec* spec);

  ~MuJoCoDynamics();
  MuJoCoDynamics(const MuJoCoDynamics& other);
  MuJoCoDynamics& operator=(const MuJoCoDynamics& other);
  MuJoCoDynamics(MuJoCoDynamics&&) noexcept;
  MuJoCoDynamics& operator=(MuJoCoDynamics&&) noexcept;

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int ndx() const { return ndx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] int nq() const { return nq_; }
  [[nodiscard]] int nv() const { return nv_; }
  [[nodiscard]] int na() const { return na_; }
  [[nodiscard]] double timestep() const { return timestep_; }
  [[nodiscard]] double TotalMass() const;
  [[nodiscard]] Vector Qpos0() const;

  void SetState(const ConstVectorRef& x, const ConstVectorRef& u);
  void GetState(VectorRef x) const;

  void Step(double t, const ConstVectorRef& x, const ConstVectorRef& u,
            VectorRef x_next, int substeps = 1);

  void Linearize(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                 MatrixRef A, MatrixRef B, double eps = 1e-6,
                 bool centered = true, int substeps = 1);

  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(int substeps = 1,
                                                    double eps = 1e-6);

  /// Returns MuJoCo body index or throws if `body_name` does not exist.
  [[nodiscard]] int BodyId(const std::string& body_name) const;

  /// Returns MuJoCo site index or throws if `site_name` does not exist.
  [[nodiscard]] int SiteId(const std::string& site_name) const;

  /// Evaluates world position (R^3) of `body_id` for configuration `q` (R^nq).
  [[nodiscard]] Vector BodyPosition(const ConstVectorRef& q, int body_id) const;

  /// Evaluates world pose (p in R^3, R in SO(3)) of `body_id` for `q`.
  void BodyPose(const ConstVectorRef& q, int body_id, VectorRef p,
                MatrixRef R) const;

  /// Evaluates world position (R^3) of `site_id` for configuration `q` (R^nq).
  [[nodiscard]] Vector SitePosition(const ConstVectorRef& q, int site_id) const;

  /// Evaluates analytical body position and Jacobian via mj_jacBody (supports
  /// hinge, slide, ball, and free joints).
  void BodyPositionAndJacobian(const ConstVectorRef& x, int body_id,
                               VectorRef p, MatrixRef J_pos) const;

  /// Evaluates analytical SE(3) body pose and world-aligned geometric Jacobian
  /// (supports hinge, slide, ball, and free joints).
  void BodyPoseAndJacobian(const ConstVectorRef& x, int body_id, VectorRef p,
                           MatrixRef R, MatrixRef J_pos,
                           MatrixRef J_rot) const;

  /// Evaluates analytical site position and Jacobian via mj_jacSite (supports
  /// hinge, slide, ball, and free joints).
  void SitePositionAndJacobian(const ConstVectorRef& x, int site_id,
                               VectorRef p, MatrixRef J_pos) const;

  /// Builds a Gauss-Newton task-space position CostTerm backed by mj_jacBody.
  [[nodiscard]] CostTerm CreateBodyPositionCost(
      const std::string& body_name, const ConstMatrixRef& Q_pos,
      const ConstVectorRef& p_ref,
      const ConstMatrixRef& Qf_pos = Matrix()) const;

  [[nodiscard]] CostTerm CreateBodyPositionTimeVaryingCost(
      const std::string& body_name, const ConstMatrixRef& Q_pos,
      CostTerm::TaskPosRefFn ref_fn,
      const ConstMatrixRef& Qf_pos = Matrix()) const;

  /// Builds a Gauss-Newton SE(3) task-space pose CostTerm backed by mj_jacBody.
  [[nodiscard]] CostTerm CreateBodyPoseCost(
      const std::string& body_name, const ConstMatrixRef& Q_pos,
      const ConstMatrixRef& Q_rot, const ConstVectorRef& p_ref = Vector(),
      const ConstMatrixRef& R_ref = Matrix(),
      const ConstMatrixRef& Qf_pos = Matrix(),
      const ConstMatrixRef& Qf_rot = Matrix()) const;

  [[nodiscard]] CostTerm CreateBodyPoseTimeVaryingCost(
      const std::string& body_name, const ConstMatrixRef& Q_pos,
      const ConstMatrixRef& Q_rot, CostTerm::TaskPoseRefFn ref_fn,
      const ConstMatrixRef& Qf_pos = Matrix(),
      const ConstMatrixRef& Qf_rot = Matrix()) const;

  /// Builds a Gauss-Newton task-space position CostTerm backed by mj_jacSite.
  [[nodiscard]] CostTerm CreateSitePositionCost(
      const std::string& site_name, const ConstMatrixRef& Q_pos,
      const ConstVectorRef& p_ref,
      const ConstMatrixRef& Qf_pos = Matrix()) const;

  [[nodiscard]] CostTerm CreateSitePositionTimeVaryingCost(
      const std::string& site_name, const ConstMatrixRef& Q_pos,
      CostTerm::TaskPosRefFn ref_fn,
      const ConstMatrixRef& Qf_pos = Matrix()) const;

  /// Returns MuJoCo passive/gravity bias forces (qfrc_bias in R^nv) at `q`.
  [[nodiscard]] Vector GravityBias(const ConstVectorRef& q) const;

  /// Returns actuator moment matrix (nu x nv) at `q` satisfying tau = M_act^T u.
  [[nodiscard]] Matrix ActuatorMomentMatrix(const ConstVectorRef& q) const;

  /// Returns actuator control bounds (nu x 2: [lb, ub], +/-inf if unlimited).
  [[nodiscard]] Matrix ActuatorCtrlRanges() const;

  /// Returns generalized position bounds (R^nq, +/-inf if unlimited).
  [[nodiscard]] Vector LowerPositionLimits() const;
  [[nodiscard]] Vector UpperPositionLimits() const;

  /// Evaluates world positions (nbody x 3) of all bodies for configuration `q`.
  [[nodiscard]] Matrix BodyPositions(const ConstVectorRef& q) const;

  [[nodiscard]] std::vector<std::string> BodyNames() const;
  [[nodiscard]] std::vector<std::string> SiteNames() const;
  [[nodiscard]] std::vector<std::string> JointNames() const;
  [[nodiscard]] std::vector<std::string> ActuatorNames() const;

  /// Number of active contacts in this thread's mjData after Step().
  [[nodiscard]] int ContactCount() const;

  /// Per-contact geometry, position, and world force vector after Step().
  [[nodiscard]] std::vector<MuJoCoContactInfo> ContactDetails() const;

  /// True if `geom_a` and `geom_b` are in contact in this thread's mjData.
  [[nodiscard]] bool HasGeomContact(const std::string& geom_a,
                                    const std::string& geom_b) const;

  /// True if `geom_name` has any active contact in this thread's mjData.
  [[nodiscard]] bool HasAnyGeomContact(const std::string& geom_name) const;

  [[nodiscard]] const mjModel* model() const;
  mjData* data();
  [[nodiscard]] const mjData* data() const;

 private:
  struct Impl;
  MuJoCoDynamics() = default;
  explicit MuJoCoDynamics(std::shared_ptr<Impl> impl);

  std::shared_ptr<Impl> impl_;
  int nq_ = 0;
  int nv_ = 0;
  int na_ = 0;
  int nx_ = 0;
  int ndx_ = 0;
  int nu_ = 0;
  double timestep_ = 0.0;
};

}  // namespace ct
