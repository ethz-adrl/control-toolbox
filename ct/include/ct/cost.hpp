#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include "ct/types.hpp"

namespace ct {

/// Scalar time-modulation activation schedule w(t) applied to a CostTerm.
/// Supports constant, single-window, smooth barrier-window, linear ramp,
/// periodic duty-cycle, Gaussian RBF basis, and custom scalar functions.
/// Zero heap allocations in Eval().
class TimeActivation {
 public:
  enum class Kind : std::uint8_t {
    kConstant = 0,
    kSingle = 1,
    kBarrier = 2,
    kLinear = 3,
    kPeriodic = 4,
    kRBFGauss = 5,
    kCustom = 6,
  };

  using CustomFn = std::function<double(double t)>;

  TimeActivation() = default;

  [[nodiscard]] static TimeActivation Constant(double weight = 1.0);

  /// Active (returns `weight`) on closed interval [t_start, t_end], else 0.
  [[nodiscard]] static TimeActivation Single(double t_start, double t_end,
                                             double weight = 1.0);

  /// Smooth double-sigmoid window over [t_start, t_end]:
  ///   weight * sigma(k * (t - t_start)) * sigma(k * (t_end - t)).
  [[nodiscard]] static TimeActivation Barrier(double t_start, double t_end,
                                              double steepness = 50.0,
                                              double weight = 1.0);

  /// Linear ramp from v_start at t_start to v_end at t_end (optionally
  /// clamped outside [t_start, t_end]).
  [[nodiscard]] static TimeActivation Linear(double t_start, double t_end,
                                             double v_start = 0.0,
                                             double v_end = 1.0,
                                             bool clamp = true);

  /// Periodic activation with period > 0 and active duty fraction in [0, 1].
  [[nodiscard]] static TimeActivation Periodic(double period, double duty = 0.5,
                                               double phase = 0.0,
                                               double active_weight = 1.0,
                                               double inactive_weight = 0.0);

  /// Sum of Gaussian radial basis functions sum_i w_i * exp(-(t-c_i)^2 /
  /// (2*sigma^2)).
  [[nodiscard]] static TimeActivation RBFGauss(
      std::vector<double> centers, double width, double amplitude = 1.0,
      std::vector<double> weights = {});

  [[nodiscard]] static TimeActivation Custom(CustomFn fn);

  [[nodiscard]] double Eval(double t) const;
  [[nodiscard]] Kind kind() const { return kind_; }

 private:
  Kind kind_ = Kind::kConstant;
  double p1_ = 1.0;
  double p2_ = 0.0;
  double p3_ = 0.0;
  double p4_ = 0.0;
  bool clamp_ = true;
  std::vector<double> centers_;
  std::vector<double> weights_;
  CustomFn custom_fn_;
};

/// Modular cost building block for composite, time-varying CostModel
/// objectives. Every built-in term supports exact analytic quadraticization
/// and zero runtime heap allocations.
class CostTerm {
 public:
  enum class Kind : std::uint8_t {
    kQuadratic = 0,
    kQuadraticTimeVarying = 1,
    kSmoothAbs = 2,
    kStateBarrier = 3,
    kMixed = 4,
    kLinear = 5,
    kCustom = 6,
    kControlBarrier = 7,
    kTaskSpacePose = 8,
    kFeedforwardControl = 9,
  };

  using TimeRefFn =
      std::function<void(double t, VectorRef x_ref, VectorRef u_ref)>;
  using StageCostFn = std::function<double(double t, const ConstVectorRef& x,
                                           const ConstVectorRef& u)>;
  using TerminalCostFn =
      std::function<double(double t, const ConstVectorRef& x)>;
  using StageQuadFn = std::function<void(
      double t, const ConstVectorRef& x, const ConstVectorRef& u, MatrixRef Q,
      MatrixRef R, MatrixRef P, VectorRef q, VectorRef r)>;
  using TerminalQuadFn = std::function<void(double t, const ConstVectorRef& x,
                                            MatrixRef Qf, VectorRef qf)>;
  /// Analytical task-space position + Jacobian callback: p(x) in R^3, J_pos in
  /// R^{3 x nx}.
  using TaskPosJacFn = std::function<void(const ConstVectorRef& x, VectorRef p,
                                          MatrixRef J_pos)>;
  /// Analytical SE(3) pose + world-aligned geometric Jacobian callback:
  /// p(x) in R^3, R(x) in SO(3), J_pos in R^{3 x nx}, J_rot in R^{3 x nx}
  /// (where spatial angular velocity satisfies omega_world = J_rot * x_dot).
  using TaskPoseJacFn =
      std::function<void(const ConstVectorRef& x, VectorRef p, MatrixRef R,
                         MatrixRef J_pos, MatrixRef J_rot)>;
  using TaskPosRefFn = std::function<void(double t, VectorRef p_ref)>;
  using TaskPoseRefFn =
      std::function<void(double t, VectorRef p_ref, MatrixRef R_ref)>;
  /// Analytical state-dependent feedforward control + state Jacobian callback:
  /// u_ff(t, x) in R^{nu}, J_uff_x = d(u_ff)/dx in R^{nu x nx}.
  using FeedforwardCtrlFn = std::function<void(
      double t, const ConstVectorRef& x, VectorRef u_ff, MatrixRef J_uff_x)>;

  CostTerm() = default;

  [[nodiscard]] static CostTerm Quadratic(
      const ConstMatrixRef& Q, const ConstMatrixRef& R,
      const ConstVectorRef& x_ref = Vector(),
      const ConstVectorRef& u_ref = Vector(),
      const ConstMatrixRef& P = Matrix(), const ConstMatrixRef& Qf = Matrix());

  [[nodiscard]] static CostTerm QuadraticTimeVarying(
      const ConstMatrixRef& Q, const ConstMatrixRef& R, TimeRefFn ref_fn,
      const ConstMatrixRef& Qf = Matrix(), const ConstMatrixRef& P = Matrix());

  /// Pseudo-Huber smooth L1 tracking cost:
  ///   sum_i w_i * (sqrt((z_i - z_ref_i)^2 + alpha^2) - alpha).
  [[nodiscard]] static CostTerm SmoothAbs(
      const ConstVectorRef& weights_x,
      const ConstVectorRef& weights_u = Vector(),
      const ConstVectorRef& x_ref = Vector(),
      const ConstVectorRef& u_ref = Vector(), double alpha = 1e-2);

  /// C^infty smooth softplus-squared state barrier near [lb + margin, ub -
  /// margin]. Non-finite entries in lb/ub indicate unbounded components.
  [[nodiscard]] static CostTerm StateBarrier(const ConstVectorRef& lb,
                                             const ConstVectorRef& ub,
                                             double weight = 1.0,
                                             double margin = 0.05,
                                             double softness = 0.02);

  /// C^infty smooth softplus-squared control barrier near [lb + margin, ub -
  /// margin]. Non-finite entries in lb/ub indicate unbounded components.
  [[nodiscard]] static CostTerm ControlBarrier(const ConstVectorRef& lb,
                                               const ConstVectorRef& ub,
                                               double weight = 1.0,
                                               double margin = 0.05,
                                               double softness = 0.02);

  /// Pure bilinear state-control cross term (u - u_ref)^T M_xu (x - x_ref).
  [[nodiscard]] static CostTerm Mixed(const ConstMatrixRef& M_xu,
                                      const ConstVectorRef& x_ref = Vector(),
                                      const ConstVectorRef& u_ref = Vector());

  /// Linear cost c_x^T x + c_u^T u.
  [[nodiscard]] static CostTerm Linear(const ConstVectorRef& c_x,
                                       const ConstVectorRef& c_u = Vector());

  [[nodiscard]] static CostTerm Custom(
      int nx, int nu, StageCostFn stage_fn,
      TerminalCostFn terminal_fn = nullptr, StageQuadFn stage_quad_fn = nullptr,
      TerminalQuadFn terminal_quad_fn = nullptr, double fd_eps = 1e-6);

  /// Gauss-Newton task-space 3D position tracking cost:
  ///   0.5 * (p(x) - p_ref)^T Q_pos (p(x) - p_ref)
  /// with optional terminal weight Qf_pos (3x3). Zero runtime allocations.
  [[nodiscard]] static CostTerm TaskSpacePosition(
      int nx, int nu, TaskPosJacFn pos_fn, const ConstMatrixRef& Q_pos,
      const ConstVectorRef& p_ref = Vector(),
      const ConstMatrixRef& Qf_pos = Matrix());

  [[nodiscard]] static CostTerm TaskSpacePositionTimeVarying(
      int nx, int nu, TaskPosJacFn pos_fn, const ConstMatrixRef& Q_pos,
      TaskPosRefFn ref_fn, const ConstMatrixRef& Qf_pos = Matrix());

  /// Gauss-Newton 6-DOF SE(3) pose tracking cost:
  ///   0.5 * e_pos^T Q_pos e_pos + 0.5 * e_rot^T Q_rot e_rot,
  /// where e_pos = p(x) - p_ref and e_rot = Log_SO3(R(x) * R_ref^T).
  /// Uses the exact SO(3) left inverse Jacobian J_l^{-1}(e_rot) * J_rot so
  /// gradients are exact for arbitrarily large 3D rotation errors and the
  /// Gauss-Newton Hessian is guaranteed positive semidefinite.
  [[nodiscard]] static CostTerm TaskSpacePose(
      int nx, int nu, TaskPoseJacFn pose_fn, const ConstMatrixRef& Q_pos,
      const ConstMatrixRef& Q_rot, const ConstVectorRef& p_ref = Vector(),
      const ConstMatrixRef& R_ref = Matrix(),
      const ConstMatrixRef& Qf_pos = Matrix(),
      const ConstMatrixRef& Qf_rot = Matrix());

  [[nodiscard]] static CostTerm TaskSpacePoseTimeVarying(
      int nx, int nu, TaskPoseJacFn pose_fn, const ConstMatrixRef& Q_pos,
      const ConstMatrixRef& Q_rot, TaskPoseRefFn ref_fn,
      const ConstMatrixRef& Qf_pos = Matrix(),
      const ConstMatrixRef& Qf_rot = Matrix());

  /// Gauss-Newton state-dependent feedforward control regularization cost:
  ///   0.5 * (u - u_ff(t, x))^T R (u - u_ff(t, x)).
  /// Zero terminal cost; guaranteed positive-semidefinite Hessians with
  /// J_x = -d(u_ff)/dx. Zero runtime heap allocations.
  [[nodiscard]] static CostTerm FeedforwardControl(
      int nx, int nu, const ConstMatrixRef& R, FeedforwardCtrlFn u_ff_fn,
      bool use_state_jacobian = true);

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] Kind kind() const { return kind_; }

  [[nodiscard]] double EvaluateStage(double t, const ConstVectorRef& x,
                                     const ConstVectorRef& u) const;
  [[nodiscard]] double EvaluateTerminal(double t,
                                        const ConstVectorRef& x) const;

  void QuadraticizeStage(double t, const ConstVectorRef& x,
                         const ConstVectorRef& u, MatrixRef Q, MatrixRef R,
                         MatrixRef P, VectorRef q, VectorRef r) const;

  void QuadraticizeTerminal(double t, const ConstVectorRef& x, MatrixRef Qf,
                            VectorRef qf) const;

 private:
  Kind kind_ = Kind::kQuadratic;
  int nx_ = 0;
  int nu_ = 0;

  Matrix Q_;
  Matrix R_;
  Matrix P_;
  Matrix Qf_;
  bool has_cross_ = false;

  Vector x_ref_;
  Vector u_ref_;
  Vector weights_x_;
  Vector weights_u_;
  Vector lb_;
  Vector ub_;
  double scalar1_ = 0.0;
  double scalar2_ = 0.0;
  double scalar3_ = 0.0;
  double fd_eps_ = 1e-6;

  TimeRefFn ref_fn_;
  StageCostFn stage_fn_;
  TerminalCostFn terminal_fn_;
  StageQuadFn stage_quad_fn_;
  TerminalQuadFn terminal_quad_fn_;

  mutable Vector dx_;
  mutable Vector du_;
  mutable Vector x_ref_buf_;
  mutable Vector u_ref_buf_;
  mutable Vector tmp_x_;
  mutable Vector tmp_u_;
  mutable Vector x_pert_;
  mutable Vector u_pert_;

  // Task-space pose/position weights, callbacks, and pre-allocated buffers.
  bool has_task_rot_ = false;
  bool has_task_stage_ = false;
  bool has_task_terminal_ = false;
  Matrix task_Q_rot_;
  Matrix task_Qf_rot_;
  TaskPosJacFn task_pos_fn_;
  TaskPoseJacFn task_pose_fn_;
  TaskPosRefFn task_pos_ref_fn_;
  TaskPoseRefFn task_pose_ref_fn_;

  mutable Vector task_p_;
  mutable Vector task_p_ref_;
  mutable Vector task_e_pos_;
  mutable Vector task_e_rot_;
  mutable Vector task_tmp3_;
  mutable Matrix task_R_;
  mutable Matrix task_R_ref_;
  mutable Matrix task_R_err_;
  mutable Matrix task_Jl_inv_;
  mutable Matrix task_J_pos_;
  mutable Matrix task_J_rot_;
  mutable Matrix task_J_eff_;
  mutable Matrix task_QJ_;

  // State-dependent feedforward control callback and pre-allocated buffers.
  bool use_ff_jac_ = true;
  FeedforwardCtrlFn ff_ctrl_fn_;
  mutable Matrix ff_J_uff_;
  mutable Matrix ff_Jx_;
  mutable Matrix ff_RJ_;

  void EvalTaskSpaceKinematics(double t, const ConstVectorRef& x) const;
  [[nodiscard]] double EvaluateTaskSpace(double t, const ConstVectorRef& x,
                                         const Matrix& W_pos,
                                         const Matrix& W_rot) const;
  void QuadraticizeTaskSpace(double t, const ConstVectorRef& x,
                             const Matrix& W_pos, const Matrix& W_rot,
                             MatrixRef Q_out, VectorRef q_out) const;
};

}  // namespace ct
