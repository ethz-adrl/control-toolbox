#pragma once

#include "ct/gnms.hpp"
#include "ct/ilqr.hpp"

namespace ct {

/// Real-time receding-horizon Model Predictive Controller wrapping ILQR with
/// automatic warm-start shifting, split Prepare/Feedback RTI execution, and
/// zero runtime heap allocation.
class MPC {
 public:
  using Options = SolverOptions;

  [[nodiscard]] static Options DefaultOptions();

  MPC() = default;
  MPC(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt);
  MPC(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
      const ILQR::Options& opts);

  void Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                 double dt);
  void Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                 double dt, const ILQR::Options& opts);

  ILQR& solver() { return solver_; }
  [[nodiscard]] const ILQR& solver() const { return solver_; }

  void Reset();
  void Reset(const ConstVectorRef& u_init);
  void Reset(const ConstVectorRef& x0, const std::vector<Vector>& u_init,
             double t0 = 0.0);

  ILQR::Result Step(double t_now, const ConstVectorRef& x_now, VectorRef u0);

  /// Split-phase RTI execution: Prepare() shifts warm-start and solves using
  /// the predicted nominal state before measurement arrival, then Feedback()
  /// evaluates the affine feedback policy in O(nx * nu) time when x_now
  /// arrives.
  ILQR::Result Prepare(double t_now);
  void Feedback(const ConstVectorRef& x_now, VectorRef u0) const;

  [[nodiscard]] const StateFeedbackPolicy& policy() const { return policy_; }

 private:
  int UpdateClockAndShift(double t_now);

  ILQR solver_;
  StateFeedbackPolicy policy_;
  Vector zero_u_;
  Vector x_pred_;
  mutable Vector x_fb_;
  mutable Vector u_fb_;
  mutable double t_fb_ = 0.0;
  mutable bool has_feedback_ = false;
  bool has_x_pred_ = false;
  bool has_policy_ = false;
  bool has_last_time_ = false;
  double last_time_ = 0.0;
  double last_shift_time_ = 0.0;
};

/// Real-time receding-horizon Model Predictive Controller wrapping GNMS with
/// warm-start shifting, split Prepare/Feedback RTI execution, and zero runtime
/// heap allocation (single- or multi-threaded).
class GnmsMPC {
 public:
  using Options = SolverOptions;

  [[nodiscard]] static Options DefaultOptions() { return SolverOptions::Mpc(); }

  GnmsMPC() = default;
  GnmsMPC(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt);
  GnmsMPC(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
          const GNMS::Options& opts);

  void Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                 double dt);
  void Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                 double dt, const GNMS::Options& opts);

  GNMS& solver() { return solver_; }
  [[nodiscard]] const GNMS& solver() const { return solver_; }

  void Reset();
  void Reset(const ConstVectorRef& u_init);
  void Reset(const ConstVectorRef& x0, const std::vector<Vector>& u_init,
             double t0 = 0.0);
  void Reset(const std::vector<Vector>& x_init,
             const std::vector<Vector>& u_init);

  GNMS::Result Step(double t_now, const ConstVectorRef& x_now, VectorRef u0);

  /// Split-phase RTI execution: Prepare() shifts warm-start and solves using
  /// the predicted nominal state before measurement arrival, then Feedback()
  /// evaluates the affine feedback policy in O(nx * nu) time when x_now
  /// arrives.
  GNMS::Result Prepare(double t_now);
  void Feedback(const ConstVectorRef& x_now, VectorRef u0) const;

  [[nodiscard]] const StateFeedbackPolicy& policy() const { return policy_; }

 private:
  int UpdateClockAndShift(double t_now);

  GNMS solver_;
  StateFeedbackPolicy policy_;
  Vector zero_u_;
  Vector x_pred_;
  mutable Vector x_fb_;
  mutable Vector u_fb_;
  mutable double t_fb_ = 0.0;
  mutable bool has_feedback_ = false;
  bool has_x_pred_ = false;
  bool has_policy_ = false;
  bool has_last_time_ = false;
  double last_time_ = 0.0;
  double last_shift_time_ = 0.0;
};

}  // namespace ct
