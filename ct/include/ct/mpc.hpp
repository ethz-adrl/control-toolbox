#pragma once

#include "ct/ilqr.hpp"

namespace ct {

/// Real-time receding-horizon Model Predictive Controller wrapping ILQR with
/// automatic warm-start shifting and zero runtime heap allocation.
class MPC {
 public:
  [[nodiscard]] static ILQR::Options DefaultOptions();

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

  void Reset(const ConstVectorRef& u_init = Vector());

  ILQR::Result Step(double t_now, const ConstVectorRef& x_now, VectorRef u0);

  [[nodiscard]] const StateFeedbackPolicy& policy() const { return policy_; }

 private:
  ILQR solver_;
  StateFeedbackPolicy policy_;
  bool has_last_time_ = false;
  double last_time_ = 0.0;
};

}  // namespace ct
