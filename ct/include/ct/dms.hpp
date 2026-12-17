#pragma once

#include <cstdint>
#include <vector>

#include "ct/constraints.hpp"
#include "ct/control.hpp"
#include "ct/cost.hpp"
#include "ct/ilqr.hpp"
#include "ct/dynamics.hpp"
#include "ct/lqoc.hpp"
#include "ct/types.hpp"

namespace ct {

/// Sparse Direct Multiple Shooting (DMS) nonlinear programming solver backed
/// by IPOPT (enabled when built with CT_ENABLE_IPOPT=ON and IPOPT is found).
/// Uses a banded stagewise variable ordering [x_0, u_0, ..., x_N] with exact
/// sparse constraint Jacobians and exact stagewise CostModel Hessians.
class DmsSolver {
 public:
  enum class HessianMode : std::uint8_t {
    kExactGaussNewton = 0,
    kLBFGS = 1,
  };

  struct Options {
    int max_iterations = 200;
    double tol = 1e-6;
    double constr_viol_tol = 1e-6;
    double acceptable_tol = 1e-4;
    HessianMode hessian_mode = HessianMode::kExactGaussNewton;
    double hessian_regularization = 0.0;
    int print_level = 0;
  };

  struct Result {
    bool converged = false;
    int status = -1;
    int iterations = 0;
    double initial_cost = 0.0;
    double final_cost = 0.0;
    double max_defect_norm = 0.0;
    double max_constraint_violation = 0.0;
  };

  DmsSolver() = default;
  DmsSolver(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt);
  DmsSolver(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
            const Options& opts);

  [[nodiscard]] static bool HasIpoptSupport();

  void Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                 double dt, const Options& opts);
  void SetOptions(const Options& opts);
  [[nodiscard]] const Options& options() const { return opts_; }

  void SetInputBounds(const ConstVectorRef& u_lb, const ConstVectorRef& u_ub);
  void SetStateBounds(const ConstVectorRef& x_lb, const ConstVectorRef& x_ub);
  void ClearBounds();

  void AddPathConstraint(int ng, StageConstraintFn eval_fn,
                         const ConstVectorRef& lb, const ConstVectorRef& ub,
                         StageConstraintJacFn jac_fn = nullptr,
                         double fd_eps = 1e-6);
  void AddTerminalConstraint(int ng, TerminalConstraintFn eval_fn,
                             const ConstVectorRef& lb, const ConstVectorRef& ub,
                             TerminalConstraintJacFn jac_fn = nullptr,
                             double fd_eps = 1e-6);
  void ClearConstraints();

  void SetInitialGuess(const std::vector<Vector>& x_init,
                       const std::vector<Vector>& u_init);
  void SetControlInitialGuess(const ConstVectorRef& x0,
                              const std::vector<Vector>& u_init,
                              double t0 = 0.0);

  CostModel& cost_model() { return cost_; }
  [[nodiscard]] const CostModel& cost_model() const { return cost_; }

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] int horizon() const { return horizon_; }
  [[nodiscard]] double dt() const { return dt_; }

  Result Solve(const ConstVectorRef& x0, StateFeedbackPolicy& policy,
               double t0 = 0.0);

  [[nodiscard]] const std::vector<Vector>& x_trajectory() const {
    return x_nom_;
  }
  [[nodiscard]] const std::vector<Vector>& u_trajectory() const {
    return u_nom_;
  }

 private:
  void AllocateWorkspace();
  void ResizeConstraintWorkspace();

  DiscreteDynamics dynamics_;
  CostModel cost_;
  int nx_ = 0;
  int nu_ = 0;
  int horizon_ = 0;
  double dt_ = 0.01;
  Options opts_{};

  std::vector<Vector> x_nom_;
  std::vector<Vector> u_nom_;

  bool has_u_bounds_ = false;
  Vector u_lb_;
  Vector u_ub_;
  bool has_x_bounds_ = false;
  Vector x_lb_;
  Vector x_ub_;

  ConstraintSet constraints_;
};

}  // namespace ct
