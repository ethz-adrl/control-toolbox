#pragma once

#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "ct/constraints.hpp"
#include "ct/control.hpp"
#include "ct/cost.hpp"
#include "ct/dynamics.hpp"
#include "ct/ilqr.hpp"
#include "ct/lqoc.hpp"
#include "ct/types.hpp"

namespace ct {

/// Multi-threaded Gauss-Newton Multiple Shooting (GNMS) solver with shooting
/// defects, L1 merit line search, optional box & general nonlinear
/// constraints, and HPIPM / Riccati QP backends.
/// Zero runtime heap allocations in Solve() when options().num_threads == 1.
class GNMS {
 public:
  enum class GlobalizationMode : std::uint8_t {
    kFunnel = 0,
    kL1Merit = 1,
    kNone = 2,
  };

  struct Options {
    int max_iterations = 50;
    double cost_tolerance = 1e-6;
    double step_tolerance = 1e-6;
    double defect_tolerance = 1e-6;
    double constraint_tolerance = 1e-4;
    GlobalizationMode globalization = GlobalizationMode::kFunnel;
    double line_search_min_alpha = 1e-4;
    double line_search_decay = 0.5;
    int line_search_max_evals = 12;
    int max_soc_steps = 1;
    double armijo_eta = 1e-4;
    double funnel_theta_max_init = 0.0;
    double funnel_decay = 0.5;
    double dx_trust_radius = std::numeric_limits<double>::infinity();
    double lm_init = 1e-6;
    double lm_factor = 10.0;
    double lm_max = 1e6;
    double merit_penalty_init = 10.0;
    double al_rho_init = 10.0;
    double al_rho_factor = 10.0;
    double al_rho_max = 1e6;
    int al_max_outer_iters = 6;
    int num_threads = 1;
    LQOCSolver::Backend qp_backend = LQOCSolver::Backend::kAuto;
    int hpipm_max_iter = 50;
    double hpipm_tol = 1e-8;
    bool hpipm_warm_start = true;
    bool soft_x_bounds = false;
    double x_slack_l1 = 1e4;
    double x_slack_l2 = 1e3;

    [[nodiscard]] static Options Offline() {
      Options o;
      o.max_iterations = 80;
      o.globalization = GlobalizationMode::kFunnel;
      o.max_soc_steps = 1;
      o.line_search_max_evals = 12;
      return o;
    }

    [[nodiscard]] static Options Mpc() {
      Options o;
      o.max_iterations = 5;
      o.globalization = GlobalizationMode::kFunnel;
      o.max_soc_steps = 1;
      o.line_search_max_evals = 4;
      o.num_threads = 1;
      o.hpipm_max_iter = 50;
      o.hpipm_tol = 1e-4;
      o.soft_x_bounds = true;
      return o;
    }

    [[nodiscard]] static Options MpcRti() {
      Options o;
      o.max_iterations = 1;
      o.globalization = GlobalizationMode::kNone;
      o.max_soc_steps = 0;
      o.line_search_max_evals = 1;
      o.num_threads = 1;
      o.hpipm_max_iter = 50;
      o.hpipm_tol = 1e-4;
      o.soft_x_bounds = true;
      return o;
    }
  };

  struct Result {
    bool converged = false;
    int iterations = 0;
    double initial_cost = 0.0;
    double final_cost = 0.0;
    double initial_defect_l1 = 0.0;
    double final_defect_l1 = 0.0;
    double max_constraint_violation = 0.0;
    double final_step_norm = 0.0;
  };

  GNMS() = default;
  GNMS(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt);
  GNMS(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
       const Options& opts);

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
  void SetConstantInitialGuess(const ConstVectorRef& x0,
                               const ConstVectorRef& u0, double t0 = 0.0);
  void ShiftWarmStart(int shift_steps);

  CostModel& cost_model() { return cost_; }
  [[nodiscard]] const CostModel& cost_model() const { return cost_; }
  [[nodiscard]] const DiscreteDynamics& dynamics() const { return dynamics_; }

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
  [[nodiscard]] const std::vector<Vector>& defects() const { return defects_; }
  [[nodiscard]] const std::vector<Matrix>& feedback_gains() const {
    return lq_sol_.L;
  }
  [[nodiscard]] bool has_u_bounds() const { return has_u_bounds_; }
  [[nodiscard]] const Vector& u_lb() const { return u_lb_; }
  [[nodiscard]] const Vector& u_ub() const { return u_ub_; }

 private:
  struct WorkerPool;

  void AllocateWorkspace();
  void ResizeConstraintWorkspace();
  void RebuildWorkers();
  void SyncWorkerCosts();
  void RunParallel(int n_threads, void (*fn)(void*, int, int, int),
                   void* ctx) const;
  void FillDxBounds(int k, bool use_trust_x, double trust_r);
  void EvaluateTrajectories(double t0, const std::vector<Vector>& x_traj,
                            const std::vector<Vector>& u_traj,
                            std::vector<Vector>& x_shoot_out,
                            std::vector<Vector>& defects_out, double* cost_out,
                            double* defect_l1_out) const;
  void BuildLinearizedProblem(double t0, bool add_al, double al_rho);
  [[nodiscard]] double ComputeStateBoundViolation(
      const std::vector<Vector>& x_traj) const;
  [[nodiscard]] double ComputeDirectionalObjectiveDerivative(
      const LQOCProblem::Solution& sol) const;
  void BuildCandidate(const ConstVectorRef& x0, double alpha,
                      const LQOCProblem::Solution& sol);
  void ClampInput(VectorRef u) const;

  DiscreteDynamics dynamics_;
  CostModel cost_;
  int nx_ = 0;
  int nu_ = 0;
  int horizon_ = 0;
  double dt_ = 0.01;
  Options opts_{};

  LQOCProblem lq_prob_;
  LQOCProblem::Solution lq_sol_;
  LQOCProblem::Solution lq_sol_soc_;
  LQOCSolver lq_solver_;
  std::vector<Vector> b_soc_saved_;
  std::vector<Vector> d_lb_soc_saved_;
  std::vector<Vector> d_ub_soc_saved_;

  std::vector<Vector> x_nom_;
  std::vector<Vector> u_nom_;
  std::vector<Vector> x_try_;
  std::vector<Vector> u_try_;
  std::vector<Vector> x_shoot_;
  std::vector<Vector> x_shoot_try_;
  std::vector<Vector> defects_;
  std::vector<Vector> defects_try_;
  mutable std::vector<double> stage_costs_;

  mutable std::vector<DiscreteDynamics> worker_dynamics_;
  mutable std::vector<CostModel> worker_costs_;
  mutable std::shared_ptr<WorkerPool> worker_pool_;

  bool has_u_bounds_ = false;
  Vector u_lb_;
  Vector u_ub_;
  bool has_x_bounds_ = false;
  Vector x_lb_;
  Vector x_ub_;

  ConstraintSet constraints_;
};

}  // namespace ct
