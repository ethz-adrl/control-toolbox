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
#include "ct/options.hpp"
#include "ct/types.hpp"

namespace ct {

/// Multi-threaded Gauss-Newton Multiple Shooting (GNMS) solver with shooting
/// defects, funnel+SOC / L1 merit globalization, optional box & general
/// nonlinear constraints, and HPIPM / BoxRiccati / Riccati QP backends.
/// Zero runtime heap allocations in Solve() when options().num_threads == 1.
class GNMS {
 public:
  using GlobalizationMode = ct::GlobalizationMode;
  using Options = SolverOptions;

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

  enum class SqpConstraintMode : std::uint8_t {
    kHardDirect = 0,
    kSmoothL1Push = 1,
    kAugmentedLagrangian = 2,
  };

  struct SqpPhaseConfig {
    SqpConstraintMode constraint_mode = SqpConstraintMode::kHardDirect;
    int max_iterations = 80;
    int outer_iterations = 1;
    double trust_radius = std::numeric_limits<double>::infinity();
    double al_rho = 10.0;
    bool record_initial_metrics = false;
    bool stop_when_ineq_feasible = false;
  };

  struct SqpPhaseState {
    bool have_valid_qp = false;
    double cost_nom = 0.0;
    double def_nom = 0.0;
    double viol_box = 0.0;
    double viol_nl = 0.0;
  };

  void AllocateWorkspace();
  void ResizeConstraintWorkspace();
  void RebuildWorkers();
  void SyncWorkerCosts();
  void SyncLqSolverOptions(double regularization = 0.0);
  void RunParallel(int n_threads, void (*fn)(void*, int, int, int),
                   void* ctx) const;
  void FillDxBounds(int k, bool use_trust_x, double trust_r);
  void EvaluateTrajectories(double t0, const std::vector<Vector>& x_traj,
                            const std::vector<Vector>& u_traj,
                            std::vector<Vector>& x_shoot_out,
                            std::vector<Vector>& defects_out, double* cost_out,
                            double* defect_l1_out) const;
  void BuildLinearizedProblem(double t0, SqpConstraintMode constraint_mode,
                              double al_rho, double trust_radius,
                              bool eval_initial = false,
                              double* cost_out = nullptr,
                              double* defect_l1_out = nullptr);
  void RunSqpPhase(const ConstVectorRef& x0, double t0,
                   const SqpPhaseConfig& cfg, SqpPhaseState& state,
                   Result& res);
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
