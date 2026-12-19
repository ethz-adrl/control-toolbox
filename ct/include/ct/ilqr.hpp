#pragma once

#include <functional>
#include <memory>
#include <vector>

#include "ct/constraints.hpp"
#include "ct/control.hpp"
#include "ct/cost.hpp"
#include "ct/dynamics.hpp"
#include "ct/lqoc.hpp"
#include "ct/types.hpp"

namespace ct {

/// Cost model for discrete-time optimal control over horizon N:
///   J = Phi(t_N, x_N) + sum_{k=0}^{N-1} L(t_k, x_k, u_k).
/// Supports zero-allocation quadratic tracking costs as well as general smooth
/// custom nonlinear costs via user value + optional gradient/Hessian callbacks
/// (with central FD fallback for gradients when omitted).
class CostModel {
 public:
  using StageCostFn = std::function<double(double t, const ConstVectorRef& x,
                                           const ConstVectorRef& u)>;
  using TerminalCostFn =
      std::function<double(double t, const ConstVectorRef& x)>;
  using StageQuadFn = std::function<void(
      double t, const ConstVectorRef& x, const ConstVectorRef& u, MatrixRef Q,
      MatrixRef R, MatrixRef P, VectorRef q, VectorRef r)>;
  using TerminalQuadFn = std::function<void(double t, const ConstVectorRef& x,
                                            MatrixRef Qf, VectorRef qf)>;

  CostModel() = default;

  static CostModel Quadratic(const ConstMatrixRef& Q, const ConstMatrixRef& R,
                             const ConstMatrixRef& Qf,
                             const ConstVectorRef& x_ref = Vector(),
                             const ConstVectorRef& u_ref = Vector(),
                             const ConstMatrixRef& P = Matrix());

  static CostModel Custom(int nx, int nu, StageCostFn stage_fn,
                          TerminalCostFn terminal_fn,
                          StageQuadFn stage_quad_fn = nullptr,
                          TerminalQuadFn terminal_quad_fn = nullptr,
                          double fd_eps = 1e-6);

  /// Creates an empty composite time-varying cost model ready for
  /// AddStageTerm / AddTerminalTerm. Zero runtime heap allocations.
  [[nodiscard]] static CostModel Composite(int nx, int nu);

  void AddStageTerm(CostTerm term,
                    TimeActivation activation = TimeActivation::Constant());
  void AddTerminalTerm(CostTerm term,
                       TimeActivation activation = TimeActivation::Constant());
  void ClearTerms();

  [[nodiscard]] int num_stage_terms() const {
    return static_cast<int>(stage_terms_.size());
  }
  [[nodiscard]] int num_terminal_terms() const {
    return static_cast<int>(terminal_terms_.size());
  }

  void Resize(int nx, int nu, int horizon);
  void SetReference(const ConstVectorRef& x_ref, const ConstVectorRef& u_ref);
  void SetTerminalReference(const ConstVectorRef& x_ref_terminal);
  void SetTrajectoryReference(std::vector<Vector> x_ref,
                              std::vector<Vector> u_ref);

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }

  [[nodiscard]] double EvaluateStage(int stage, double t,
                                     const ConstVectorRef& x,
                                     const ConstVectorRef& u) const;
  [[nodiscard]] double EvaluateTerminal(double t,
                                        const ConstVectorRef& x) const;

  void QuadraticizeStage(int stage, double t, const ConstVectorRef& x,
                         const ConstVectorRef& u, MatrixRef Q, MatrixRef R,
                         MatrixRef P, VectorRef q, VectorRef r) const;

  void QuadraticizeTerminal(double t, const ConstVectorRef& x, MatrixRef Qf,
                            VectorRef qf) const;

 private:
  struct ActiveTerm {
    CostTerm term;
    TimeActivation activation;
  };

  void UpgradeQuadraticToComposite();

  bool is_quadratic_ = true;
  bool is_composite_ = false;
  int nx_ = 0;
  int nu_ = 0;

  Matrix Q_mat_;
  Matrix R_mat_;
  Matrix P_mat_;
  Matrix Qf_mat_;
  bool has_cross_term_ = false;

  Vector x_ref_default_;
  Vector u_ref_default_;
  Vector x_ref_terminal_;
  std::vector<Vector> x_ref_traj_;
  std::vector<Vector> u_ref_traj_;
  mutable Vector dx_;
  mutable Vector du_;
  mutable Vector tmp_x_;
  mutable Vector tmp_u_;

  StageCostFn stage_fn_;
  TerminalCostFn terminal_fn_;
  StageQuadFn stage_quad_fn_;
  TerminalQuadFn terminal_quad_fn_;
  double fd_eps_ = 1e-6;
  mutable Vector x_pert_;
  mutable Vector u_pert_;

  std::vector<ActiveTerm> stage_terms_;
  std::vector<ActiveTerm> terminal_terms_;
  mutable Matrix tmp_Q_;
  mutable Matrix tmp_R_;
  mutable Matrix tmp_P_;
  mutable Vector tmp_q_;
  mutable Vector tmp_r_;
  mutable Matrix tmp_Qf_;
  mutable Vector tmp_qf_;
};

/// Iterative Linear-Quadratic Regulator (iLQR) with closed-loop forward
/// rollout, backtracking line search, Levenberg-Marquardt damping, and optional
/// input/state box bounds via HPIPM. Pre-allocates all workspace memory.
class ILQR {
 public:
  struct Options {
    int max_iterations = 50;
    double cost_tolerance = 1e-6;
    double step_tolerance = 1e-6;
    double line_search_min_alpha = 1e-4;
    double line_search_decay = 0.5;
    double lm_init = 1e-6;
    double lm_factor = 10.0;
    double lm_max = 1e6;
    LQOCSolver::Backend qp_backend = LQOCSolver::Backend::kAuto;
    int hpipm_max_iter = 100;
    double hpipm_tol = 1e-8;
    bool hpipm_warm_start = true;
    bool soft_x_bounds = false;
    double x_slack_l1 = 1e4;
    double x_slack_l2 = 1e3;
    double constraint_tolerance = 1e-4;
    double al_rho_init = 10.0;
    double al_rho_factor = 10.0;
    double al_rho_max = 1e6;
    int al_max_outer_iters = 6;
    int num_threads = 1;
  };

  struct Result {
    bool converged = false;
    int iterations = 0;
    double initial_cost = 0.0;
    double final_cost = 0.0;
    double final_step_norm = 0.0;
    double max_constraint_violation = 0.0;
  };

  ILQR() = default;
  ILQR(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt);
  ILQR(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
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
  [[nodiscard]] int num_path_constraints() const {
    return constraints_.total_path_ng();
  }
  [[nodiscard]] int num_terminal_constraints() const {
    return constraints_.total_term_ng();
  }

  void SetInitialGuess(const std::vector<Vector>& u_init);
  void SetConstantInitialGuess(const ConstVectorRef& u_init);
  void ShiftWarmStart(int shift_steps);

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
  [[nodiscard]] const std::vector<Matrix>& feedback_gains() const {
    return lq_sol_.L;
  }

 private:
  struct WorkerPool;

  void AllocateWorkspace();
  void ResizeConstraintWorkspace();
  void RebuildWorkers();
  void SyncWorkerCosts();
  void RunParallel(int n_threads, void (*fn)(void*, int, int, int),
                   void* ctx) const;
  double RolloutNominal(const ConstVectorRef& x0, double t0);
  double RolloutCandidate(const ConstVectorRef& x0, double t0, double alpha);
  double ComputeStateBoundViolation(const std::vector<Vector>& x_traj) const;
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
  LQOCSolver lq_solver_;

  std::vector<Vector> x_nom_;
  std::vector<Vector> u_nom_;
  std::vector<Vector> x_try_;
  std::vector<Vector> u_try_;
  Vector dx_scratch_;

  mutable std::vector<DiscreteDynamics> worker_dynamics_;
  mutable std::vector<CostModel> worker_costs_;
  mutable std::shared_ptr<WorkerPool> worker_pool_;
  bool has_feedback_ = false;

  bool has_u_bounds_ = false;
  Vector u_lb_;
  Vector u_ub_;
  bool has_x_bounds_ = false;
  Vector x_lb_;
  Vector x_ub_;

  ConstraintSet constraints_;
};

}  // namespace ct
