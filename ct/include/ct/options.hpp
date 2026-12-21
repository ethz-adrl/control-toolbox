#pragma once

#include <cstdint>
#include <limits>

#include "ct/lqoc.hpp"

namespace ct {

/// Line-search / trust-region globalization strategy for nonlinear optimal
/// control solvers (GNMS and ILQR).
enum class GlobalizationMode : std::uint8_t {
  kFunnel = 0,
  kL1Merit = 1,
  kNone = 2,
};

/// Two-phase globalization strategy for general path and terminal inequalities
/// (`lb <= g(x, u) <= ub` with `lb < ub`) when starting from an infeasible
/// initial guess.
enum class InequalityGlobalization : std::uint8_t {
  kOff = 0,
  kSmoothL1ThenHard = 1,
};

/// Unified configuration options shared by ILQR, GNMS, MPC, and GnmsMPC.
/// Default-constructed options match `Offline()`. Online controllers (`MPC` and
/// `GnmsMPC`) default to `Mpc()` (single-step deterministic RTI).
struct SolverOptions {
  // --- Outer solver loop & parallelism ---
  int max_iterations = 80;
  int num_threads = 1;

  // --- Convergence tolerances ---
  double cost_tolerance = 1e-6;
  double step_tolerance = 1e-6;
  double defect_tolerance = 1e-6;
  double constraint_tolerance = 1e-4;

  // --- Globalization & line search ---
  GlobalizationMode globalization = GlobalizationMode::kFunnel;
  double line_search_min_alpha = 1e-4;
  double line_search_decay = 0.5;
  int line_search_max_evals = 12;
  int max_soc_steps = 1;
  double armijo_eta = 1e-4;
  double funnel_theta_max_init = 0.0;
  double funnel_decay = 0.5;
  double dx_trust_radius = std::numeric_limits<double>::infinity();
  double merit_penalty_init = 10.0;

  // --- Levenberg-Marquardt Hessian regularization ---
  double lm_init = 1e-6;
  double lm_factor = 10.0;
  double lm_max = 1e6;

  // --- Augmented Lagrangian (general nonlinear constraints) ---
  double al_rho_init = 10.0;
  double al_rho_factor = 10.0;
  double al_rho_max = 1e6;
  int al_max_iterations = 6;

  // --- Offline inequality globalization ---
  // When enabled and initial non-equality constraints (lb < ub) are violated,
  // GNMS pre-solves toward feasibility via a smooth-L1 penalty and state
  // trust region before hard-constrained polishing. Disabled in Mpc() presets.
  InequalityGlobalization inequality_globalization =
      InequalityGlobalization::kSmoothL1ThenHard;
  double inequality_push_weight = 600.0;
  double inequality_push_margin = 0.015;
  double inequality_push_eps = 5e-3;
  double inequality_push_trust_radius = 0.35;
  int inequality_push_max_iterations = 20;

  // --- Inner LQOC / QP subproblem solver ---
  LQOCSolver::Backend qp_backend = LQOCSolver::Backend::kAuto;
  int qp_max_iterations = 50;
  double qp_tolerance = 1e-8;
  bool qp_warm_start = true;
  bool qp_fixed_budget = false;
  bool soft_x_bounds = false;
  double x_slack_l1 = 1e4;
  double x_slack_l2 = 1e3;

  /// Offline trajectory optimization / gait discovery (full SQP convergence,
  /// funnel + SOC globalization, hard state bounds, full QP retry recovery).
  [[nodiscard]] static SolverOptions Offline() { return SolverOptions{}; }

  /// Online Real-Time Iteration (RTI) MPC with bounded execution time:
  /// 1 SQP pass, globalization disabled, fixed 1-call QP budget, and soft state
  /// bounds to avoid infeasible-QP cycle spikes.
  [[nodiscard]] static SolverOptions Mpc() {
    SolverOptions o = Offline();
    o.max_iterations = 1;
    o.num_threads = 1;
    o.globalization = GlobalizationMode::kNone;
    o.line_search_max_evals = 1;
    o.max_soc_steps = 0;
    o.qp_max_iterations = 25;
    o.qp_tolerance = 1e-3;
    o.qp_warm_start = true;
    o.qp_fixed_budget = true;
    o.soft_x_bounds = true;
    o.x_slack_l1 = 500.0;
    o.x_slack_l2 = 100.0;
    o.inequality_globalization = InequalityGlobalization::kOff;
    return o;
  }

  /// Derived MPC preset with multi-iteration convergence & funnel globalization
  /// enabled for tight nonlinear path/contact receding-horizon tasks.
  [[nodiscard]] static SolverOptions MpcGlobalized() {
    SolverOptions o = Mpc();
    o.max_iterations = 5;
    o.globalization = GlobalizationMode::kFunnel;
    o.line_search_max_evals = 4;
    o.max_soc_steps = 1;
    return o;
  }

  /// Derived MPC preset selecting projected-Newton Box-Riccati (`kBoxRiccati`)
  /// for sub-millisecond deterministic control with input box limits only.
  [[nodiscard]] static SolverOptions MpcBox() {
    SolverOptions o = Mpc();
    o.qp_backend = LQOCSolver::Backend::kBoxRiccati;
    o.soft_x_bounds = false;
    return o;
  }

  // --- Fluent derived modifiers ---
  [[nodiscard]] SolverOptions WithMaxIterations(int iterations) const {
    SolverOptions o = *this;
    o.max_iterations = iterations;
    return o;
  }

  [[nodiscard]] SolverOptions WithNumThreads(int threads) const {
    SolverOptions o = *this;
    o.num_threads = threads;
    return o;
  }

  [[nodiscard]] SolverOptions WithGlobalization(GlobalizationMode mode) const {
    SolverOptions o = *this;
    o.globalization = mode;
    return o;
  }

  [[nodiscard]] SolverOptions WithQpBackend(LQOCSolver::Backend backend) const {
    SolverOptions o = *this;
    o.qp_backend = backend;
    return o;
  }

  [[nodiscard]] SolverOptions WithQpBudget(bool fixed, int max_iter = 25,
                                           double tolerance = 1e-3) const {
    SolverOptions o = *this;
    o.qp_fixed_budget = fixed;
    o.qp_max_iterations = max_iter;
    o.qp_tolerance = tolerance;
    return o;
  }

  [[nodiscard]] SolverOptions WithSoftStateBounds(bool enabled,
                                                  double l1 = 500.0,
                                                  double l2 = 100.0) const {
    SolverOptions o = *this;
    o.soft_x_bounds = enabled;
    o.x_slack_l1 = l1;
    o.x_slack_l2 = l2;
    return o;
  }

  [[nodiscard]] SolverOptions WithInequalityGlobalization(
      InequalityGlobalization mode, double push_weight = 600.0,
      double push_margin = 0.015) const {
    SolverOptions o = *this;
    o.inequality_globalization = mode;
    o.inequality_push_weight = push_weight;
    o.inequality_push_margin = push_margin;
    return o;
  }

  /// Returns true when configured as a single-step RTI controller (`Mpc()` or
  /// `MpcBox()`, or fixed-budget / 1-iteration unglobalized solve).
  [[nodiscard]] bool IsRtiSingleStep() const {
    return qp_fixed_budget ||
           (globalization == GlobalizationMode::kNone && max_iterations == 1);
  }

  /// Validates all fields; throws `std::invalid_argument` on invalid values.
  void Validate() const;

  /// Converts inner-QP settings into an `LQOCSolver::Options` struct.
  [[nodiscard]] LQOCSolver::Options ToLqocOptions(
      double regularization = 0.0) const;
};

namespace detail {

/// Attempts an LQOC solve with adaptive Levenberg-Marquardt backoff on
/// `lm_reg` up to `lm_cap`, returning true on the first successful solve.
bool SolveQpWithLmBackoff(LQOCSolver& solver, const LQOCProblem& prob,
                          LQOCProblem::Solution& sol, const SolverOptions& opts,
                          double lm_cap, double lm_floor, double& lm_reg,
                          bool check_hpipm_abort = true);

}  // namespace detail

}  // namespace ct
