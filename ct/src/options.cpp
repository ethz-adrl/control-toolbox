#include "ct/options.hpp"

#include <cmath>
#include <stdexcept>

namespace ct {

void SolverOptions::Validate() const {
  const bool valid_dx_trust =
      !std::isnan(dx_trust_radius) && dx_trust_radius > 0.0;
  const bool valid_push_trust = !std::isnan(inequality_push_trust_radius) &&
                                inequality_push_trust_radius > 0.0;
  if (max_iterations <= 0 || num_threads <= 0 || !(cost_tolerance >= 0.0) ||
      !std::isfinite(cost_tolerance) || !(step_tolerance >= 0.0) ||
      !std::isfinite(step_tolerance) || !(defect_tolerance >= 0.0) ||
      !std::isfinite(defect_tolerance) || !(constraint_tolerance >= 0.0) ||
      !std::isfinite(constraint_tolerance) || !(line_search_min_alpha > 0.0) ||
      !std::isfinite(line_search_min_alpha) || !(line_search_decay > 0.0) ||
      !(line_search_decay < 1.0) || line_search_max_evals <= 0 ||
      max_soc_steps < 0 || !(armijo_eta >= 0.0) || !(armijo_eta < 1.0) ||
      std::isnan(funnel_theta_max_init) || !(funnel_decay >= 0.0) ||
      !(funnel_decay < 1.0) || !valid_dx_trust || !(lm_init > 0.0) ||
      !std::isfinite(lm_init) || !(lm_factor > 1.0) ||
      !std::isfinite(lm_factor) || !(lm_max >= lm_init) ||
      !std::isfinite(lm_max) || !(merit_penalty_init > 0.0) ||
      !std::isfinite(merit_penalty_init) || !(al_rho_init > 0.0) ||
      !std::isfinite(al_rho_init) || !(al_rho_factor >= 1.0) ||
      !std::isfinite(al_rho_factor) || !(al_rho_max >= al_rho_init) ||
      !std::isfinite(al_rho_max) || al_max_iterations <= 0 ||
      qp_max_iterations <= 0 || !(qp_tolerance > 0.0) ||
      !std::isfinite(qp_tolerance) || !(x_slack_l1 >= 0.0) ||
      !std::isfinite(x_slack_l1) || !(x_slack_l2 >= 0.0) ||
      !std::isfinite(x_slack_l2) || !(inequality_push_weight > 0.0) ||
      !std::isfinite(inequality_push_weight) ||
      !(inequality_push_margin >= 0.0) ||
      !std::isfinite(inequality_push_margin) || !(inequality_push_eps > 0.0) ||
      !std::isfinite(inequality_push_eps) || !valid_push_trust ||
      inequality_push_max_iterations <= 0) {
    throw std::invalid_argument("Invalid SolverOptions");
  }
}

LQOCSolver::Options SolverOptions::ToLqocOptions(double regularization) const {
  LQOCSolver::Options lq;
  lq.backend = qp_backend;
  lq.regularization = regularization;
  lq.max_iterations = qp_max_iterations;
  lq.tolerance = qp_tolerance;
  lq.warm_start = qp_warm_start;
  lq.fixed_budget = qp_fixed_budget;
  lq.soft_x_bounds = soft_x_bounds;
  lq.x_slack_l1 = x_slack_l1;
  lq.x_slack_l2 = x_slack_l2;
  return lq;
}

namespace detail {

bool SolveQpWithLmBackoff(LQOCSolver& solver, const LQOCProblem& prob,
                          LQOCProblem::Solution& sol, const SolverOptions& opts,
                          double lm_cap, double lm_floor, double& lm_reg,
                          bool check_hpipm_abort) {
  while (lm_reg <= lm_cap) {
    if (solver.options().regularization != lm_reg) {
      // Mutate solver.options() in place instead of rebuilding via
      // opts.ToLqocOptions(lm_reg) so internal solver overrides (e.g.
      // compute_solution_cost / extract_full_riccati_gains from
      // SyncLqSolverOptions) are preserved across LM backoff attempts.
      LQOCSolver::Options lq_opts = solver.options();
      lq_opts.regularization = lm_reg;
      solver.SetOptions(lq_opts);
    }
    if (solver.Solve(prob, sol)) {
      return true;
    }
    if (check_hpipm_abort &&
        (solver.last_hpipm_status() == 4 ||
         (opts.soft_x_bounds && solver.last_hpipm_status() == 1))) {
      break;  // Primal infeasibility or IPM cap is not fixed by lm_reg.
    }
    lm_reg = (lm_reg > 0.0) ? (lm_reg * opts.lm_factor) : lm_floor;
  }
  return false;
}

}  // namespace detail

}  // namespace ct
