#include "ct/gnms.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>
#include <utility>

namespace ct {

GNMS::GNMS(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt)
    : GNMS(std::move(dynamics), std::move(cost), horizon, dt, Options{}) {}

GNMS::GNMS(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
           const Options& opts) {
  Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
}

void GNMS::Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                     double dt, const Options& opts) {
  detail::CheckPositive(horizon, "horizon");
  if (dt <= 0.0) {
    throw std::invalid_argument("GNMS dt must be > 0");
  }
  if (dynamics.nx() != cost.nx() || dynamics.nu() != cost.nu()) {
    throw std::invalid_argument(
        "GNMS dynamics and cost dimensions do not match");
  }
  dynamics_ = std::move(dynamics);
  cost_ = std::move(cost);
  horizon_ = horizon;
  dt_ = dt;
  opts_ = opts;
  AllocateWorkspace();
}

void GNMS::SetOptions(const Options& opts) {
  if (opts.max_iterations <= 0 || opts.line_search_min_alpha <= 0.0 ||
      opts.line_search_decay <= 0.0 || opts.line_search_decay >= 1.0 ||
      opts.num_threads <= 0) {
    throw std::invalid_argument("Invalid GNMS solver options");
  }
  const bool threads_changed = (opts.num_threads != opts_.num_threads);
  opts_ = opts;
  if (horizon_ > 0) {
    LQOCSolver::Options lq_opts;
    lq_opts.backend = opts_.qp_backend;
    lq_opts.hpipm_max_iter = opts_.hpipm_max_iter;
    lq_opts.hpipm_tol = opts_.hpipm_tol;
    lq_solver_.SetOptions(lq_opts);
    if (threads_changed) {
      AllocateWorkspace();
    }
  }
}

void GNMS::AllocateWorkspace() {
  cost_.Resize(nx_ > 0 ? nx_ : dynamics_.nx(), nu_ > 0 ? nu_ : dynamics_.nu(),
               horizon_);
  nx_ = dynamics_.nx();
  nu_ = dynamics_.nu();
  if (horizon_ > 0 && nx_ > 0 && nu_ > 0) {
    constraints_.Resize(nx_, nu_, horizon_);
  }
  const int max_ng = constraints_.max_ng();
  lq_prob_.Resize(nx_, nu_, horizon_, max_ng);
  lq_sol_.Resize(nx_, nu_, horizon_);
  lq_solver_.Resize(nx_, nu_, horizon_, max_ng);

  LQOCSolver::Options lq_opts;
  lq_opts.backend = opts_.qp_backend;
  lq_opts.hpipm_max_iter = opts_.hpipm_max_iter;
  lq_opts.hpipm_tol = opts_.hpipm_tol;
  lq_solver_.SetOptions(lq_opts);

  x_nom_.assign(static_cast<std::size_t>(horizon_) + 1, Vector::Zero(nx_));
  u_nom_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nu_));
  x_try_.assign(static_cast<std::size_t>(horizon_) + 1, Vector::Zero(nx_));
  u_try_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nu_));
  x_shoot_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  x_shoot_try_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  defects_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  defects_try_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  stage_costs_.assign(static_cast<std::size_t>(horizon_), 0.0);

  worker_dynamics_.clear();
  worker_costs_.clear();
  if (opts_.num_threads > 1) {
    worker_dynamics_.reserve(static_cast<std::size_t>(opts_.num_threads));
    worker_costs_.reserve(static_cast<std::size_t>(opts_.num_threads));
    for (int t = 0; t < opts_.num_threads; ++t) {
      worker_dynamics_.push_back(dynamics_);
      CostModel wc = cost_;
      wc.Resize(nx_, nu_, horizon_);
      worker_costs_.push_back(std::move(wc));
    }
  }
}

void GNMS::SetInputBounds(const ConstVectorRef& u_lb,
                          const ConstVectorRef& u_ub) {
  detail::CheckBounds(u_lb, u_ub, nu_, "u");
  u_lb_ = u_lb;
  u_ub_ = u_ub;
  has_u_bounds_ = true;
}

void GNMS::SetStateBounds(const ConstVectorRef& x_lb,
                          const ConstVectorRef& x_ub) {
  detail::CheckBounds(x_lb, x_ub, nx_, "x");
  x_lb_ = x_lb;
  x_ub_ = x_ub;
  has_x_bounds_ = true;
}

void GNMS::ClearBounds() {
  has_u_bounds_ = false;
  has_x_bounds_ = false;
  lq_prob_.ClearConstraints();
}

void GNMS::AddPathConstraint(int ng, StageConstraintFn eval_fn,
                             const ConstVectorRef& lb, const ConstVectorRef& ub,
                             StageConstraintJacFn jac_fn, double fd_eps) {
  constraints_.AddPathConstraint(ng, std::move(eval_fn), lb, ub,
                                 std::move(jac_fn), fd_eps);
  if (horizon_ > 0) {
    AllocateWorkspace();
  }
}

void GNMS::AddTerminalConstraint(int ng, TerminalConstraintFn eval_fn,
                                 const ConstVectorRef& lb,
                                 const ConstVectorRef& ub,
                                 TerminalConstraintJacFn jac_fn,
                                 double fd_eps) {
  constraints_.AddTerminalConstraint(ng, std::move(eval_fn), lb, ub,
                                     std::move(jac_fn), fd_eps);
  if (horizon_ > 0) {
    AllocateWorkspace();
  }
}

void GNMS::ClearConstraints() {
  constraints_.Clear();
  if (horizon_ > 0) {
    AllocateWorkspace();
  }
}

void GNMS::SetInitialGuess(const std::vector<Vector>& x_init,
                           const std::vector<Vector>& u_init) {
  if (x_init.size() != static_cast<std::size_t>(horizon_) + 1 ||
      u_init.size() != static_cast<std::size_t>(horizon_)) {
    throw std::invalid_argument(
        "GNMS::SetInitialGuess expects x_init.size()==horizon+1 and "
        "u_init.size()==horizon");
  }
  for (int k = 0; k <= horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    detail::CheckSize(x_init[idx], nx_, "x_init[k]");
    x_nom_[idx] = x_init[idx];
  }
  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    detail::CheckSize(u_init[idx], nu_, "u_init[k]");
    u_nom_[idx] = u_init[idx];
  }
}

void GNMS::SetControlInitialGuess(const ConstVectorRef& x0,
                                  const std::vector<Vector>& u_init,
                                  double t0) {
  detail::CheckSize(x0, nx_, "x0");
  if (u_init.size() != static_cast<std::size_t>(horizon_)) {
    throw std::invalid_argument("u_init size must match horizon");
  }
  if (opts_.num_threads > 1) {
    const auto expected_workers = static_cast<std::size_t>(opts_.num_threads);
    if (worker_costs_.size() != expected_workers ||
        worker_dynamics_.size() != expected_workers) {
      AllocateWorkspace();
    }
    for (int t = 0; t < opts_.num_threads; ++t) {
      worker_costs_[static_cast<std::size_t>(t)] = cost_;
      worker_costs_[static_cast<std::size_t>(t)].Resize(nx_, nu_, horizon_);
    }
  }

  x_nom_[0] = x0;
  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    detail::CheckSize(u_init[idx], nu_, "u_init[k]");
    u_nom_[idx] = u_init[idx];
    ClampInput(u_nom_[idx]);
    dynamics_.Evaluate(t0 + static_cast<double>(k) * dt_, x_nom_[idx],
                       u_nom_[idx], x_nom_[idx + 1]);
  }
}

void GNMS::ShiftWarmStart(int shift_steps) {
  if (shift_steps <= 0) {
    return;
  }
  if (shift_steps >= horizon_) {
    std::ranges::fill(x_nom_, x_nom_.back());
    std::ranges::fill(u_nom_, u_nom_.back());
    return;
  }
  for (int k = 0; k <= horizon_ - shift_steps; ++k) {
    x_nom_[static_cast<std::size_t>(k)] =
        x_nom_[static_cast<std::size_t>(k) +
               static_cast<std::size_t>(shift_steps)];
  }
  for (int k = horizon_ - shift_steps + 1; k <= horizon_; ++k) {
    x_nom_[static_cast<std::size_t>(k)] = x_nom_.back();
  }
  for (int k = 0; k < horizon_ - shift_steps; ++k) {
    u_nom_[static_cast<std::size_t>(k)] =
        u_nom_[static_cast<std::size_t>(k) +
               static_cast<std::size_t>(shift_steps)];
  }
  for (int k = horizon_ - shift_steps; k < horizon_; ++k) {
    u_nom_[static_cast<std::size_t>(k)] =
        u_nom_[static_cast<std::size_t>(horizon_ - shift_steps - 1)];
  }
}

void GNMS::ClampInput(VectorRef u) const {
  if (!has_u_bounds_) {
    return;
  }
  for (int i = 0; i < nu_; ++i) {
    u(i) = std::clamp(u(i), u_lb_(i), u_ub_(i));
  }
}

double GNMS::ComputeStateBoundViolation(
    const std::vector<Vector>& x_traj) const {
  if (!has_x_bounds_) {
    return 0.0;
  }
  double viol = 0.0;
  for (int k = 1; k <= horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    for (int i = 0; i < nx_; ++i) {
      if (std::isfinite(x_lb_(i)) && x_traj[idx](i) < x_lb_(i)) {
        viol += x_lb_(i) - x_traj[idx](i);
      } else if (std::isfinite(x_ub_(i)) && x_traj[idx](i) > x_ub_(i)) {
        viol += x_traj[idx](i) - x_ub_(i);
      }
    }
  }
  return viol;
}

void GNMS::EvaluateTrajectories(double t0, const std::vector<Vector>& x_traj,
                                const std::vector<Vector>& u_traj,
                                std::vector<Vector>& x_shoot_out,
                                std::vector<Vector>& defects_out,
                                double* cost_out, double* defect_l1_out) const {
  const int n_threads = (opts_.num_threads > 1 && horizon_ >= 4)
                            ? std::min(opts_.num_threads, horizon_)
                            : 1;

  auto run_range = [&](int tid, int k_begin, int k_end) {
    const DiscreteDynamics& dyn =
        (n_threads > 1) ? worker_dynamics_[static_cast<std::size_t>(tid)]
                        : dynamics_;
    const CostModel& cm =
        (n_threads > 1) ? worker_costs_[static_cast<std::size_t>(tid)] : cost_;
    for (int k = k_begin; k < k_end; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      const double t_k = t0 + static_cast<double>(k) * dt_;
      stage_costs_[idx] = cm.EvaluateStage(k, t_k, x_traj[idx], u_traj[idx]);
      dyn.Evaluate(t_k, x_traj[idx], u_traj[idx], x_shoot_out[idx]);
      defects_out[idx].noalias() = x_shoot_out[idx] - x_traj[idx + 1];
    }
  };

  if (n_threads <= 1) {
    run_range(0, 0, horizon_);
  } else {
    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(n_threads) - 1);
    for (int tid = 1; tid < n_threads; ++tid) {
      const int k_begin = (tid * horizon_) / n_threads;
      const int k_end = ((tid + 1) * horizon_) / n_threads;
      workers.emplace_back(run_range, tid, k_begin, k_end);
    }
    run_range(0, 0, horizon_ / n_threads);
    for (auto& w : workers) {
      w.join();
    }
  }

  double total_cost = 0.0;
  double total_def = 0.0;
  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    if (!x_shoot_out[idx].allFinite() || !std::isfinite(stage_costs_[idx])) {
      *cost_out = std::numeric_limits<double>::infinity();
      *defect_l1_out = std::numeric_limits<double>::infinity();
      return;
    }
    total_cost += stage_costs_[idx];
    total_def += defects_out[idx].lpNorm<1>();
  }

  const double t_N = t0 + static_cast<double>(horizon_) * dt_;
  const double term_cost = cost_.EvaluateTerminal(t_N, x_traj.back());
  if (!std::isfinite(term_cost)) {
    *cost_out = std::numeric_limits<double>::infinity();
    *defect_l1_out = std::numeric_limits<double>::infinity();
    return;
  }
  *cost_out = total_cost + term_cost;
  *defect_l1_out = total_def;
}

void GNMS::BuildLinearizedProblem(double t0, bool add_al, double al_rho) {
  lq_prob_.has_u_bounds = has_u_bounds_;
  lq_prob_.has_x_bounds = has_x_bounds_;
  lq_prob_.has_general_constraints = false;

  const int n_threads = (opts_.num_threads > 1 && horizon_ >= 4)
                            ? std::min(opts_.num_threads, horizon_)
                            : 1;

  auto run_range = [&](int tid, int k_begin, int k_end) {
    const DiscreteDynamics& dyn =
        (n_threads > 1) ? worker_dynamics_[static_cast<std::size_t>(tid)]
                        : dynamics_;
    const CostModel& cm =
        (n_threads > 1) ? worker_costs_[static_cast<std::size_t>(tid)] : cost_;
    for (int k = k_begin; k < k_end; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      const double t_k = t0 + static_cast<double>(k) * dt_;
      dyn.LinearizeAt(t_k, x_nom_[idx], u_nom_[idx], x_shoot_[idx],
                      lq_prob_.A[idx], lq_prob_.B[idx]);
      lq_prob_.b[idx] = defects_[idx];
      cm.QuadraticizeStage(k, t_k, x_nom_[idx], u_nom_[idx], lq_prob_.Q[idx],
                           lq_prob_.R[idx], lq_prob_.P[idx], lq_prob_.q[idx],
                           lq_prob_.r[idx]);
      if (has_u_bounds_) {
        lq_prob_.du_lb[idx].noalias() = u_lb_ - u_nom_[idx];
        lq_prob_.du_ub[idx].noalias() = u_ub_ - u_nom_[idx];
      }
      if (has_x_bounds_ && k > 0) {
        lq_prob_.dx_lb[idx].noalias() = x_lb_ - x_nom_[idx];
        lq_prob_.dx_ub[idx].noalias() = x_ub_ - x_nom_[idx];
      }
    }
  };

  if (n_threads <= 1) {
    run_range(0, 0, horizon_);
  } else {
    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(n_threads) - 1);
    for (int tid = 1; tid < n_threads; ++tid) {
      const int k_begin = (tid * horizon_) / n_threads;
      const int k_end = ((tid + 1) * horizon_) / n_threads;
      workers.emplace_back(run_range, tid, k_begin, k_end);
    }
    run_range(0, 0, horizon_ / n_threads);
    for (auto& w : workers) {
      w.join();
    }
  }

  const auto term_idx = static_cast<std::size_t>(horizon_);
  const double t_N = t0 + static_cast<double>(horizon_) * dt_;
  cost_.QuadraticizeTerminal(t_N, x_nom_[term_idx], lq_prob_.Q[term_idx],
                             lq_prob_.q[term_idx]);
  if (has_x_bounds_) {
    lq_prob_.dx_lb[term_idx].noalias() = x_lb_ - x_nom_[term_idx];
    lq_prob_.dx_ub[term_idx].noalias() = x_ub_ - x_nom_[term_idx];
  }

  if (add_al && !constraints_.empty()) {
    for (int k = 0; k < horizon_; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      constraints_.AddAugmentedLagrangianStageQuad(
          k, t0 + static_cast<double>(k) * dt_, al_rho, x_nom_[idx],
          u_nom_[idx], lq_prob_.Q[idx], lq_prob_.R[idx], lq_prob_.P[idx],
          lq_prob_.q[idx], lq_prob_.r[idx]);
    }
    constraints_.AddAugmentedLagrangianTerminalQuad(
        t_N, al_rho, x_nom_[term_idx], lq_prob_.Q[term_idx],
        lq_prob_.q[term_idx]);
  }
}

GNMS::Result GNMS::Solve(const ConstVectorRef& x0, StateFeedbackPolicy& policy,
                         double t0) {
  if (horizon_ <= 0) {
    throw std::runtime_error("GNMS is unconfigured");
  }
  detail::CheckSize(x0, nx_, "x0");

  if (policy.nx() != nx_ || policy.nu() != nu_ ||
      policy.num_steps() != horizon_) {
    policy.Resize(nx_, nu_, horizon_);
  }

  x_nom_[0] = x0;
  for (int k = 0; k < horizon_; ++k) {
    ClampInput(u_nom_[static_cast<std::size_t>(k)]);
  }

  const bool has_nl = !constraints_.empty();
  const bool use_direct_qp =
      has_nl && LQOCSolver::HasHpipmSupport() &&
      (opts_.qp_backend != LQOCSolver::Backend::kRiccati);
  const int outer_iters =
      (has_nl && !use_direct_qp) ? std::max(1, opts_.al_max_outer_iters) : 1;

  Result res;
  double cost_nom = 0.0;
  double def_nom = 0.0;
  EvaluateTrajectories(t0, x_nom_, u_nom_, x_shoot_, defects_, &cost_nom,
                       &def_nom);
  double viol_box = ComputeStateBoundViolation(x_nom_);
  double viol_nl =
      has_nl ? constraints_.ComputeViolation(t0, dt_, x_nom_, u_nom_) : 0.0;
  double viol_nom = viol_box + viol_nl;

  res.initial_cost = cost_nom;
  res.final_cost = cost_nom;
  res.initial_defect_l1 = def_nom;
  res.final_defect_l1 = def_nom;
  res.max_constraint_violation = viol_nom;

  for (auto& L : lq_sol_.L) {
    L.setZero();
  }
  if (has_nl) {
    constraints_.ResetDuals();
  }

  bool have_valid_qp = false;
  double lm_reg = 0.0;
  const double lm_floor = std::max(opts_.lm_init, 1e-6);
  double merit_rho = opts_.merit_penalty_init;
  double al_rho = opts_.al_rho_init;
  int total_iters = 0;

  for (int outer = 0; outer < outer_iters; ++outer) {
    bool force_al_step = has_nl && !use_direct_qp;

    for (int iter = 0; iter < opts_.max_iterations; ++iter) {
      BuildLinearizedProblem(t0, force_al_step, al_rho);
      if (has_nl && !force_al_step) {
        constraints_.PopulateLQOCProblem(t0, dt_, x_nom_, u_nom_, lq_prob_);
      }

      bool lq_ok = false;
      while (lm_reg <= opts_.lm_max) {
        auto lq_opts = lq_solver_.options();
        lq_opts.regularization = lm_reg;
        lq_solver_.SetOptions(lq_opts);
        if (lq_solver_.Solve(lq_prob_, lq_sol_)) {
          lq_ok = true;
          have_valid_qp = true;
          break;
        }
        lm_reg = (lm_reg > 0.0) ? (lm_reg * opts_.lm_factor) : lm_floor;
      }
      if (!lq_ok && has_nl && !force_al_step) {
        force_al_step = true;
        lm_reg = 0.0;
        BuildLinearizedProblem(t0, true, al_rho);
        while (lm_reg <= opts_.lm_max) {
          auto lq_opts = lq_solver_.options();
          lq_opts.regularization = lm_reg;
          lq_solver_.SetOptions(lq_opts);
          if (lq_solver_.Solve(lq_prob_, lq_sol_)) {
            lq_ok = true;
            have_valid_qp = true;
            break;
          }
          lm_reg = (lm_reg > 0.0) ? (lm_reg * opts_.lm_factor) : lm_floor;
        }
      }
      if (!lq_ok) {
        break;
      }

      double max_step = 0.0;
      double max_lam = 0.0;
      for (int k = 0; k < horizon_; ++k) {
        const auto idx = static_cast<std::size_t>(k);
        max_step =
            std::max(max_step, lq_sol_.du[idx].lpNorm<Eigen::Infinity>());
        max_step =
            std::max(max_step, lq_sol_.dx[idx + 1].lpNorm<Eigen::Infinity>());
        max_lam =
            std::max(max_lam, lq_sol_.lam[idx + 1].lpNorm<Eigen::Infinity>());
      }
      res.final_step_norm = max_step;
      if (max_step < opts_.step_tolerance &&
          def_nom <= opts_.defect_tolerance && viol_box <= 1e-6 &&
          viol_nl <= opts_.constraint_tolerance) {
        res.converged = true;
        res.iterations = total_iters;
        break;
      }

      merit_rho = std::max(merit_rho, 1.5 * max_lam + 1.0);
      constexpr double kStatePenalty = 1e4;
      const double al_nom = force_al_step
                                ? constraints_.EvaluateAugmentedLagrangian(
                                      t0, dt_, al_rho, x_nom_, u_nom_)
                                : 0.0;
      const double merit_nom =
          cost_nom + merit_rho * def_nom +
          (force_al_step ? (al_nom + kStatePenalty * viol_box)
                         : (kStatePenalty * (viol_box + viol_nl)));

      bool accepted = false;
      double alpha = 1.0;
      double best_cost = cost_nom;
      double best_def = def_nom;
      double best_vb = viol_box;
      double best_vnl = viol_nl;

      while (alpha >= opts_.line_search_min_alpha) {
        x_try_[0] = x0;
        for (int k = 0; k < horizon_; ++k) {
          const auto idx = static_cast<std::size_t>(k);
          x_try_[idx + 1].noalias() =
              x_nom_[idx + 1] + alpha * lq_sol_.dx[idx + 1];
          u_try_[idx].noalias() = u_nom_[idx] + alpha * lq_sol_.du[idx];
          ClampInput(u_try_[idx]);
        }

        double cost_try = 0.0;
        double def_try = 0.0;
        EvaluateTrajectories(t0, x_try_, u_try_, x_shoot_try_, defects_try_,
                             &cost_try, &def_try);
        if (std::isfinite(cost_try) && std::isfinite(def_try)) {
          const double vb_try = ComputeStateBoundViolation(x_try_);
          const double vnl_try =
              has_nl ? constraints_.ComputeViolation(t0, dt_, x_try_, u_try_)
                     : 0.0;
          if (std::isfinite(vnl_try)) {
            const double al_try =
                force_al_step ? constraints_.EvaluateAugmentedLagrangian(
                                    t0, dt_, al_rho, x_try_, u_try_)
                              : 0.0;
            const double merit_try =
                cost_try + merit_rho * def_try +
                (force_al_step ? (al_try + kStatePenalty * vb_try)
                               : (kStatePenalty * (vb_try + vnl_try)));
            if (merit_try < merit_nom) {
              accepted = true;
              best_cost = cost_try;
              best_def = def_try;
              best_vb = vb_try;
              best_vnl = vnl_try;
              break;
            }
          }
        }
        alpha *= opts_.line_search_decay;
      }

      if (accepted) {
        x_nom_.swap(x_try_);
        u_nom_.swap(u_try_);
        x_shoot_.swap(x_shoot_try_);
        defects_.swap(defects_try_);

        const double rel_improv =
            std::abs(cost_nom - best_cost) / std::max(1.0, std::abs(cost_nom));
        cost_nom = best_cost;
        def_nom = best_def;
        viol_box = best_vb;
        viol_nl = best_vnl;
        viol_nom = viol_box + viol_nl;
        ++total_iters;
        res.final_cost = cost_nom;
        res.final_defect_l1 = def_nom;
        res.iterations = total_iters;
        res.max_constraint_violation = viol_nom;

        if (lm_reg > 0.0) {
          const double decayed = lm_reg / opts_.lm_factor;
          lm_reg = (decayed < lm_floor) ? 0.0 : decayed;
        }

        const bool feas_ok =
            (def_nom <= opts_.defect_tolerance && viol_box <= 1e-6 &&
             viol_nl <= opts_.constraint_tolerance);
        if (feas_ok &&
            ((rel_improv < opts_.cost_tolerance && max_step < 1e-2) ||
             max_step < opts_.step_tolerance)) {
          res.converged = true;
          break;
        }
      } else {
        lm_reg = (lm_reg > 0.0) ? (lm_reg * opts_.lm_factor) : lm_floor;
        ++total_iters;
        res.iterations = total_iters;
        if (lm_reg > opts_.lm_max) {
          break;
        }
      }
    }

    if (!has_nl || res.converged ||
        (def_nom <= opts_.defect_tolerance && viol_box <= 1e-6 &&
         viol_nl <= opts_.constraint_tolerance)) {
      break;
    }
    if (!use_direct_qp) {
      constraints_.UpdateDuals(t0, dt_, al_rho, x_nom_, u_nom_);
      al_rho = std::min(opts_.al_rho_max, al_rho * opts_.al_rho_factor);
      lm_reg = 0.0;
    }
  }

  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    if (!have_valid_qp) {
      lq_sol_.L[idx].setZero();
    }
    policy.SetTimeStep(k, t0 + static_cast<double>(k) * dt_, x_nom_[idx],
                       u_nom_[idx], lq_sol_.L[idx]);
  }
  res.final_cost = cost_nom;
  res.final_defect_l1 = def_nom;
  res.max_constraint_violation = viol_nom;
  return res;
}

}  // namespace ct
