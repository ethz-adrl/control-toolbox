#include "ct/gnms.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace ct {

// Pre-allocated persistent worker pool so multi-threaded EvaluateTrajectories
// and BuildLinearizedProblem incur zero runtime thread spawns or heap allocs.
struct GNMS::WorkerPool {
  using TaskFn = void (*)(void*, int, int, int);

  explicit WorkerPool(int num_threads) : n_threads(num_threads) {
    threads.reserve(static_cast<std::size_t>(std::max(0, n_threads - 1)));
    for (int tid = 1; tid < n_threads; ++tid) {
      threads.emplace_back([this, tid]() { WorkerLoop(tid); });
    }
  }

  ~WorkerPool() {
    {
      const std::scoped_lock lock(mu);
      stop = true;
    }
    cv_start.notify_all();
    for (auto& t : threads) {
      if (t.joinable()) {
        t.join();
      }
    }
  }

  void Run(int active_threads, int total_stages, TaskFn fn, void* ctx_ptr) {
    const int use_threads = std::min(active_threads, n_threads);
    if (use_threads <= 1) {
      fn(ctx_ptr, 0, 0, total_stages);
      return;
    }
    {
      const std::scoped_lock lock(mu);
      cur_active = use_threads;
      horizon = total_stages;
      task = fn;
      ctx = ctx_ptr;
      remaining = use_threads - 1;
      first_exc = nullptr;
      ++generation;
    }
    cv_start.notify_all();

    std::exception_ptr main_exc;
    try {
      fn(ctx_ptr, 0, 0, total_stages / use_threads);
    } catch (...) {
      main_exc = std::current_exception();
    }

    std::unique_lock<std::mutex> lock(mu);
    cv_done.wait(lock, [this]() { return remaining == 0; });
    std::exception_ptr exc =
        main_exc ? std::move(main_exc) : std::move(first_exc);
    first_exc = nullptr;
    lock.unlock();
    if (exc) {
      std::rethrow_exception(exc);
    }
  }

  void WorkerLoop(int tid) {
    std::uint64_t seen_gen = 0;
    std::unique_lock<std::mutex> lock(mu);
    while (true) {
      cv_start.wait(
          lock, [this, &seen_gen]() { return stop || generation != seen_gen; });
      if (stop) {
        return;
      }
      seen_gen = generation;
      const int active = cur_active;
      const int h = horizon;
      const TaskFn fn = task;
      void* const ctx_ptr = ctx;
      lock.unlock();

      if (tid < active) {
        const int k_begin = (tid * h) / active;
        const int k_end = ((tid + 1) * h) / active;
        std::exception_ptr local_exc;
        try {
          fn(ctx_ptr, tid, k_begin, k_end);
        } catch (...) {
          local_exc = std::current_exception();
        }
        lock.lock();
        if (local_exc && !first_exc) {
          first_exc = std::move(local_exc);
        }
        if (--remaining == 0) {
          cv_done.notify_one();
        }
      } else {
        lock.lock();
      }
    }
  }

  std::mutex mu;
  std::condition_variable cv_start;
  std::condition_variable cv_done;
  std::vector<std::thread> threads;
  int n_threads = 1;
  int cur_active = 1;
  int horizon = 0;
  TaskFn task = nullptr;
  void* ctx = nullptr;
  std::uint64_t generation = 0;
  int remaining = 0;
  std::exception_ptr first_exc;
  bool stop = false;
};
GNMS::GNMS(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt)
    : GNMS(std::move(dynamics), std::move(cost), horizon, dt, Options{}) {}

GNMS::GNMS(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
           const Options& opts) {
  Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
}

void GNMS::Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                     double dt, const Options& opts) {
  detail::CheckPositive(horizon, "horizon");
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("GNMS dt must be finite and > 0");
  }
  if (dynamics.nx() != cost.nx() || dynamics.nu() != cost.nu()) {
    throw std::invalid_argument(
        "GNMS dynamics and cost dimensions do not match");
  }
  horizon_ = 0;
  SetOptions(opts);
  dynamics_ = std::move(dynamics);
  cost_ = std::move(cost);
  horizon_ = horizon;
  dt_ = dt;
  constraints_.Clear();
  has_u_bounds_ = false;
  has_x_bounds_ = false;
  AllocateWorkspace();
}

// Synchronize LQOCSolver options with GNMS internal needs: GNMS evaluates
// nonlinear objective directly (so QP solution cost is unneeded), and in
// single-step RTI mode Feedback() only consumes stage-0 L[0] (recovered
// unconditionally by SolveHpipm).
void GNMS::SyncLqSolverOptions(double regularization) {
  LQOCSolver::Options lq = opts_.ToLqocOptions(regularization);
  lq.compute_solution_cost = false;
  lq.extract_full_riccati_gains = !opts_.IsRtiSingleStep();
  lq_solver_.SetOptions(lq);
}

void GNMS::SetOptions(const Options& opts) {
  opts.Validate();
  const bool threads_changed = (opts.num_threads != opts_.num_threads);
  opts_ = opts;
  if (horizon_ > 0) {
    SyncLqSolverOptions();
    if (threads_changed) {
      RebuildWorkers();
    }
  }
}

void GNMS::RebuildWorkers() {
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
    if (!worker_pool_ || worker_pool_->n_threads != opts_.num_threads) {
      worker_pool_ = std::make_shared<WorkerPool>(opts_.num_threads);
    }
  } else {
    worker_pool_.reset();
  }
}

void GNMS::SyncWorkerCosts() {
  if (opts_.num_threads <= 1) {
    return;
  }
  if (worker_costs_.size() != static_cast<std::size_t>(opts_.num_threads)) {
    RebuildWorkers();
    return;
  }
  for (auto& wc : worker_costs_) {
    wc = cost_;
    wc.Resize(nx_, nu_, horizon_);
  }
}

void GNMS::ResizeConstraintWorkspace() {
  if (horizon_ <= 0) {
    return;
  }
  if (nx_ > 0 && nu_ > 0) {
    constraints_.Resize(nx_, nu_, horizon_);
  }
  const int max_ng = constraints_.max_ng();
  lq_prob_.Resize(nx_, nu_, horizon_, max_ng);
  lq_solver_.Resize(nx_, nu_, horizon_, max_ng);
  b_soc_saved_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  d_lb_soc_saved_.assign(static_cast<std::size_t>(horizon_) + 1,
                         Vector::Zero(max_ng));
  d_ub_soc_saved_.assign(static_cast<std::size_t>(horizon_) + 1,
                         Vector::Zero(max_ng));
  lq_solver_.ResetWarmStart();
}

void GNMS::AllocateWorkspace() {
  nx_ = dynamics_.nx();
  nu_ = dynamics_.nu();
  cost_.Resize(nx_, nu_, horizon_);
  if (horizon_ > 0 && nx_ > 0 && nu_ > 0) {
    constraints_.Resize(nx_, nu_, horizon_);
  }
  const int max_ng = constraints_.max_ng();
  lq_prob_.Resize(nx_, nu_, horizon_, max_ng);
  lq_sol_.Resize(nx_, nu_, horizon_);
  lq_sol_soc_.Resize(nx_, nu_, horizon_);
  lq_solver_.Resize(nx_, nu_, horizon_, max_ng);
  b_soc_saved_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  d_lb_soc_saved_.assign(static_cast<std::size_t>(horizon_) + 1,
                         Vector::Zero(max_ng));
  d_ub_soc_saved_.assign(static_cast<std::size_t>(horizon_) + 1,
                         Vector::Zero(max_ng));

  SyncLqSolverOptions();

  x_nom_.assign(static_cast<std::size_t>(horizon_) + 1, Vector::Zero(nx_));
  u_nom_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nu_));
  x_try_.assign(static_cast<std::size_t>(horizon_) + 1, Vector::Zero(nx_));
  u_try_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nu_));
  x_shoot_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  x_shoot_try_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  defects_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  defects_try_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nx_));
  stage_costs_.assign(static_cast<std::size_t>(horizon_), 0.0);

  u_lb_ = Vector::Constant(nu_, -std::numeric_limits<double>::infinity());
  u_ub_ = Vector::Constant(nu_, std::numeric_limits<double>::infinity());
  x_lb_ = Vector::Constant(nx_, -std::numeric_limits<double>::infinity());
  x_ub_ = Vector::Constant(nx_, std::numeric_limits<double>::infinity());

  RebuildWorkers();
}

void GNMS::RunParallel(int n_threads, void (*fn)(void*, int, int, int),
                       void* ctx) const {
  if (n_threads <= 1 || !worker_pool_) {
    fn(ctx, 0, 0, horizon_);
    return;
  }
  worker_pool_->Run(n_threads, horizon_, fn, ctx);
}

void GNMS::SetInputBounds(const ConstVectorRef& u_lb,
                          const ConstVectorRef& u_ub) {
  detail::CheckBounds(u_lb, u_ub, nu_, "u");
  u_lb_.noalias() = u_lb;
  u_ub_.noalias() = u_ub;
  has_u_bounds_ = true;
}

void GNMS::SetStateBounds(const ConstVectorRef& x_lb,
                          const ConstVectorRef& x_ub) {
  detail::CheckBounds(x_lb, x_ub, nx_, "x");
  x_lb_.noalias() = x_lb;
  x_ub_.noalias() = x_ub;
  has_x_bounds_ = true;
}

void GNMS::ClearBounds() {
  has_u_bounds_ = false;
  has_x_bounds_ = false;
  lq_prob_.ClearConstraints();
  lq_solver_.ResetWarmStart();
}

void GNMS::AddPathConstraint(int ng, StageConstraintFn eval_fn,
                             const ConstVectorRef& lb, const ConstVectorRef& ub,
                             StageConstraintJacFn jac_fn, double fd_eps) {
  constraints_.AddPathConstraint(ng, std::move(eval_fn), lb, ub,
                                 std::move(jac_fn), fd_eps);
  ResizeConstraintWorkspace();
}

void GNMS::AddTerminalConstraint(int ng, TerminalConstraintFn eval_fn,
                                 const ConstVectorRef& lb,
                                 const ConstVectorRef& ub,
                                 TerminalConstraintJacFn jac_fn,
                                 double fd_eps) {
  constraints_.AddTerminalConstraint(ng, std::move(eval_fn), lb, ub,
                                     std::move(jac_fn), fd_eps);
  ResizeConstraintWorkspace();
}

void GNMS::ClearConstraints() {
  constraints_.Clear();
  ResizeConstraintWorkspace();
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
  lq_solver_.ResetWarmStart();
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
      RebuildWorkers();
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
    u_nom_[idx].noalias() = u_init[idx];
    ClampInput(u_nom_[idx]);
    dynamics_.Evaluate(t0 + static_cast<double>(k) * dt_, x_nom_[idx],
                       u_nom_[idx], x_nom_[idx + 1]);
  }
  lq_solver_.ResetWarmStart();
}

void GNMS::SetConstantInitialGuess(const ConstVectorRef& x0,
                                   const ConstVectorRef& u0, double t0) {
  detail::CheckSize(x0, nx_, "x0");
  detail::CheckSize(u0, nu_, "u0");
  x_nom_[0].noalias() = x0;
  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    u_nom_[idx].noalias() = u0;
    ClampInput(u_nom_[idx]);
    dynamics_.Evaluate(t0 + static_cast<double>(k) * dt_, x_nom_[idx],
                       u_nom_[idx], x_nom_[idx + 1]);
  }
  lq_solver_.ResetWarmStart();
}

void GNMS::ShiftWarmStart(int shift_steps) {
  if (horizon_ <= 0 || shift_steps <= 0) {
    return;
  }
  lq_solver_.ShiftWarmStart(shift_steps);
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

// Evaluates all N shooting intervals [x_k, u_k] -> x_shoot[k] = f_k(x_k, u_k)
// in parallel across [0, horizon_), accumulating stage costs and L1 shooting
// defects d_k = x_shoot[k] - x[k+1]. Non-finite states/costs return +inf.
void GNMS::EvaluateTrajectories(double t0, const std::vector<Vector>& x_traj,
                                const std::vector<Vector>& u_traj,
                                std::vector<Vector>& x_shoot_out,
                                std::vector<Vector>& defects_out,
                                double* cost_out, double* defect_l1_out) const {
  const int n_threads = (opts_.num_threads > 1 && horizon_ >= 4)
                            ? std::min(opts_.num_threads, horizon_)
                            : 1;

  struct EvalCtx {
    const GNMS* self;
    double t0;
    int n_threads;
    const std::vector<Vector>* x_traj;
    const std::vector<Vector>* u_traj;
    std::vector<Vector>* x_shoot_out;
    std::vector<Vector>* defects_out;
  } ctx{.self = this,
        .t0 = t0,
        .n_threads = n_threads,
        .x_traj = &x_traj,
        .u_traj = &u_traj,
        .x_shoot_out = &x_shoot_out,
        .defects_out = &defects_out};

  auto run_range = [](void* raw, int tid, int k_begin, int k_end) {
    auto* c = static_cast<EvalCtx*>(raw);
    const DiscreteDynamics& dyn =
        (c->n_threads > 1)
            ? c->self->worker_dynamics_[static_cast<std::size_t>(tid)]
            : c->self->dynamics_;
    const CostModel& cm =
        (c->n_threads > 1)
            ? c->self->worker_costs_[static_cast<std::size_t>(tid)]
            : c->self->cost_;
    for (int k = k_begin; k < k_end; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      const double t_k = c->t0 + static_cast<double>(k) * c->self->dt_;
      c->self->stage_costs_[idx] =
          cm.EvaluateStage(k, t_k, (*c->x_traj)[idx], (*c->u_traj)[idx]);
      dyn.Evaluate(t_k, (*c->x_traj)[idx], (*c->u_traj)[idx],
                   (*c->x_shoot_out)[idx]);
      // Multiple-shooting continuity gap: d_k = Phi(x_k, u_k) - x_{k+1}.
      (*c->defects_out)[idx].noalias() =
          (*c->x_shoot_out)[idx] - (*c->x_traj)[idx + 1];
    }
  };
  RunParallel(n_threads, run_range, &ctx);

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

// Populates per-stage dx bounds (intersecting physical state bounds with
// [-trust_r, +trust_r] when trust radius is finite).
void GNMS::FillDxBounds(int k, bool use_trust_x, double trust_r) {
  const auto idx = static_cast<std::size_t>(k);
  if (!use_trust_x) {
    lq_prob_.dx_lb[idx].noalias() = x_lb_ - x_nom_[idx];
    lq_prob_.dx_ub[idx].noalias() = x_ub_ - x_nom_[idx];
    return;
  }
  if (!has_x_bounds_) {
    lq_prob_.dx_lb[idx].setConstant(-trust_r);
    lq_prob_.dx_ub[idx].setConstant(trust_r);
    return;
  }
  for (int i = 0; i < nx_; ++i) {
    const double lo = x_lb_(i) - x_nom_[idx](i);
    const double hi = x_ub_(i) - x_nom_[idx](i);
    if (lo > trust_r) {
      lq_prob_.dx_lb[idx](i) = 0.0;
      lq_prob_.dx_ub[idx](i) = trust_r;
    } else if (hi < -trust_r) {
      lq_prob_.dx_lb[idx](i) = -trust_r;
      lq_prob_.dx_ub[idx](i) = 0.0;
    } else {
      lq_prob_.dx_lb[idx](i) = std::max(lo, -trust_r);
      lq_prob_.dx_ub[idx](i) = std::min(hi, trust_r);
    }
  }
}

// Assembles the stagewise SQP / LQOC subproblem around (x_nom_, u_nom_):
//   min sum_k [0.5 dx_k^T Q_k dx_k + q_k^T dx_k + 0.5 du_k^T R_k du_k
//              + r_k^T du_k + du_k^T P_k dx_k] + terminal(dx_N)
//   s.t. dx_{k+1} = A_k dx_k + B_k du_k + b_k,  where b_k = d_k = Phi_k -
//   x_{k+1}.
// Because b_k carries the shooting defect, a full unit step closes all
// linear defects simultaneously.
void GNMS::BuildLinearizedProblem(double t0, SqpConstraintMode constraint_mode,
                                  double al_rho, double trust_radius,
                                  bool eval_initial, double* cost_out,
                                  double* defect_l1_out) {
  const bool can_trust_x = LQOCSolver::HasHpipmSupport() &&
                           opts_.qp_backend != LQOCSolver::Backend::kRiccati &&
                           opts_.qp_backend != LQOCSolver::Backend::kBoxRiccati;
  const bool use_trust_x = can_trust_x && std::isfinite(trust_radius);
  double max_def_k = 0.0;
  if (!eval_initial) {
    for (int k = 0; k < horizon_; ++k) {
      max_def_k += defects_[static_cast<std::size_t>(k)].lpNorm<1>();
    }
  }
  // Inflate the primal state trust-region box by 2 * ||d||_1 so a Newton step
  // that closes large initial defects is not clipped infeasible.
  double trust_r = trust_radius + 2.0 * max_def_k;
  lq_prob_.has_u_bounds = has_u_bounds_;
  lq_prob_.has_x_bounds = has_x_bounds_ || use_trust_x;
  lq_prob_.has_general_constraints = false;

  const int n_threads = (opts_.num_threads > 1 && horizon_ >= 4)
                            ? std::min(opts_.num_threads, horizon_)
                            : 1;

  struct LinCtx {
    GNMS* self;
    double t0;
    int n_threads;
    bool use_trust_x;
    double trust_r;
    bool eval_initial;
  } ctx{.self = this,
        .t0 = t0,
        .n_threads = n_threads,
        .use_trust_x = use_trust_x,
        .trust_r = trust_r,
        .eval_initial = eval_initial};

  auto run_range = [](void* raw, int tid, int k_begin, int k_end) {
    auto* c = static_cast<LinCtx*>(raw);
    GNMS* s = c->self;
    const DiscreteDynamics& dyn =
        (c->n_threads > 1) ? s->worker_dynamics_[static_cast<std::size_t>(tid)]
                           : s->dynamics_;
    const CostModel& cm = (c->n_threads > 1)
                              ? s->worker_costs_[static_cast<std::size_t>(tid)]
                              : s->cost_;
    for (int k = k_begin; k < k_end; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      const double t_k = c->t0 + static_cast<double>(k) * s->dt_;
      if (c->eval_initial) {
        // Single-pass initial sweep (used on iter 0): fuses stage cost,
        // nominal shooting rollout x_shoot_, and sensitivities (A, B) so RK4
        // stage evaluations / Pinocchio ABA factorizations are shared once.
        s->stage_costs_[idx] =
            cm.EvaluateStage(k, t_k, s->x_nom_[idx], s->u_nom_[idx]);
        dyn.EvaluateAndLinearize(t_k, s->x_nom_[idx], s->u_nom_[idx],
                                 s->x_shoot_[idx], s->lq_prob_.A[idx],
                                 s->lq_prob_.B[idx]);
        s->defects_[idx].noalias() = s->x_shoot_[idx] - s->x_nom_[idx + 1];
      } else {
        // Reuse x_shoot_ computed by the accepting step/globalizer so
        // finite-difference linearization skips the nominal forward call.
        dyn.LinearizeAt(t_k, s->x_nom_[idx], s->u_nom_[idx], s->x_shoot_[idx],
                        s->lq_prob_.A[idx], s->lq_prob_.B[idx]);
      }
      s->lq_prob_.b[idx] = s->defects_[idx];
      cm.QuadraticizeStage(k, t_k, s->x_nom_[idx], s->u_nom_[idx],
                           s->lq_prob_.Q[idx], s->lq_prob_.R[idx],
                           s->lq_prob_.P[idx], s->lq_prob_.q[idx],
                           s->lq_prob_.r[idx]);
      if (s->has_u_bounds_) {
        s->lq_prob_.du_lb[idx].noalias() = s->u_lb_ - s->u_nom_[idx];
        s->lq_prob_.du_ub[idx].noalias() = s->u_ub_ - s->u_nom_[idx];
      }
      if (!c->eval_initial && s->lq_prob_.has_x_bounds && k > 0) {
        s->FillDxBounds(k, c->use_trust_x, c->trust_r);
      }
    }
  };
  RunParallel(n_threads, run_range, &ctx);

  const auto term_idx = static_cast<std::size_t>(horizon_);
  const double t_N = t0 + static_cast<double>(horizon_) * dt_;
  if (eval_initial) {
    double total_cost = 0.0;
    double total_def = 0.0;
    bool all_finite = true;
    for (int k = 0; k < horizon_; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      if (!x_shoot_[idx].allFinite() || !std::isfinite(stage_costs_[idx])) {
        all_finite = false;
      } else if (all_finite) {
        total_cost += stage_costs_[idx];
        total_def += defects_[idx].lpNorm<1>();
      }
    }
    const double term_cost = cost_.EvaluateTerminal(t_N, x_nom_[term_idx]);
    if (!std::isfinite(term_cost)) {
      all_finite = false;
    }
    if (cost_out != nullptr) {
      *cost_out = all_finite ? (total_cost + term_cost)
                             : std::numeric_limits<double>::infinity();
    }
    if (defect_l1_out != nullptr) {
      *defect_l1_out =
          all_finite ? total_def : std::numeric_limits<double>::infinity();
    }
    if (lq_prob_.has_x_bounds) {
      const double def_for_trust =
          (all_finite && std::isfinite(total_def)) ? total_def : 0.0;
      trust_r = trust_radius + 2.0 * def_for_trust;
      for (int k = 1; k < horizon_; ++k) {
        FillDxBounds(k, use_trust_x, trust_r);
      }
    }
  }
  cost_.QuadraticizeTerminal(t_N, x_nom_[term_idx], lq_prob_.Q[term_idx],
                             lq_prob_.q[term_idx]);
  if (lq_prob_.has_x_bounds) {
    FillDxBounds(horizon_, use_trust_x, trust_r);
  }

  if (constraint_mode == SqpConstraintMode::kAugmentedLagrangian &&
      !constraints_.empty()) {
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
  } else if (constraint_mode == SqpConstraintMode::kSmoothL1Push &&
             !constraints_.empty()) {
    for (int k = 0; k < horizon_; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      constraints_.AddSmoothL1InequalityStageGradient(
          t0 + static_cast<double>(k) * dt_, opts_.inequality_push_weight,
          opts_.inequality_push_margin, opts_.inequality_push_eps, x_nom_[idx],
          u_nom_[idx], lq_prob_.q[idx], lq_prob_.r[idx]);
    }
    constraints_.AddSmoothL1InequalityTerminalGradient(
        t_N, opts_.inequality_push_weight, opts_.inequality_push_margin,
        opts_.inequality_push_eps, x_nom_[term_idx], lq_prob_.q[term_idx]);
  }
}

// Linearized directional objective slope df = sum(q_k^T dx_k + r_k^T du_k)
// used in the Funnel switching condition and Armijo sufficient-decrease check.
double GNMS::ComputeDirectionalObjectiveDerivative(
    const LQOCProblem::Solution& sol) const {
  double df = 0.0;
  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    df += lq_prob_.q[idx].dot(sol.dx[idx]);
    df += lq_prob_.r[idx].dot(sol.du[idx]);
  }
  df += lq_prob_.q[static_cast<std::size_t>(horizon_)].dot(
      sol.dx[static_cast<std::size_t>(horizon_)]);
  return df;
}

// Applies damped SQP primal update x_try = x_nom + alpha * dx,
// u_try = clamp(u_nom + alpha * du) directly at shooting nodes.
// Note x0 is pinned (dx_0 = 0); defects are closed only asymptotically as alpha
// -> 1.
void GNMS::BuildCandidate(const ConstVectorRef& x0, double alpha,
                          const LQOCProblem::Solution& sol) {
  x_try_[0] = x0;
  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    x_try_[idx + 1].noalias() = x_nom_[idx + 1] + alpha * sol.dx[idx + 1];
    u_try_[idx].noalias() = u_nom_[idx] + alpha * sol.du[idx];
    ClampInput(u_try_[idx]);
  }
}

void GNMS::RunSqpPhase(const ConstVectorRef& x0, double t0,
                       const SqpPhaseConfig& cfg, SqpPhaseState& state,
                       Result& res) {
  const bool has_nl = !constraints_.empty();
  const int outer_iters = std::max(1, cfg.outer_iterations);
  const double lm_floor = std::max(opts_.lm_init, 1e-6);
  const double feas_box_tol = opts_.constraint_tolerance;
  double al_rho = cfg.al_rho;
  double lm_reg = 0.0;
  double merit_rho = opts_.merit_penalty_init;

  auto eval_penalty = [&](SqpConstraintMode mode, const std::vector<Vector>& xs,
                          const std::vector<Vector>& us) -> double {
    if (mode == SqpConstraintMode::kAugmentedLagrangian) {
      return constraints_.EvaluateAugmentedLagrangian(t0, dt_, al_rho, xs, us);
    }
    if (mode == SqpConstraintMode::kSmoothL1Push) {
      return constraints_.EvaluateSmoothL1Inequalities(
          t0, dt_, opts_.inequality_push_weight, opts_.inequality_push_margin,
          opts_.inequality_push_eps, xs, us);
    }
    return 0.0;
  };

  // Run nominal rollout and iter-0 linearization in a single parallel sweep.
  BuildLinearizedProblem(t0, cfg.constraint_mode, al_rho, cfg.trust_radius,
                         /*eval_initial=*/true, &state.cost_nom,
                         &state.def_nom);
  state.viol_box = ComputeStateBoundViolation(x_nom_);
  state.viol_nl =
      has_nl ? constraints_.ComputeViolation(t0, dt_, x_nom_, u_nom_) : 0.0;
  if (cfg.record_initial_metrics) {
    res.initial_cost = state.cost_nom;
    res.initial_defect_l1 = state.def_nom;
  }

  for (int outer = 0; outer < outer_iters; ++outer) {
    double funnel_theta_max = -1.0;
    SqpConstraintMode prev_mode = cfg.constraint_mode;

    for (int iter = 0; iter < cfg.max_iterations; ++iter) {
      SqpConstraintMode step_mode = cfg.constraint_mode;
      if (outer != 0 || iter != 0) {
        BuildLinearizedProblem(t0, step_mode, al_rho, cfg.trust_radius);
      }
      if (has_nl && step_mode == SqpConstraintMode::kHardDirect) {
        constraints_.PopulateLQOCProblem(t0, dt_, x_nom_, u_nom_, lq_prob_);
      }

      const double lm_cap =
          (lq_prob_.has_x_bounds && !opts_.soft_x_bounds && !has_nl)
              ? 1e-2
              : opts_.lm_max;
      bool lq_ok = false;
      if (opts_.qp_fixed_budget) {
        if (lq_solver_.options().regularization != lm_reg) {
          SyncLqSolverOptions(lm_reg);
        }
        lq_ok = lq_solver_.Solve(lq_prob_, lq_sol_);
      } else {
        lq_ok = detail::SolveQpWithLmBackoff(lq_solver_, lq_prob_, lq_sol_,
                                             opts_, lm_cap, lm_floor, lm_reg);
        // Fallback 1: strip trust radius if it conflicted with state
        // bounds/dynamics and retry with only user state bounds.
        if (!lq_ok && std::isfinite(cfg.trust_radius) &&
            lq_prob_.has_x_bounds) {
          lq_prob_.has_x_bounds = has_x_bounds_;
          if (has_x_bounds_) {
            for (int k = 1; k <= horizon_; ++k) {
              const auto idx = static_cast<std::size_t>(k);
              lq_prob_.dx_lb[idx].noalias() = x_lb_ - x_nom_[idx];
              lq_prob_.dx_ub[idx].noalias() = x_ub_ - x_nom_[idx];
            }
          }
          lm_reg = 0.0;
          lq_ok = detail::SolveQpWithLmBackoff(lq_solver_, lq_prob_, lq_sol_,
                                               opts_, lm_cap, lm_floor, lm_reg);
        }
        // Fallback 1B: retry once with HPIPM exact L1/L2 state slacks if hard
        // linearized state bounds were infeasible.
        if (!lq_ok && lq_prob_.has_x_bounds && !opts_.soft_x_bounds &&
            LQOCSolver::HasHpipmSupport()) {
          auto lq_opts = lq_solver_.options();
          const bool prev_soft = lq_opts.soft_x_bounds;
          lq_opts.soft_x_bounds = true;
          lq_opts.regularization = 0.0;
          lq_solver_.SetOptions(lq_opts);
          if (lq_solver_.Solve(lq_prob_, lq_sol_)) {
            lq_ok = true;
            lm_reg = 0.0;
          }
          lq_opts.soft_x_bounds = prev_soft;
          lq_solver_.SetOptions(lq_opts);
        }
        // Fallback 2: switch this iterate to smooth AL quadraticization when
        // linearized general inequalities made HPIPM infeasible.
        if (!lq_ok && has_nl && step_mode == SqpConstraintMode::kHardDirect) {
          step_mode = SqpConstraintMode::kAugmentedLagrangian;
          lm_reg = 0.0;
          BuildLinearizedProblem(t0, step_mode, al_rho, cfg.trust_radius);
          lq_ok = detail::SolveQpWithLmBackoff(
              lq_solver_, lq_prob_, lq_sol_, opts_, opts_.lm_max, lm_floor,
              lm_reg, /*check_hpipm_abort=*/false);
        }
      }
      if (!lq_ok) {
        break;
      }
      state.have_valid_qp = true;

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
      if (!cfg.stop_when_ineq_feasible && max_step < opts_.step_tolerance &&
          state.def_nom <= opts_.defect_tolerance &&
          state.viol_box <= feas_box_tol) {
        if (state.viol_nl <= opts_.constraint_tolerance) {
          res.converged = true;
          break;
        }
        if (step_mode == SqpConstraintMode::kAugmentedLagrangian &&
            cfg.constraint_mode == SqpConstraintMode::kAugmentedLagrangian) {
          break;
        }
      }

      if (step_mode != prev_mode) {
        funnel_theta_max = -1.0;
        prev_mode = step_mode;
      }

      const bool soft_nl_in_obj = (step_mode != SqpConstraintMode::kHardDirect);
      const double extra_nom = eval_penalty(step_mode, x_nom_, u_nom_);
      const double f_nom = state.cost_nom + extra_nom;
      const double theta_nom = state.def_nom + state.viol_box +
                               (soft_nl_in_obj ? 0.0 : state.viol_nl);
      const double theta_tol = std::max(1e-7, opts_.defect_tolerance);
      const double df_dir = ComputeDirectionalObjectiveDerivative(lq_sol_);
      if (funnel_theta_max < 0.0) {
        funnel_theta_max =
            (opts_.funnel_theta_max_init > 0.0)
                ? std::max({opts_.funnel_theta_max_init, 1.5 * theta_nom, 1e-3})
                : std::max(1.0, 2.0 * theta_nom);
      }

      // Exact L1 merit penalty parameter rho >= 1.5 * ||lambda||_inf + 1
      // guarantees the linearized QP step is a descent direction for L1Merit.
      merit_rho = std::max(merit_rho, 1.5 * max_lam + 1.0);
      const double state_penalty =
          std::max({1e4, merit_rho, 1e-2 * std::abs(state.cost_nom)});
      const double merit_nom =
          state.cost_nom + merit_rho * state.def_nom +
          (soft_nl_in_obj ? (extra_nom + state_penalty * state.viol_box)
                          : (state_penalty * (state.viol_box + state.viol_nl)));

      auto accept_candidate = [&](double cost_try, double def_try,
                                  double vb_try, double vnl_try,
                                  double extra_try, double alpha_val) -> bool {
        if (opts_.globalization == GlobalizationMode::kNone) {
          return true;
        }
        if (opts_.globalization == GlobalizationMode::kL1Merit) {
          const double merit_try =
              cost_try + merit_rho * def_try +
              (soft_nl_in_obj ? (extra_try + state_penalty * vb_try)
                              : (state_penalty * (vb_try + vnl_try)));
          return merit_try < merit_nom;
        }
        // kFunnel: Fletcher-Leyffer / Funnel acceptance without penalty weight.
        const double f_try = cost_try + extra_try;
        const double theta_try =
            def_try + vb_try + (soft_nl_in_obj ? 0.0 : vnl_try);
        if (theta_try > funnel_theta_max) {
          return false;
        }
        auto contract_funnel = [&](double th_try) {
          const double next_u = opts_.funnel_decay * funnel_theta_max +
                                (1.0 - opts_.funnel_decay) * th_try;
          funnel_theta_max =
              std::max(theta_tol, std::min(funnel_theta_max, next_u));
        };
        // Strict Pareto improvement inside funnel.
        if (f_try <= f_nom + 1e-12 && theta_try <= theta_nom + 1e-12 &&
            (f_try < f_nom - 1e-12 || theta_try < theta_nom - 1e-12)) {
          if (theta_try < 0.98 * theta_nom && theta_nom > theta_tol) {
            contract_funnel(theta_try);
          }
          return true;
        }
        // Switching condition + Armijo objective decrease (f-type step).
        const double theta_switch = std::max(1e-5, 0.25 * theta_tol);
        const bool switch_ok =
            (theta_nom <= theta_switch) ||
            (df_dir < 0.0 &&
             (-alpha_val * df_dir) >= 0.05 * theta_nom * theta_nom);
        if (switch_ok) {
          const bool armijo_ok =
              (df_dir < 0.0)
                  ? (f_try <= f_nom + opts_.armijo_eta * alpha_val * df_dir)
                  : (theta_nom <= theta_tol && f_try < f_nom);
          if (armijo_ok) {
            return true;
          }
        }
        // Infeasibility reduction (theta-type step) shrinks the funnel
        // envelope.
        if (theta_nom > 1e-12 &&
            theta_try <= (1.0 - 1e-4 * alpha_val) * theta_nom) {
          if (theta_nom > theta_tol) {
            contract_funnel(theta_try);
          }
          return true;
        }
        return false;
      };

      bool accepted = false;
      double alpha = 1.0;
      double best_cost = state.cost_nom;
      double best_extra = extra_nom;
      double best_def = state.def_nom;
      double best_vb = state.viol_box;
      double best_vnl = state.viol_nl;

      const bool is_final_rti_step =
          (opts_.globalization == GlobalizationMode::kNone) &&
          (iter + 1 == cfg.max_iterations) && (outer + 1 == outer_iters);
      if (is_final_rti_step) {
        BuildCandidate(x0, 1.0, lq_sol_);
        accepted = true;
        best_vb = ComputeStateBoundViolation(x_try_);
      }
      for (int ls_eval = 0;
           !accepted && ls_eval < opts_.line_search_max_evals &&
           alpha >= opts_.line_search_min_alpha;
           ++ls_eval) {
        BuildCandidate(x0, alpha, lq_sol_);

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
            const double extra_try = eval_penalty(step_mode, x_try_, u_try_);
            if (accept_candidate(cost_try, def_try, vb_try, vnl_try, extra_try,
                                 alpha)) {
              accepted = true;
              best_cost = cost_try;
              best_extra = extra_try;
              best_def = def_try;
              best_vb = vb_try;
              best_vnl = vnl_try;
              break;
            }

            // Up to max_soc_steps Second-Order Corrections (SOC) when full step
            // fails due to manifold curvature without cost blow-up: solve the
            // SAME factored Riccati system with accumulated RHS via
            // SolveWithFixedFactorization (cost O(N)).
            const double f_try = cost_try + extra_try;
            const double theta_try =
                def_try + vb_try + (soft_nl_in_obj ? 0.0 : vnl_try);
            if (ls_eval == 0 && opts_.max_soc_steps > 0 &&
                opts_.globalization != GlobalizationMode::kNone &&
                theta_try > theta_nom &&
                f_try <= f_nom + 0.2 * std::max(1.0, std::abs(f_nom))) {
              for (int k = 0; k < horizon_; ++k) {
                const auto idx = static_cast<std::size_t>(k);
                b_soc_saved_[idx] = lq_prob_.b[idx];
              }
              const bool soc_nl = lq_prob_.has_general_constraints;
              if (soc_nl) {
                for (int k = 0; k <= horizon_; ++k) {
                  const auto idx = static_cast<std::size_t>(k);
                  d_lb_soc_saved_[idx] = lq_prob_.d_lb[idx];
                  d_ub_soc_saved_[idx] = lq_prob_.d_ub[idx];
                }
              }
              for (int soc_step = 0; soc_step < opts_.max_soc_steps;
                   ++soc_step) {
                for (int k = 0; k < horizon_; ++k) {
                  const auto idx = static_cast<std::size_t>(k);
                  lq_prob_.b[idx].noalias() += defects_try_[idx];
                }
                if (soc_nl) {
                  constraints_.ApplySocBoundOffset(
                      t0, dt_, x_try_, u_try_,
                      (soc_step == 0) ? lq_sol_ : lq_sol_soc_, lq_prob_);
                }
                if (!lq_solver_.SolveWithFixedFactorization(lq_prob_,
                                                            lq_sol_soc_)) {
                  break;
                }
                BuildCandidate(x0, 1.0, lq_sol_soc_);
                double soc_cost = 0.0;
                double soc_def = 0.0;
                EvaluateTrajectories(t0, x_try_, u_try_, x_shoot_try_,
                                     defects_try_, &soc_cost, &soc_def);
                if (!std::isfinite(soc_cost) || !std::isfinite(soc_def)) {
                  break;
                }
                const double soc_vb = ComputeStateBoundViolation(x_try_);
                const double soc_vnl = has_nl ? constraints_.ComputeViolation(
                                                    t0, dt_, x_try_, u_try_)
                                              : 0.0;
                if (!std::isfinite(soc_vnl)) {
                  break;
                }
                const double soc_extra =
                    eval_penalty(step_mode, x_try_, u_try_);
                if (accept_candidate(soc_cost, soc_def, soc_vb, soc_vnl,
                                     soc_extra, 1.0)) {
                  lq_sol_.L.swap(lq_sol_soc_.L);
                  accepted = true;
                  best_cost = soc_cost;
                  best_extra = soc_extra;
                  best_def = soc_def;
                  best_vb = soc_vb;
                  best_vnl = soc_vnl;
                  break;
                }
              }
              for (int k = 0; k < horizon_; ++k) {
                const auto idx = static_cast<std::size_t>(k);
                lq_prob_.b[idx] = b_soc_saved_[idx];
              }
              if (soc_nl) {
                for (int k = 0; k <= horizon_; ++k) {
                  const auto idx = static_cast<std::size_t>(k);
                  lq_prob_.d_lb[idx] = d_lb_soc_saved_[idx];
                  lq_prob_.d_ub[idx] = d_ub_soc_saved_[idx];
                }
              }
              if (accepted) {
                break;
              }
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

        const double f_best = best_cost + best_extra;
        const double rel_improv =
            std::abs(f_nom - f_best) / std::max(1.0, std::abs(f_nom));
        state.cost_nom = best_cost;
        state.def_nom = best_def;
        state.viol_box = best_vb;
        state.viol_nl = best_vnl;
        ++res.iterations;

        if (lm_reg > 0.0) {
          const double decayed = lm_reg / opts_.lm_factor;
          lm_reg = (decayed < lm_floor) ? 0.0 : decayed;
        }

        if (cfg.stop_when_ineq_feasible) {
          const double ineq_viol =
              constraints_.ComputeInequalityViolation(t0, dt_, x_nom_, u_nom_);
          const double def_push_tol = std::max(1e-2, opts_.defect_tolerance);
          if ((ineq_viol <= opts_.constraint_tolerance &&
               state.def_nom <= def_push_tol &&
               state.viol_box <= feas_box_tol) ||
              (max_step < opts_.step_tolerance &&
               state.def_nom <= def_push_tol)) {
            break;
          }
        } else {
          const bool inner_feas_ok = (state.def_nom <= opts_.defect_tolerance &&
                                      state.viol_box <= feas_box_tol);
          const bool feas_ok =
              inner_feas_ok && (state.viol_nl <= opts_.constraint_tolerance);
          const bool converged_step =
              (rel_improv < opts_.cost_tolerance && max_step < 1e-2) ||
              (max_step < opts_.step_tolerance);
          if (feas_ok && converged_step) {
            res.converged = true;
            break;
          }
          if (cfg.constraint_mode == SqpConstraintMode::kAugmentedLagrangian &&
              step_mode == SqpConstraintMode::kAugmentedLagrangian &&
              inner_feas_ok && converged_step) {
            break;
          }
        }
      } else {
        lm_reg = (lm_reg > 0.0) ? (lm_reg * opts_.lm_factor) : lm_floor;
        ++res.iterations;
        if (lm_reg > opts_.lm_max) {
          break;
        }
      }
    }

    if (!has_nl || outer + 1 >= outer_iters || res.converged ||
        (state.def_nom <= opts_.defect_tolerance &&
         state.viol_box <= opts_.constraint_tolerance &&
         state.viol_nl <= opts_.constraint_tolerance)) {
      break;
    }
    if (cfg.constraint_mode == SqpConstraintMode::kAugmentedLagrangian) {
      constraints_.UpdateDuals(t0, dt_, al_rho, x_nom_, u_nom_);
      al_rho = std::min(opts_.al_rho_max, al_rho * opts_.al_rho_factor);
      lm_reg = 0.0;
    }
  }
}

GNMS::Result GNMS::Solve(const ConstVectorRef& x0, StateFeedbackPolicy& policy,
                         double t0) {
  if (horizon_ <= 0) {
    throw std::runtime_error("GNMS is unconfigured");
  }
  detail::CheckSize(x0, nx_, "x0");
  SyncWorkerCosts();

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
      (opts_.qp_backend != LQOCSolver::Backend::kRiccati) &&
      (opts_.qp_backend != LQOCSolver::Backend::kBoxRiccati);
  const SqpConstraintMode main_mode =
      (!has_nl || use_direct_qp) ? SqpConstraintMode::kHardDirect
                                 : SqpConstraintMode::kAugmentedLagrangian;

  for (auto& L : lq_sol_.L) {
    L.setZero();
  }
  if (has_nl) {
    constraints_.ResetDuals();
  }

  Result res;
  SqpPhaseState state;
  const bool run_push_phase =
      opts_.max_iterations > 0 &&
      opts_.inequality_globalization ==
          InequalityGlobalization::kSmoothL1ThenHard &&
      !opts_.IsRtiSingleStep() &&
      opts_.globalization != GlobalizationMode::kNone && use_direct_qp &&
      constraints_.HasInequalities() &&
      constraints_.ComputeInequalityViolation(t0, dt_, x_nom_, u_nom_) >
          opts_.constraint_tolerance;

  if (opts_.max_iterations == 0) {
    EvaluateTrajectories(t0, x_nom_, u_nom_, x_shoot_, defects_,
                         &state.cost_nom, &state.def_nom);
    state.viol_box = ComputeStateBoundViolation(x_nom_);
    state.viol_nl =
        has_nl ? constraints_.ComputeViolation(t0, dt_, x_nom_, u_nom_) : 0.0;
    res.initial_cost = state.cost_nom;
    res.initial_defect_l1 = state.def_nom;
  } else if (run_push_phase) {
    // Stage 1: drive initially violated inequalities toward feasibility using a
    // smooth-L1 penalty and state trust region before enforcing hard linear
    // inequalities.
    SqpPhaseConfig push_cfg;
    push_cfg.constraint_mode = SqpConstraintMode::kSmoothL1Push;
    push_cfg.max_iterations = opts_.inequality_push_max_iterations;
    push_cfg.trust_radius =
        std::min(opts_.dx_trust_radius, opts_.inequality_push_trust_radius);
    push_cfg.record_initial_metrics = true;
    push_cfg.stop_when_ineq_feasible = true;
    RunSqpPhase(x0, t0, push_cfg, state, res);

    // Stage 2: polish with hard-constrained GNMS from the feasible iterate.
    lq_solver_.ResetWarmStart();
    SqpPhaseConfig polish_cfg;
    polish_cfg.constraint_mode = main_mode;
    polish_cfg.max_iterations = opts_.max_iterations;
    polish_cfg.trust_radius = opts_.dx_trust_radius;
    polish_cfg.al_rho = opts_.al_rho_init;
    RunSqpPhase(x0, t0, polish_cfg, state, res);
  } else {
    SqpPhaseConfig main_cfg;
    main_cfg.constraint_mode = main_mode;
    main_cfg.max_iterations = opts_.max_iterations;
    main_cfg.outer_iterations =
        (has_nl && !use_direct_qp && !opts_.IsRtiSingleStep())
            ? std::max(1, opts_.al_max_iterations)
            : 1;
    main_cfg.trust_radius = opts_.dx_trust_radius;
    main_cfg.al_rho = opts_.al_rho_init;
    main_cfg.record_initial_metrics = true;
    RunSqpPhase(x0, t0, main_cfg, state, res);
  }

  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    if (!state.have_valid_qp) {
      lq_sol_.L[idx].setZero();
    }
    policy.SetTimeStep(k, t0 + static_cast<double>(k) * dt_, x_nom_[idx],
                       u_nom_[idx], lq_sol_.L[idx]);
  }
  res.final_cost = state.cost_nom;
  res.final_defect_l1 = state.def_nom;
  res.max_constraint_violation = state.viol_box + state.viol_nl;
  return res;
}

}  // namespace ct
