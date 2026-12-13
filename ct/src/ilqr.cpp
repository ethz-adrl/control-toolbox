#include "ct/ilqr.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ct {

namespace {

void SymmetrizeHessian(MatrixRef H) { H = 0.5 * (H + H.transpose()); }

}  // namespace

CostModel CostModel::Quadratic(const ConstMatrixRef& Q, const ConstMatrixRef& R,
                               const ConstMatrixRef& Qf,
                               const ConstVectorRef& x_ref,
                               const ConstVectorRef& u_ref,
                               const ConstMatrixRef& P) {
  detail::CheckSquare(Q, "Q");
  detail::CheckSquare(R, "R");
  const int nx = static_cast<int>(Q.rows());
  const int nu = static_cast<int>(R.rows());
  detail::CheckShape(Qf, nx, nx, "Qf");

  CostModel m;
  m.is_quadratic_ = true;
  m.nx_ = nx;
  m.nu_ = nu;
  m.Q_mat_ = 0.5 * (Q + Q.transpose());
  m.R_mat_ = 0.5 * (R + R.transpose());
  m.Qf_mat_ = 0.5 * (Qf + Qf.transpose());

  if (P.size() > 0) {
    detail::CheckShape(P, nu, nx, "P");
    m.P_mat_ = P;
    m.has_cross_term_ = true;
  } else {
    m.P_mat_ = Matrix::Zero(nu, nx);
    m.has_cross_term_ = false;
  }

  if (x_ref.size() > 0) {
    detail::CheckSize(x_ref, nx, "x_ref");
    m.x_ref_default_ = x_ref;
  } else {
    m.x_ref_default_ = Vector::Zero(nx);
  }
  m.x_ref_terminal_ = m.x_ref_default_;

  if (u_ref.size() > 0) {
    detail::CheckSize(u_ref, nu, "u_ref");
    m.u_ref_default_ = u_ref;
  } else {
    m.u_ref_default_ = Vector::Zero(nu);
  }

  m.dx_.resize(nx);
  m.du_.resize(nu);
  m.tmp_x_.resize(nx);
  m.tmp_u_.resize(nu);
  return m;
}

CostModel CostModel::Custom(int nx, int nu, StageCostFn stage_fn,
                            TerminalCostFn terminal_fn,
                            StageQuadFn stage_quad_fn,
                            TerminalQuadFn terminal_quad_fn, double fd_eps) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  if (!stage_fn || !terminal_fn) {
    throw std::invalid_argument(
        "Custom CostModel requires non-empty stage_fn and terminal_fn");
  }
  if (fd_eps <= 0.0) {
    throw std::invalid_argument("fd_eps must be > 0");
  }

  CostModel m;
  m.is_quadratic_ = false;
  m.nx_ = nx;
  m.nu_ = nu;
  m.stage_fn_ = std::move(stage_fn);
  m.terminal_fn_ = std::move(terminal_fn);
  m.stage_quad_fn_ = std::move(stage_quad_fn);
  m.terminal_quad_fn_ = std::move(terminal_quad_fn);
  m.fd_eps_ = fd_eps;
  m.x_pert_.resize(nx);
  m.u_pert_.resize(nu);
  return m;
}

void CostModel::Resize(int nx, int nu, int horizon) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  detail::CheckNonNegative(horizon, "horizon");
  nx_ = nx;
  nu_ = nu;
  dx_.resize(nx);
  du_.resize(nu);
  tmp_x_.resize(nx);
  tmp_u_.resize(nu);
  x_pert_.resize(nx);
  u_pert_.resize(nu);
}

void CostModel::SetReference(const ConstVectorRef& x_ref,
                             const ConstVectorRef& u_ref) {
  detail::CheckSize(x_ref, nx_, "x_ref");
  detail::CheckSize(u_ref, nu_, "u_ref");
  x_ref_default_ = x_ref;
  x_ref_terminal_ = x_ref;
  u_ref_default_ = u_ref;
  x_ref_traj_.clear();
  u_ref_traj_.clear();
}

void CostModel::SetTerminalReference(const ConstVectorRef& x_ref_terminal) {
  detail::CheckSize(x_ref_terminal, nx_, "x_ref_terminal");
  x_ref_terminal_ = x_ref_terminal;
}

void CostModel::SetTrajectoryReference(std::vector<Vector> x_ref,
                                       std::vector<Vector> u_ref) {
  if (x_ref.size() != u_ref.size() + 1 || u_ref.empty()) {
    throw std::invalid_argument(
        "SetTrajectoryReference expects x_ref.size() == u_ref.size() + 1");
  }
  for (const auto& x : x_ref) detail::CheckSize(x, nx_, "x_ref[k]");
  for (const auto& u : u_ref) detail::CheckSize(u, nu_, "u_ref[k]");
  x_ref_traj_ = std::move(x_ref);
  u_ref_traj_ = std::move(u_ref);
}

double CostModel::EvaluateStage(int stage, double t, const ConstVectorRef& x,
                                const ConstVectorRef& u) const {
  if (!is_quadratic_) {
    return stage_fn_(t, x, u);
  }
  const auto stage_idx = stage >= 0 ? static_cast<size_t>(stage) : 0u;
  const Vector& xr =
      (!x_ref_traj_.empty() && stage >= 0 && stage_idx < x_ref_traj_.size())
          ? x_ref_traj_[stage_idx]
          : x_ref_default_;
  const Vector& ur =
      (!u_ref_traj_.empty() && stage >= 0 && stage_idx < u_ref_traj_.size())
          ? u_ref_traj_[stage_idx]
          : u_ref_default_;
  dx_.noalias() = x - xr;
  du_.noalias() = u - ur;
  tmp_x_.noalias() = Q_mat_ * dx_;
  tmp_u_.noalias() = R_mat_ * du_;
  double val = 0.5 * dx_.dot(tmp_x_) + 0.5 * du_.dot(tmp_u_);
  if (has_cross_term_) {
    tmp_u_.noalias() = P_mat_ * dx_;
    val += du_.dot(tmp_u_);
  }
  return val;
}

double CostModel::EvaluateTerminal(double t, const ConstVectorRef& x) const {
  if (!is_quadratic_) {
    return terminal_fn_(t, x);
  }
  const Vector& xr =
      !x_ref_traj_.empty() ? x_ref_traj_.back() : x_ref_terminal_;
  dx_.noalias() = x - xr;
  tmp_x_.noalias() = Qf_mat_ * dx_;
  return 0.5 * dx_.dot(tmp_x_);
}

void CostModel::QuadraticizeStage(int stage, double t, const ConstVectorRef& x,
                                  const ConstVectorRef& u, MatrixRef Q,
                                  MatrixRef R, MatrixRef P, VectorRef q,
                                  VectorRef r) const {
  if (is_quadratic_) {
    const auto stage_idx = stage >= 0 ? static_cast<size_t>(stage) : 0u;
    const Vector& xr =
        (!x_ref_traj_.empty() && stage >= 0 && stage_idx < x_ref_traj_.size())
            ? x_ref_traj_[stage_idx]
            : x_ref_default_;
    const Vector& ur =
        (!u_ref_traj_.empty() && stage >= 0 && stage_idx < u_ref_traj_.size())
            ? u_ref_traj_[stage_idx]
            : u_ref_default_;
    dx_.noalias() = x - xr;
    du_.noalias() = u - ur;
    Q = Q_mat_;
    R = R_mat_;
    P = P_mat_;
    q.noalias() = Q_mat_ * dx_;
    r.noalias() = R_mat_ * du_;
    if (has_cross_term_) {
      q.noalias() += P_mat_.transpose() * du_;
      r.noalias() += P_mat_ * dx_;
    }
    return;
  }

  if (stage_quad_fn_) {
    stage_quad_fn_(t, x, u, Q, R, P, q, r);
    SymmetrizeHessian(Q);
    SymmetrizeHessian(R);
    return;
  }

  const double c0 = stage_fn_(t, x, u);
  x_pert_ = x;
  u_pert_ = u;
  Q.setZero();
  R.setZero();
  P.setZero();

  const double eps2 = std::max(1e-4, std::sqrt(fd_eps_) * 0.1);
  for (int i = 0; i < nx_; ++i) {
    const double h1 = fd_eps_ * std::max(1.0, std::abs(x(i)));
    x_pert_(i) = x(i) + h1;
    const double cp = stage_fn_(t, x_pert_, u);
    x_pert_(i) = x(i) - h1;
    const double cm = stage_fn_(t, x_pert_, u);
    q(i) = (cp - cm) / (2.0 * h1);

    const double h2 = eps2 * std::max(1.0, std::abs(x(i)));
    x_pert_(i) = x(i) + h2;
    const double cpp = stage_fn_(t, x_pert_, u);
    x_pert_(i) = x(i) - h2;
    const double cmm = stage_fn_(t, x_pert_, u);
    x_pert_(i) = x(i);
    Q(i, i) = (cpp - 2.0 * c0 + cmm) / (h2 * h2);

    for (int j = i + 1; j < nx_; ++j) {
      const double hj = eps2 * std::max(1.0, std::abs(x(j)));
      x_pert_(i) = x(i) + h2;
      x_pert_(j) = x(j) + hj;
      const double fpp = stage_fn_(t, x_pert_, u);
      x_pert_(j) = x(j) - hj;
      const double fpm = stage_fn_(t, x_pert_, u);
      x_pert_(i) = x(i) - h2;
      x_pert_(j) = x(j) + hj;
      const double fmp = stage_fn_(t, x_pert_, u);
      x_pert_(j) = x(j) - hj;
      const double fmm = stage_fn_(t, x_pert_, u);
      x_pert_(i) = x(i);
      x_pert_(j) = x(j);
      const double hij = (fpp - fpm - fmp + fmm) / (4.0 * h2 * hj);
      Q(i, j) = hij;
      Q(j, i) = hij;
    }
  }
  for (int i = 0; i < nu_; ++i) {
    const double h1 = fd_eps_ * std::max(1.0, std::abs(u(i)));
    u_pert_(i) = u(i) + h1;
    const double cp = stage_fn_(t, x, u_pert_);
    u_pert_(i) = u(i) - h1;
    const double cm = stage_fn_(t, x, u_pert_);
    r(i) = (cp - cm) / (2.0 * h1);

    const double h2 = eps2 * std::max(1.0, std::abs(u(i)));
    u_pert_(i) = u(i) + h2;
    const double cpp = stage_fn_(t, x, u_pert_);
    u_pert_(i) = u(i) - h2;
    const double cmm = stage_fn_(t, x, u_pert_);
    u_pert_(i) = u(i);
    R(i, i) = std::max(1e-6, (cpp - 2.0 * c0 + cmm) / (h2 * h2));

    for (int j = i + 1; j < nu_; ++j) {
      const double hj = eps2 * std::max(1.0, std::abs(u(j)));
      u_pert_(i) = u(i) + h2;
      u_pert_(j) = u(j) + hj;
      const double fpp = stage_fn_(t, x, u_pert_);
      u_pert_(j) = u(j) - hj;
      const double fpm = stage_fn_(t, x, u_pert_);
      u_pert_(i) = u(i) - h2;
      u_pert_(j) = u(j) + hj;
      const double fmp = stage_fn_(t, x, u_pert_);
      u_pert_(j) = u(j) - hj;
      const double fmm = stage_fn_(t, x, u_pert_);
      u_pert_(i) = u(i);
      u_pert_(j) = u(j);
      const double hij = (fpp - fpm - fmp + fmm) / (4.0 * h2 * hj);
      R(i, j) = hij;
      R(j, i) = hij;
    }
    for (int j = 0; j < nx_; ++j) {
      const double hj = eps2 * std::max(1.0, std::abs(x(j)));
      u_pert_(i) = u(i) + h2;
      x_pert_(j) = x(j) + hj;
      const double fpp = stage_fn_(t, x_pert_, u_pert_);
      x_pert_(j) = x(j) - hj;
      const double fpm = stage_fn_(t, x_pert_, u_pert_);
      u_pert_(i) = u(i) - h2;
      x_pert_(j) = x(j) + hj;
      const double fmp = stage_fn_(t, x_pert_, u_pert_);
      x_pert_(j) = x(j) - hj;
      const double fmm = stage_fn_(t, x_pert_, u_pert_);
      u_pert_(i) = u(i);
      x_pert_(j) = x(j);
      P(i, j) = (fpp - fpm - fmp + fmm) / (4.0 * h2 * hj);
    }
  }
}

void CostModel::QuadraticizeTerminal(double t, const ConstVectorRef& x,
                                     MatrixRef Qf, VectorRef qf) const {
  if (is_quadratic_) {
    const Vector& xr =
        !x_ref_traj_.empty() ? x_ref_traj_.back() : x_ref_terminal_;
    dx_.noalias() = x - xr;
    Qf = Qf_mat_;
    qf.noalias() = Qf_mat_ * dx_;
    return;
  }

  if (terminal_quad_fn_) {
    terminal_quad_fn_(t, x, Qf, qf);
    SymmetrizeHessian(Qf);
    return;
  }

  const double c0 = terminal_fn_(t, x);
  x_pert_ = x;
  Qf.setZero();
  const double eps2 = std::max(1e-4, std::sqrt(fd_eps_) * 0.1);
  for (int i = 0; i < nx_; ++i) {
    const double h1 = fd_eps_ * std::max(1.0, std::abs(x(i)));
    x_pert_(i) = x(i) + h1;
    const double cp = terminal_fn_(t, x_pert_);
    x_pert_(i) = x(i) - h1;
    const double cm = terminal_fn_(t, x_pert_);
    qf(i) = (cp - cm) / (2.0 * h1);

    const double h2 = eps2 * std::max(1.0, std::abs(x(i)));
    x_pert_(i) = x(i) + h2;
    const double cpp = terminal_fn_(t, x_pert_);
    x_pert_(i) = x(i) - h2;
    const double cmm = terminal_fn_(t, x_pert_);
    x_pert_(i) = x(i);
    Qf(i, i) = (cpp - 2.0 * c0 + cmm) / (h2 * h2);

    for (int j = i + 1; j < nx_; ++j) {
      const double hj = eps2 * std::max(1.0, std::abs(x(j)));
      x_pert_(i) = x(i) + h2;
      x_pert_(j) = x(j) + hj;
      const double fpp = terminal_fn_(t, x_pert_);
      x_pert_(j) = x(j) - hj;
      const double fpm = terminal_fn_(t, x_pert_);
      x_pert_(i) = x(i) - h2;
      x_pert_(j) = x(j) + hj;
      const double fmp = terminal_fn_(t, x_pert_);
      x_pert_(j) = x(j) - hj;
      const double fmm = terminal_fn_(t, x_pert_);
      x_pert_(i) = x(i);
      x_pert_(j) = x(j);
      const double hij = (fpp - fpm - fmp + fmm) / (4.0 * h2 * hj);
      Qf(i, j) = hij;
      Qf(j, i) = hij;
    }
  }
}

ILQR::ILQR(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt)
    : ILQR(std::move(dynamics), std::move(cost), horizon, dt, Options{}) {}

ILQR::ILQR(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
           const Options& opts) {
  Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
}

void ILQR::Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                     double dt, const Options& opts) {
  detail::CheckPositive(horizon, "horizon");
  if (dt <= 0.0) {
    throw std::invalid_argument("ILQR dt must be > 0");
  }
  if (dynamics.nx() != cost.nx() || dynamics.nu() != cost.nu()) {
    throw std::invalid_argument(
        "ILQR dynamics and cost dimensions do not match");
  }
  dynamics_ = std::move(dynamics);
  cost_ = std::move(cost);
  horizon_ = horizon;
  dt_ = dt;
  nx_ = dynamics_.nx();
  nu_ = dynamics_.nu();
  opts_ = opts;
  AllocateWorkspace();
}

void ILQR::AllocateWorkspace() {
  cost_.Resize(nx_, nu_, horizon_);
  lq_prob_.Resize(nx_, nu_, horizon_);
  lq_sol_.Resize(nx_, nu_, horizon_);
  lq_solver_.Resize(nx_, nu_, horizon_);

  LQOCSolver::Options lq_opts;
  lq_opts.backend = opts_.qp_backend;
  lq_opts.regularization = 0.0;
  lq_opts.hpipm_max_iter = opts_.hpipm_max_iter;
  lq_opts.hpipm_tol = opts_.hpipm_tol;
  lq_solver_.SetOptions(lq_opts);

  x_nom_.assign(horizon_ + 1, Vector::Zero(nx_));
  u_nom_.assign(horizon_, Vector::Zero(nu_));
  x_try_.assign(horizon_ + 1, Vector::Zero(nx_));
  u_try_.assign(horizon_, Vector::Zero(nu_));
  dx_scratch_.resize(nx_);
  u_lb_ = Vector::Constant(nu_, -std::numeric_limits<double>::infinity());
  u_ub_ = Vector::Constant(nu_, std::numeric_limits<double>::infinity());
  x_lb_ = Vector::Constant(nx_, -std::numeric_limits<double>::infinity());
  x_ub_ = Vector::Constant(nx_, std::numeric_limits<double>::infinity());
  has_u_bounds_ = false;
  has_x_bounds_ = false;
}

void ILQR::SetOptions(const Options& opts) {
  opts_ = opts;
  auto lq_opts = lq_solver_.options();
  lq_opts.backend = opts_.qp_backend;
  lq_opts.hpipm_max_iter = opts_.hpipm_max_iter;
  lq_opts.hpipm_tol = opts_.hpipm_tol;
  lq_solver_.SetOptions(lq_opts);
}

void ILQR::SetInputBounds(const ConstVectorRef& u_lb,
                          const ConstVectorRef& u_ub) {
  detail::CheckSize(u_lb, nu_, "u_lb");
  detail::CheckSize(u_ub, nu_, "u_ub");
  u_lb_ = u_lb;
  u_ub_ = u_ub;
  has_u_bounds_ = true;
}

void ILQR::SetStateBounds(const ConstVectorRef& x_lb,
                          const ConstVectorRef& x_ub) {
  detail::CheckSize(x_lb, nx_, "x_lb");
  detail::CheckSize(x_ub, nx_, "x_ub");
  x_lb_ = x_lb;
  x_ub_ = x_ub;
  has_x_bounds_ = true;
}

void ILQR::ClearBounds() {
  has_u_bounds_ = false;
  has_x_bounds_ = false;
  lq_prob_.ClearConstraints();
}

void ILQR::SetInitialGuess(const std::vector<Vector>& u_init) {
  if (u_init.size() != static_cast<size_t>(horizon_)) {
    throw std::invalid_argument("u_init size must match horizon");
  }
  for (int k = 0; k < horizon_; ++k) {
    detail::CheckSize(u_init[k], nu_, "u_init[k]");
    u_nom_[k] = u_init[k];
  }
}

void ILQR::SetConstantInitialGuess(const ConstVectorRef& u_init) {
  detail::CheckSize(u_init, nu_, "u_init");
  for (int k = 0; k < horizon_; ++k) {
    u_nom_[k] = u_init;
  }
}

void ILQR::ShiftWarmStart(int shift_steps) {
  if (shift_steps <= 0) {
    return;
  }
  if (shift_steps >= horizon_) {
    for (int k = 0; k < horizon_ - 1; ++k) {
      u_nom_[k] = u_nom_.back();
    }
    return;
  }
  for (int k = 0; k < horizon_ - shift_steps; ++k) {
    u_nom_[k] = u_nom_[k + shift_steps];
  }
  for (int k = horizon_ - shift_steps; k < horizon_; ++k) {
    u_nom_[k] = u_nom_[horizon_ - shift_steps - 1];
  }
}

double ILQR::ComputeStateBoundViolation(
    const std::vector<Vector>& x_traj) const {
  if (!has_x_bounds_) {
    return 0.0;
  }
  double viol = 0.0;
  for (int k = 1; k <= horizon_; ++k) {
    for (int i = 0; i < nx_; ++i) {
      if (x_traj[k](i) < x_lb_(i)) {
        viol += x_lb_(i) - x_traj[k](i);
      } else if (x_traj[k](i) > x_ub_(i)) {
        viol += x_traj[k](i) - x_ub_(i);
      }
    }
  }
  return viol;
}

void ILQR::ClampInput(VectorRef u) const {
  if (!has_u_bounds_) {
    return;
  }
  for (int i = 0; i < nu_; ++i) {
    u(i) = std::clamp(u(i), u_lb_(i), u_ub_(i));
  }
}

double ILQR::RolloutNominal(const ConstVectorRef& x0, double t0) {
  x_nom_[0] = x0;
  double total_cost = 0.0;
  for (int k = 0; k < horizon_; ++k) {
    const double t_k = t0 + static_cast<double>(k) * dt_;
    ClampInput(u_nom_[k]);
    total_cost += cost_.EvaluateStage(k, t_k, x_nom_[k], u_nom_[k]);
    dynamics_.Evaluate(t_k, x_nom_[k], u_nom_[k], x_nom_[k + 1]);
  }
  const double t_N = t0 + static_cast<double>(horizon_) * dt_;
  total_cost += cost_.EvaluateTerminal(t_N, x_nom_[horizon_]);
  return total_cost;
}

double ILQR::RolloutCandidate(const ConstVectorRef& x0, double t0,
                              double alpha) {
  x_try_[0] = x0;
  double total_cost = 0.0;
  for (int k = 0; k < horizon_; ++k) {
    const double t_k = t0 + static_cast<double>(k) * dt_;
    dx_scratch_.noalias() = x_try_[k] - x_nom_[k];
    u_try_[k] = u_nom_[k];
    u_try_[k].noalias() += alpha * lq_sol_.lv[k];
    u_try_[k].noalias() += lq_sol_.L[k] * dx_scratch_;
    ClampInput(u_try_[k]);
    total_cost += cost_.EvaluateStage(k, t_k, x_try_[k], u_try_[k]);
    dynamics_.Evaluate(t_k, x_try_[k], u_try_[k], x_try_[k + 1]);
    if (!x_try_[k + 1].allFinite()) {
      return std::numeric_limits<double>::infinity();
    }
  }
  const double t_N = t0 + static_cast<double>(horizon_) * dt_;
  total_cost += cost_.EvaluateTerminal(t_N, x_try_[horizon_]);
  return std::isfinite(total_cost) ? total_cost
                                   : std::numeric_limits<double>::infinity();
}

ILQR::Result ILQR::Solve(const ConstVectorRef& x0, StateFeedbackPolicy& policy,
                         double t0) {
  if (horizon_ <= 0) {
    throw std::runtime_error("ILQR is unconfigured");
  }
  detail::CheckSize(x0, nx_, "x0");

  if (policy.nx() != nx_ || policy.nu() != nu_ ||
      policy.num_steps() != horizon_) {
    policy.Resize(nx_, nu_, horizon_);
  }

  Result res;
  double cost_nom = RolloutNominal(x0, t0);
  double viol_nom = ComputeStateBoundViolation(x_nom_);
  res.initial_cost = cost_nom;
  res.final_cost = cost_nom;
  for (auto& L : lq_sol_.L) {
    L.setZero();
  }
  bool have_valid_qp = false;
  double lm_reg = 0.0;
  const double lm_floor = std::max(opts_.lm_init, 1e-6);

  for (int iter = 0; iter < opts_.max_iterations; ++iter) {
    lq_prob_.has_u_bounds = has_u_bounds_;
    lq_prob_.has_x_bounds = has_x_bounds_;
    for (int k = 0; k < horizon_; ++k) {
      const double t_k = t0 + static_cast<double>(k) * dt_;
      dynamics_.LinearizeAt(t_k, x_nom_[k], u_nom_[k], x_nom_[k + 1],
                            lq_prob_.A[k], lq_prob_.B[k]);
      lq_prob_.b[k].setZero();
      cost_.QuadraticizeStage(k, t_k, x_nom_[k], u_nom_[k], lq_prob_.Q[k],
                              lq_prob_.R[k], lq_prob_.P[k], lq_prob_.q[k],
                              lq_prob_.r[k]);
      if (has_u_bounds_) {
        lq_prob_.du_lb[k].noalias() = u_lb_ - u_nom_[k];
        lq_prob_.du_ub[k].noalias() = u_ub_ - u_nom_[k];
      }
      if (has_x_bounds_ && k > 0) {
        lq_prob_.dx_lb[k].noalias() = x_lb_ - x_nom_[k];
        lq_prob_.dx_ub[k].noalias() = x_ub_ - x_nom_[k];
      }
    }
    const double t_N = t0 + static_cast<double>(horizon_) * dt_;
    cost_.QuadraticizeTerminal(t_N, x_nom_[horizon_], lq_prob_.Q[horizon_],
                               lq_prob_.q[horizon_]);
    if (has_x_bounds_) {
      lq_prob_.dx_lb[horizon_].noalias() = x_lb_ - x_nom_[horizon_];
      lq_prob_.dx_ub[horizon_].noalias() = x_ub_ - x_nom_[horizon_];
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
    if (!lq_ok) {
      break;
    }

    double max_du = 0.0;
    for (int k = 0; k < horizon_; ++k) {
      max_du = std::max(max_du, lq_sol_.du[k].lpNorm<Eigen::Infinity>());
    }
    res.final_step_norm = max_du;
    if (max_du < opts_.step_tolerance && viol_nom <= 1e-6) {
      res.converged = true;
      res.iterations = iter;
      break;
    }

    constexpr double kStatePenalty = 1e4;
    const double merit_nom = cost_nom + kStatePenalty * viol_nom;
    bool accepted = false;
    double alpha = 1.0;
    double best_cost = cost_nom;
    double best_viol = viol_nom;
    while (alpha >= opts_.line_search_min_alpha) {
      const double cost_try = RolloutCandidate(x0, t0, alpha);
      if (std::isfinite(cost_try)) {
        const double viol_try = ComputeStateBoundViolation(x_try_);
        const double merit_try = cost_try + kStatePenalty * viol_try;
        const bool improved =
            has_x_bounds_ ? (merit_try < merit_nom) : (cost_try < cost_nom);
        if (improved) {
          accepted = true;
          best_cost = cost_try;
          best_viol = viol_try;
          break;
        }
      }
      alpha *= opts_.line_search_decay;
    }

    if (accepted) {
      x_nom_.swap(x_try_);
      u_nom_.swap(u_try_);
      const double rel_improv =
          (cost_nom - best_cost) / std::max(1.0, std::abs(cost_nom));
      cost_nom = best_cost;
      viol_nom = best_viol;
      res.final_cost = cost_nom;
      res.iterations = iter + 1;
      if (lm_reg > 0.0) {
        const double decayed = lm_reg / opts_.lm_factor;
        lm_reg = (decayed < lm_floor) ? 0.0 : decayed;
      }

      if (rel_improv >= 0.0 && rel_improv < opts_.cost_tolerance &&
          viol_nom <= 1e-6) {
        res.converged = true;
        break;
      }
    } else {
      lm_reg = (lm_reg > 0.0) ? (lm_reg * opts_.lm_factor) : lm_floor;
      res.iterations = iter + 1;
      if (lm_reg > opts_.lm_max) {
        break;
      }
    }
  }

  for (int k = 0; k < horizon_; ++k) {
    if (!have_valid_qp) {
      lq_sol_.L[k].setZero();
    }
    policy.SetTimeStep(k, t0 + static_cast<double>(k) * dt_, x_nom_[k],
                       u_nom_[k], lq_sol_.L[k]);
  }
  res.final_cost = cost_nom;
  return res;
}

}  // namespace ct
