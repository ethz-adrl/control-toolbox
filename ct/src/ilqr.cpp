#include "ct/ilqr.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ct {

namespace {

void SymmetrizeHessian(MatrixRef H) { detail::SymmetrizeInPlace(H); }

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

CostModel CostModel::Composite(int nx, int nu) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  CostModel m;
  m.is_quadratic_ = false;
  m.is_composite_ = true;
  m.Resize(nx, nu, 0);
  return m;
}

void CostModel::UpgradeQuadraticToComposite() {
  if (!x_ref_traj_.empty() || !u_ref_traj_.empty()) {
    throw std::logic_error(
        "Cannot upgrade CostModel with SetTrajectoryReference() to Composite; "
        "use CostTerm::QuadraticTimeVarying");
  }
  const Matrix P_opt = has_cross_term_ ? P_mat_ : Matrix();
  CostTerm stage_base = CostTerm::Quadratic(Q_mat_, R_mat_, x_ref_default_,
                                            u_ref_default_, P_opt, Matrix());
  CostTerm term_base = CostTerm::Quadratic(Q_mat_, R_mat_, x_ref_terminal_,
                                           u_ref_default_, P_opt, Qf_mat_);
  is_quadratic_ = false;
  is_composite_ = true;
  Resize(nx_, nu_, 0);
  stage_terms_.push_back(ActiveTerm{.term = std::move(stage_base),
                                    .activation = TimeActivation::Constant()});
  terminal_terms_.push_back(ActiveTerm{
      .term = std::move(term_base), .activation = TimeActivation::Constant()});
}

void CostModel::AddStageTerm(CostTerm term, TimeActivation activation) {
  if (!is_composite_) {
    if (nx_ <= 0 || nu_ <= 0) {
      throw std::runtime_error(
          "CostModel must be initialized with Composite(nx, nu) before "
          "AddStageTerm");
    }
    if (is_quadratic_) {
      UpgradeQuadraticToComposite();
    } else {
      throw std::runtime_error(
          "Cannot add composite terms to CostModel::Custom");
    }
  }
  if (term.nx() != 0 && term.nx() != nx_) {
    throw std::invalid_argument("Stage CostTerm nx mismatch");
  }
  if (term.nu() != 0 && term.nu() != nu_) {
    throw std::invalid_argument("Stage CostTerm nu mismatch");
  }
  stage_terms_.push_back(
      ActiveTerm{.term = std::move(term), .activation = std::move(activation)});
}

void CostModel::AddTerminalTerm(CostTerm term, TimeActivation activation) {
  if (!is_composite_) {
    if (nx_ <= 0 || nu_ <= 0) {
      throw std::runtime_error(
          "CostModel must be initialized with Composite(nx, nu) before "
          "AddTerminalTerm");
    }
    if (is_quadratic_) {
      UpgradeQuadraticToComposite();
    } else {
      throw std::runtime_error(
          "Cannot add composite terms to CostModel::Custom");
    }
  }
  if (term.nx() != nx_) {
    throw std::invalid_argument("Terminal CostTerm nx mismatch");
  }
  terminal_terms_.push_back(
      ActiveTerm{.term = std::move(term), .activation = std::move(activation)});
}

void CostModel::ClearTerms() {
  stage_terms_.clear();
  terminal_terms_.clear();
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
  tmp_Q_.resize(nx, nx);
  tmp_R_.resize(nu, nu);
  tmp_P_.resize(nu, nx);
  tmp_q_.resize(nx);
  tmp_r_.resize(nu);
  tmp_Qf_.resize(nx, nx);
  tmp_qf_.resize(nx);
}

void CostModel::SetReference(const ConstVectorRef& x_ref,
                             const ConstVectorRef& u_ref) {
  if (is_composite_) {
    throw std::logic_error(
        "CostModel::SetReference is only for CostModel::Quadratic; use "
        "CostTerm::QuadraticTimeVarying or ClearTerms() on Composite models");
  }
  detail::CheckSize(x_ref, nx_, "x_ref");
  detail::CheckSize(u_ref, nu_, "u_ref");
  x_ref_default_ = x_ref;
  x_ref_terminal_ = x_ref;
  u_ref_default_ = u_ref;
  x_ref_traj_.clear();
  u_ref_traj_.clear();
}

void CostModel::SetTerminalReference(const ConstVectorRef& x_ref_terminal) {
  if (is_composite_) {
    throw std::logic_error(
        "CostModel::SetTerminalReference is only for CostModel::Quadratic; use "
        "AddTerminalTerm on Composite models");
  }
  detail::CheckSize(x_ref_terminal, nx_, "x_ref_terminal");
  x_ref_terminal_ = x_ref_terminal;
}

void CostModel::SetTrajectoryReference(std::vector<Vector> x_ref,
                                       std::vector<Vector> u_ref) {
  if (is_composite_) {
    throw std::logic_error(
        "CostModel::SetTrajectoryReference is only for CostModel::Quadratic; "
        "use CostTerm::QuadraticTimeVarying on Composite models");
  }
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
  if (is_composite_) {
    double total = 0.0;
    for (const auto& entry : stage_terms_) {
      const double w = entry.activation.Eval(t);
      if (w != 0.0) {
        total += w * entry.term.EvaluateStage(t, x, u);
      }
    }
    return total;
  }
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
  if (is_composite_) {
    double total = 0.0;
    for (const auto& entry : terminal_terms_) {
      const double w = entry.activation.Eval(t);
      if (w != 0.0) {
        total += w * entry.term.EvaluateTerminal(t, x);
      }
    }
    return total;
  }
  if (!is_quadratic_) {
    return terminal_fn_(t, x);
  }
  const Vector& xr =
      !x_ref_traj_.empty() ? x_ref_traj_.back() : x_ref_terminal_;
  dx_.noalias() = x - xr;
  tmp_x_.noalias() = Qf_mat_ * dx_;
  return 0.5 * dx_.dot(tmp_x_);
}

// Builds the second-order Taylor expansion of stage cost l(x, u) about (x, u):
//   l(x + dx, u + du) ~= l0 + q^T dx + r^T du
//                        + 0.5 dx^T Q dx + 0.5 du^T R du + du^T P dx
// Note P has shape (nu, nx). Composite models accumulate active CostTerms
// weighted by TimeActivation::Eval(t); generic Custom callbacks fall back to
// central finite differences.
void CostModel::QuadraticizeStage(int stage, double t, const ConstVectorRef& x,
                                  const ConstVectorRef& u, MatrixRef Q,
                                  MatrixRef R, MatrixRef P, VectorRef q,
                                  VectorRef r) const {
  if (is_composite_) {
    Q.setZero();
    R.setZero();
    P.setZero();
    q.setZero();
    r.setZero();
    for (const auto& entry : stage_terms_) {
      const double w = entry.activation.Eval(t);
      if (w == 0.0) {
        continue;
      }
      entry.term.QuadraticizeStage(t, x, u, MatrixRef(tmp_Q_),
                                   MatrixRef(tmp_R_), MatrixRef(tmp_P_),
                                   VectorRef(tmp_q_), VectorRef(tmp_r_));
      tmp_Q_ *= w;
      tmp_R_ *= w;
      tmp_P_ *= w;
      tmp_q_ *= w;
      tmp_r_ *= w;
      Q.noalias() += tmp_Q_;
      R.noalias() += tmp_R_;
      P.noalias() += tmp_P_;
      q.noalias() += tmp_q_;
      r.noalias() += tmp_r_;
    }
    SymmetrizeHessian(Q);
    SymmetrizeHessian(R);
    return;
  }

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

  // Second derivatives amplify rounding noise by 1/h^2, so use a coarser
  // step eps2 ~= 0.1 * sqrt(fd_eps) for Hessians while keeping fd_eps_ for
  // first-order central gradients. Floor R(i, i) >= 1e-6 so backward sweeps
  // stay strictly positive definite.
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
  if (is_composite_) {
    Qf.setZero();
    qf.setZero();
    for (const auto& entry : terminal_terms_) {
      const double w = entry.activation.Eval(t);
      if (w == 0.0) {
        continue;
      }
      entry.term.QuadraticizeTerminal(t, x, MatrixRef(tmp_Qf_),
                                      VectorRef(tmp_qf_));
      tmp_Qf_ *= w;
      tmp_qf_ *= w;
      Qf.noalias() += tmp_Qf_;
      qf.noalias() += tmp_qf_;
    }
    SymmetrizeHessian(Qf);
    return;
  }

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
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("ILQR dt must be finite and > 0");
  }
  if (dynamics.nx() != cost.nx() || dynamics.nu() != cost.nu()) {
    throw std::invalid_argument(
        "ILQR dynamics and cost dimensions do not match");
  }
  SetOptions(opts);
  dynamics_ = std::move(dynamics);
  cost_ = std::move(cost);
  horizon_ = horizon;
  dt_ = dt;
  nx_ = dynamics_.nx();
  nu_ = dynamics_.nu();
  constraints_.Clear();
  AllocateWorkspace();
}

void ILQR::ResizeConstraintWorkspace() {
  if (horizon_ <= 0) {
    return;
  }
  const int max_ng = constraints_.max_ng();
  if (nx_ > 0 && nu_ > 0) {
    constraints_.Resize(nx_, nu_, horizon_);
  }
  lq_prob_.Resize(nx_, nu_, horizon_, max_ng);
  lq_solver_.Resize(nx_, nu_, horizon_, max_ng);
  lq_solver_.ResetWarmStart();
}

void ILQR::AllocateWorkspace() {
  cost_.Resize(nx_, nu_, horizon_);
  const int max_ng = constraints_.max_ng();
  if (horizon_ > 0 && nx_ > 0 && nu_ > 0) {
    constraints_.Resize(nx_, nu_, horizon_);
  }
  lq_prob_.Resize(nx_, nu_, horizon_, max_ng);
  lq_sol_.Resize(nx_, nu_, horizon_);
  lq_solver_.Resize(nx_, nu_, horizon_, max_ng);

  LQOCSolver::Options lq_opts;
  lq_opts.backend = opts_.qp_backend;
  lq_opts.regularization = 0.0;
  lq_opts.hpipm_max_iter = opts_.hpipm_max_iter;
  lq_opts.hpipm_tol = opts_.hpipm_tol;
  lq_opts.hpipm_warm_start = opts_.hpipm_warm_start;
  lq_opts.soft_x_bounds = opts_.soft_x_bounds;
  lq_opts.x_slack_l1 = opts_.x_slack_l1;
  lq_opts.x_slack_l2 = opts_.x_slack_l2;
  lq_solver_.SetOptions(lq_opts);

  const auto h_sz = static_cast<std::size_t>(horizon_);
  x_nom_.assign(h_sz + 1, Vector::Zero(nx_));
  u_nom_.assign(h_sz, Vector::Zero(nu_));
  x_try_.assign(h_sz + 1, Vector::Zero(nx_));
  u_try_.assign(h_sz, Vector::Zero(nu_));
  dx_scratch_.resize(nx_);
  u_lb_ = Vector::Constant(nu_, -std::numeric_limits<double>::infinity());
  u_ub_ = Vector::Constant(nu_, std::numeric_limits<double>::infinity());
  x_lb_ = Vector::Constant(nx_, -std::numeric_limits<double>::infinity());
  x_ub_ = Vector::Constant(nx_, std::numeric_limits<double>::infinity());
  has_u_bounds_ = false;
  has_x_bounds_ = false;
}

void ILQR::SetOptions(const Options& opts) {
  if (opts.max_iterations <= 0 || !(opts.cost_tolerance >= 0.0) ||
      !std::isfinite(opts.cost_tolerance) || !(opts.step_tolerance >= 0.0) ||
      !std::isfinite(opts.step_tolerance) ||
      !(opts.line_search_min_alpha > 0.0) ||
      !std::isfinite(opts.line_search_min_alpha) ||
      !(opts.line_search_decay > 0.0) || !(opts.line_search_decay < 1.0) ||
      !(opts.lm_init > 0.0) || !std::isfinite(opts.lm_init) ||
      !(opts.lm_factor > 1.0) || !std::isfinite(opts.lm_factor) ||
      !(opts.lm_max >= opts.lm_init) || !std::isfinite(opts.lm_max) ||
      !(opts.constraint_tolerance >= 0.0) ||
      !std::isfinite(opts.constraint_tolerance) || !(opts.al_rho_init > 0.0) ||
      !std::isfinite(opts.al_rho_init) || !(opts.al_rho_factor >= 1.0) ||
      !std::isfinite(opts.al_rho_factor) ||
      !(opts.al_rho_max >= opts.al_rho_init) ||
      !std::isfinite(opts.al_rho_max) || opts.al_max_outer_iters <= 0 ||
      opts.hpipm_max_iter <= 0 || !(opts.hpipm_tol > 0.0) ||
      !std::isfinite(opts.hpipm_tol) || !(opts.x_slack_l1 >= 0.0) ||
      !std::isfinite(opts.x_slack_l1) || !(opts.x_slack_l2 >= 0.0) ||
      !std::isfinite(opts.x_slack_l2)) {
    throw std::invalid_argument("Invalid ILQR solver options");
  }
  opts_ = opts;
  auto lq_opts = lq_solver_.options();
  lq_opts.backend = opts_.qp_backend;
  lq_opts.hpipm_max_iter = opts_.hpipm_max_iter;
  lq_opts.hpipm_tol = opts_.hpipm_tol;
  lq_opts.hpipm_warm_start = opts_.hpipm_warm_start;
  lq_opts.soft_x_bounds = opts_.soft_x_bounds;
  lq_opts.x_slack_l1 = opts_.x_slack_l1;
  lq_opts.x_slack_l2 = opts_.x_slack_l2;
  lq_solver_.SetOptions(lq_opts);
}

void ILQR::SetInputBounds(const ConstVectorRef& u_lb,
                          const ConstVectorRef& u_ub) {
  detail::CheckBounds(u_lb, u_ub, nu_, "u");
  u_lb_.noalias() = u_lb;
  u_ub_.noalias() = u_ub;
  has_u_bounds_ = true;
}

void ILQR::SetStateBounds(const ConstVectorRef& x_lb,
                          const ConstVectorRef& x_ub) {
  detail::CheckBounds(x_lb, x_ub, nx_, "x");
  x_lb_.noalias() = x_lb;
  x_ub_.noalias() = x_ub;
  has_x_bounds_ = true;
}

void ILQR::ClearBounds() {
  has_u_bounds_ = false;
  has_x_bounds_ = false;
  lq_prob_.ClearConstraints();
  lq_solver_.ResetWarmStart();
}

void ILQR::AddPathConstraint(int ng, StageConstraintFn eval_fn,
                             const ConstVectorRef& lb, const ConstVectorRef& ub,
                             StageConstraintJacFn jac_fn, double fd_eps) {
  constraints_.AddPathConstraint(ng, std::move(eval_fn), lb, ub,
                                 std::move(jac_fn), fd_eps);
  ResizeConstraintWorkspace();
}

void ILQR::AddTerminalConstraint(int ng, TerminalConstraintFn eval_fn,
                                 const ConstVectorRef& lb,
                                 const ConstVectorRef& ub,
                                 TerminalConstraintJacFn jac_fn,
                                 double fd_eps) {
  constraints_.AddTerminalConstraint(ng, std::move(eval_fn), lb, ub,
                                     std::move(jac_fn), fd_eps);
  ResizeConstraintWorkspace();
}

void ILQR::ClearConstraints() {
  constraints_.Clear();
  ResizeConstraintWorkspace();
}

void ILQR::SetInitialGuess(const std::vector<Vector>& u_init) {
  const auto h_sz = static_cast<std::size_t>(horizon_);
  if (u_init.size() != h_sz) {
    throw std::invalid_argument("u_init size must match horizon");
  }
  for (std::size_t k = 0; k < h_sz; ++k) {
    detail::CheckSize(u_init[k], nu_, "u_init[k]");
    u_nom_[k] = u_init[k];
  }
  lq_solver_.ResetWarmStart();
}

void ILQR::SetConstantInitialGuess(const ConstVectorRef& u_init) {
  detail::CheckSize(u_init, nu_, "u_init");
  const auto h_sz = static_cast<std::size_t>(horizon_);
  for (std::size_t k = 0; k < h_sz; ++k) {
    u_nom_[k].noalias() = u_init;
  }
  lq_solver_.ResetWarmStart();
}

// Shifts the open-loop nominal control sequence forward by `shift_steps` for
// receding-horizon MPC warm-starting, duplicating the final control on the
// newly exposed tail steps, and shifts HPIPM primal/dual caches in lockstep.
void ILQR::ShiftWarmStart(int shift_steps) {
  if (horizon_ <= 0 || shift_steps <= 0) {
    return;
  }
  lq_solver_.ShiftWarmStart(shift_steps);
  const auto h_sz = static_cast<std::size_t>(horizon_);
  const auto s_sz = static_cast<std::size_t>(shift_steps);
  if (shift_steps >= horizon_) {
    for (std::size_t k = 0; k < h_sz - 1; ++k) {
      u_nom_[k] = u_nom_.back();
    }
    return;
  }
  for (std::size_t k = 0; k < h_sz - s_sz; ++k) {
    u_nom_[k] = u_nom_[k + s_sz];
  }
  for (std::size_t k = h_sz - s_sz; k < h_sz; ++k) {
    u_nom_[k] = u_nom_[h_sz - s_sz - 1];
  }
}

double ILQR::ComputeStateBoundViolation(
    const std::vector<Vector>& x_traj) const {
  if (!has_x_bounds_) {
    return 0.0;
  }
  double viol = 0.0;
  const auto h_sz = static_cast<std::size_t>(horizon_);
  for (std::size_t k = 1; k <= h_sz; ++k) {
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

// Integrates the current nominal control sequence u_nom_ forward from x0 to
// produce a dynamically feasible reference trajectory x_nom_ and total cost.
double ILQR::RolloutNominal(const ConstVectorRef& x0, double t0) {
  x_nom_[0] = x0;
  double total_cost = 0.0;
  for (int k = 0; k < horizon_; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    const double t_k = t0 + static_cast<double>(k) * dt_;
    ClampInput(u_nom_[uk]);
    total_cost += cost_.EvaluateStage(k, t_k, x_nom_[uk], u_nom_[uk]);
    dynamics_.Evaluate(t_k, x_nom_[uk], u_nom_[uk], x_nom_[uk + 1]);
  }
  const double t_N = t0 + static_cast<double>(horizon_) * dt_;
  total_cost +=
      cost_.EvaluateTerminal(t_N, x_nom_[static_cast<std::size_t>(horizon_)]);
  return total_cost;
}

// Nonlinear closed-loop forward pass for step size alpha in (0, 1]:
//   u_try[k] = clamp(u_nom[k] + alpha * lv[k] + L[k] * (x_try[k] - x_nom[k]))
// Applying feedback L[k] around the linearized state deviation keeps the
// closed-loop rollout stabilized even for open-loop unstable systems.
double ILQR::RolloutCandidate(const ConstVectorRef& x0, double t0,
                              double alpha) {
  x_try_[0] = x0;
  double total_cost = 0.0;
  for (int k = 0; k < horizon_; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    const double t_k = t0 + static_cast<double>(k) * dt_;
    dx_scratch_.noalias() = x_try_[uk] - x_nom_[uk];
    u_try_[uk] = u_nom_[uk];
    u_try_[uk].noalias() += alpha * lq_sol_.lv[uk];
    u_try_[uk].noalias() += lq_sol_.L[uk] * dx_scratch_;
    ClampInput(u_try_[uk]);
    total_cost += cost_.EvaluateStage(k, t_k, x_try_[uk], u_try_[uk]);
    dynamics_.Evaluate(t_k, x_try_[uk], u_try_[uk], x_try_[uk + 1]);
    if (!x_try_[uk + 1].allFinite()) {
      return std::numeric_limits<double>::infinity();
    }
  }
  const double t_N = t0 + static_cast<double>(horizon_) * dt_;
  total_cost +=
      cost_.EvaluateTerminal(t_N, x_try_[static_cast<std::size_t>(horizon_)]);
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

  // Path/terminal constraints take one of two paths:
  //   1) Direct SQP-style linearized inequality constraints in HPIPM
  //      (`use_direct_qp == true`, single outer loop), or
  //   2) Augmented Lagrangian (`outer_iters > 1`) when HPIPM is disabled or
  //      the plain Riccati backend is selected.
  const bool has_nl = !constraints_.empty();
  const bool can_direct_qp =
      LQOCSolver::HasHpipmSupport() &&
      (opts_.qp_backend != LQOCSolver::Backend::kRiccati) &&
      (opts_.qp_backend != LQOCSolver::Backend::kBoxRiccati);
  const bool use_direct_qp = has_nl && can_direct_qp;
  const int outer_iters =
      ((has_nl && !use_direct_qp) || (has_x_bounds_ && !can_direct_qp))
          ? std::max(1, opts_.al_max_outer_iters)
          : 1;

  Result res;
  double cost_nom = RolloutNominal(x0, t0);
  double viol_box = ComputeStateBoundViolation(x_nom_);
  double viol_nl =
      has_nl ? constraints_.ComputeViolation(t0, dt_, x_nom_, u_nom_) : 0.0;
  double viol_nom = viol_box + viol_nl;
  res.initial_cost = cost_nom;
  res.final_cost = cost_nom;
  res.max_constraint_violation = viol_nom;
  for (auto& L : lq_sol_.L) {
    L.setZero();
  }
  if (has_nl) {
    constraints_.ResetDuals();
  }

  // Start with lm_reg = 0 so quadratic/LTI problems take an undamped exact
  // Gauss-Newton/Riccati step on iteration 0 and converge in 1 iteration;
  // damping only turns on when the LQ step fails or line search rejects.
  bool have_valid_qp = false;
  double lm_reg = 0.0;
  const double lm_floor = std::max(opts_.lm_init, 1e-6);
  double al_rho = opts_.al_rho_init;
  int total_iters = 0;

  // State-box quadratic penalty helper used when linearized state-bounded QPs
  // hit IPM iteration caps or infeasibility.
  auto add_box_penalty_quad = [&](double rho, const ConstVectorRef& x_k,
                                  MatrixRef Q_k, VectorRef q_k) {
    if (!has_x_bounds_) {
      return;
    }
    for (int i = 0; i < nx_; ++i) {
      if (std::isfinite(x_ub_(i)) && x_k(i) > x_ub_(i)) {
        const double e = x_k(i) - x_ub_(i);
        q_k(i) += rho * e;
        Q_k(i, i) += rho;
      } else if (std::isfinite(x_lb_(i)) && x_k(i) < x_lb_(i)) {
        const double e = x_k(i) - x_lb_(i);
        q_k(i) += rho * e;
        Q_k(i, i) += rho;
      }
    }
  };

  for (int outer = 0; outer < outer_iters; ++outer) {
    bool used_xbox_al = has_x_bounds_ && !can_direct_qp;

    for (int iter = 0; iter < opts_.max_iterations; ++iter) {
      bool force_al_step = has_nl && !use_direct_qp;
      bool force_xbox_al = has_x_bounds_ && !can_direct_qp;
      // --- Phase 1: Linearize dynamics and quadraticize costs along x_nom ---
      // Because x_nom_ is obtained from forward integration, shooting defects
      // vanish (b_k = 0). Box bounds are shifted to perturbation coords:
      //   du_lb = u_lb - u_nom,  du_ub = u_ub - u_nom (and similarly for dx).
      lq_prob_.has_u_bounds = has_u_bounds_;
      lq_prob_.has_x_bounds = has_x_bounds_ && !force_xbox_al;
      lq_prob_.has_general_constraints = false;
      const auto h_sz = static_cast<std::size_t>(horizon_);
      for (int k = 0; k < horizon_; ++k) {
        const auto uk = static_cast<std::size_t>(k);
        const double t_k = t0 + static_cast<double>(k) * dt_;
        dynamics_.LinearizeAt(t_k, x_nom_[uk], u_nom_[uk], x_nom_[uk + 1],
                              lq_prob_.A[uk], lq_prob_.B[uk]);
        lq_prob_.b[uk].setZero();
        cost_.QuadraticizeStage(k, t_k, x_nom_[uk], u_nom_[uk], lq_prob_.Q[uk],
                                lq_prob_.R[uk], lq_prob_.P[uk], lq_prob_.q[uk],
                                lq_prob_.r[uk]);
        if (force_al_step) {
          constraints_.AddAugmentedLagrangianStageQuad(
              k, t_k, al_rho, x_nom_[uk], u_nom_[uk], lq_prob_.Q[uk],
              lq_prob_.R[uk], lq_prob_.P[uk], lq_prob_.q[uk], lq_prob_.r[uk]);
        }
        if (force_xbox_al && k > 0) {
          add_box_penalty_quad(std::max(1e3, al_rho), x_nom_[uk],
                               lq_prob_.Q[uk], lq_prob_.q[uk]);
        }
        if (has_u_bounds_) {
          lq_prob_.du_lb[uk].noalias() = u_lb_ - u_nom_[uk];
          lq_prob_.du_ub[uk].noalias() = u_ub_ - u_nom_[uk];
        }
        if (lq_prob_.has_x_bounds && k > 0) {
          lq_prob_.dx_lb[uk].noalias() = x_lb_ - x_nom_[uk];
          lq_prob_.dx_ub[uk].noalias() = x_ub_ - x_nom_[uk];
        }
      }
      const double t_N = t0 + static_cast<double>(horizon_) * dt_;
      cost_.QuadraticizeTerminal(t_N, x_nom_[h_sz], lq_prob_.Q[h_sz],
                                 lq_prob_.q[h_sz]);
      if (force_al_step) {
        constraints_.AddAugmentedLagrangianTerminalQuad(
            t_N, al_rho, x_nom_[h_sz], lq_prob_.Q[h_sz], lq_prob_.q[h_sz]);
      }
      if (force_xbox_al) {
        add_box_penalty_quad(std::max(1e3, al_rho), x_nom_[h_sz],
                             lq_prob_.Q[h_sz], lq_prob_.q[h_sz]);
      }
      if (lq_prob_.has_x_bounds) {
        lq_prob_.dx_lb[h_sz].noalias() = x_lb_ - x_nom_[h_sz];
        lq_prob_.dx_ub[h_sz].noalias() = x_ub_ - x_nom_[h_sz];
      }

      if (has_nl && !force_al_step) {
        constraints_.PopulateLQOCProblem(t0, dt_, x_nom_, u_nom_, lq_prob_);
      }

      // --- Phase 2: Backward LQOC pass with adaptive LM regularization ---
      // Solves min sum_k [0.5 dx^T Q dx + q^T dx + 0.5 du^T R du + r^T du +
      // du^T P dx] s.t. dx_{k+1} = A_k dx_k + B_k du_k, returning feedforward
      // lv_k and gain L_k. If Cholesky/QP fails (e.g. indefinite Hessian),
      // boost lm_reg by lm_factor.
      const double lm_cap =
          (lq_prob_.has_x_bounds && !opts_.soft_x_bounds && !has_nl)
              ? 1e-2
              : opts_.lm_max;
      bool lq_ok = false;
      while (lm_reg <= lm_cap) {
        auto lq_opts = lq_solver_.options();
        lq_opts.regularization = lm_reg;
        lq_solver_.SetOptions(lq_opts);
        if (lq_solver_.Solve(lq_prob_, lq_sol_)) {
          lq_ok = true;
          have_valid_qp = true;
          break;
        }
        if (lq_solver_.last_hpipm_status() == 4 ||
            (opts_.soft_x_bounds && lq_solver_.last_hpipm_status() == 1)) {
          break;
        }
        lm_reg = (lm_reg > 0.0) ? (lm_reg * opts_.lm_factor) : lm_floor;
      }

      // If linearized constrained HPIPM QP was infeasible or hit max IPM iters
      // at current iterate, fall back cleanly to smooth AL / box-penalty
      // quadraticization while keeping hard input bounds active.
      if (!lq_ok && ((has_nl && !force_al_step) || lq_prob_.has_x_bounds)) {
        if (has_nl && !force_al_step) {
          force_al_step = true;
          lq_prob_.has_general_constraints = false;
          for (int k = 0; k < horizon_; ++k) {
            const auto uk = static_cast<std::size_t>(k);
            const double t_k = t0 + static_cast<double>(k) * dt_;
            constraints_.AddAugmentedLagrangianStageQuad(
                k, t_k, al_rho, x_nom_[uk], u_nom_[uk], lq_prob_.Q[uk],
                lq_prob_.R[uk], lq_prob_.P[uk], lq_prob_.q[uk], lq_prob_.r[uk]);
          }
          constraints_.AddAugmentedLagrangianTerminalQuad(
              t_N, al_rho, x_nom_[h_sz], lq_prob_.Q[h_sz], lq_prob_.q[h_sz]);
        }
        if (lq_prob_.has_x_bounds) {
          force_xbox_al = true;
          used_xbox_al = true;
          lq_prob_.has_x_bounds = false;
          const double rho_box = std::max(1e4, al_rho);
          for (std::size_t k = 1; k < h_sz; ++k) {
            add_box_penalty_quad(rho_box, x_nom_[k], lq_prob_.Q[k],
                                 lq_prob_.q[k]);
          }
          add_box_penalty_quad(rho_box, x_nom_[h_sz], lq_prob_.Q[h_sz],
                               lq_prob_.q[h_sz]);
        }
        lm_reg = 0.0;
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

      // Terminate early if the QP step norm ||du||_inf is already below
      // step_tolerance and all constraints are within tolerance.
      double max_du = 0.0;
      for (std::size_t k = 0; k < h_sz; ++k) {
        max_du = std::max(max_du, lq_sol_.du[k].lpNorm<Eigen::Infinity>());
      }
      res.final_step_norm = max_du;
      const double feas_box_tol = opts_.constraint_tolerance;
      if (max_du < opts_.step_tolerance && viol_box <= feas_box_tol) {
        if (viol_nl <= opts_.constraint_tolerance) {
          res.converged = true;
          res.iterations = total_iters;
          break;
        }
        if (!use_direct_qp && force_al_step) {
          res.iterations = total_iters;
          break;
        }
      }

      // --- Phase 3: Backtracking line search on nonlinear rollout ---
      // Select acceptance criterion: exact scalar cost when
      // unconstrained/u-bounded, or L1/AL merit (cost + penalty * violation)
      // when state/path constrained.
      const double state_penalty = std::max(1e4, 1e-2 * std::abs(cost_nom));
      const double al_nom = force_al_step
                                ? constraints_.EvaluateAugmentedLagrangian(
                                      t0, dt_, al_rho, x_nom_, u_nom_)
                                : 0.0;
      const double f_nom = cost_nom + al_nom;
      const double merit_nom =
          cost_nom + (force_al_step ? (al_nom + state_penalty * viol_box)
                                    : (state_penalty * (viol_box + viol_nl)));

      bool accepted = false;
      double best_cost = cost_nom;
      double best_al = al_nom;
      double best_viol_box = viol_box;
      double best_viol_nl = viol_nl;
      double alpha = 1.0;
      while (alpha >= opts_.line_search_min_alpha) {
        const double cost_try = RolloutCandidate(x0, t0, alpha);
        if (std::isfinite(cost_try)) {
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
                cost_try + (force_al_step
                                ? (al_try + state_penalty * vb_try)
                                : (state_penalty * (vb_try + vnl_try)));
            const bool improved = (has_x_bounds_ || has_nl)
                                      ? (merit_try < merit_nom)
                                      : (cost_try < cost_nom);
            if (improved) {
              accepted = true;
              best_cost = cost_try;
              best_al = al_try;
              best_viol_box = vb_try;
              best_viol_nl = vnl_try;
              break;
            }
          }
        }
        alpha *= opts_.line_search_decay;
      }

      // --- Phase 4: Accept iterate, decay LM damping, check relative
      // convergence ---
      if (accepted) {
        x_nom_.swap(x_try_);
        u_nom_.swap(u_try_);
        const double f_best = best_cost + best_al;
        const double rel_improv =
            (f_nom - f_best) / std::max(1.0, std::abs(f_nom));
        cost_nom = best_cost;
        viol_box = best_viol_box;
        viol_nl = best_viol_nl;
        viol_nom = viol_box + viol_nl;
        ++total_iters;
        res.final_cost = cost_nom;
        res.iterations = total_iters;
        res.max_constraint_violation = viol_nom;
        if (lm_reg > 0.0) {
          const double decayed = lm_reg / opts_.lm_factor;
          lm_reg = (decayed < lm_floor) ? 0.0 : decayed;
        }

        const bool inner_feas_ok =
            viol_box <= feas_box_tol && viol_nl <= opts_.constraint_tolerance;
        const bool tol_hit =
            (!use_direct_qp && force_al_step)
                ? (std::abs(rel_improv) < opts_.cost_tolerance &&
                   viol_box <= feas_box_tol && max_du < 1e-2)
                : (rel_improv >= 0.0 && rel_improv < opts_.cost_tolerance &&
                   inner_feas_ok);
        if (tol_hit) {
          if ((!has_nl && !force_xbox_al) || inner_feas_ok) {
            res.converged = true;
          }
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

    if ((!has_nl && !used_xbox_al) || res.converged ||
        (viol_box <= opts_.constraint_tolerance &&
         viol_nl <= opts_.constraint_tolerance)) {
      break;
    }
    // Outer AL update: shift multipliers lambda += rho * violation and grow
    // rho.
    if (!use_direct_qp) {
      constraints_.UpdateDuals(t0, dt_, al_rho, x_nom_, u_nom_);
      al_rho = std::min(opts_.al_rho_max, al_rho * opts_.al_rho_factor);
      lm_reg = 0.0;
    }
  }

  // Export converged nominal trajectory and local LQR feedback gains L_k.
  for (int k = 0; k < horizon_; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    if (!have_valid_qp) {
      lq_sol_.L[uk].setZero();
    }
    policy.SetTimeStep(k, t0 + static_cast<double>(k) * dt_, x_nom_[uk],
                       u_nom_[uk], lq_sol_.L[uk]);
  }
  res.final_cost = cost_nom;
  res.max_constraint_violation = viol_nom;
  return res;
}

}  // namespace ct
