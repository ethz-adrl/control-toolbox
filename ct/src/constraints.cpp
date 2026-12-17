#include "ct/constraints.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ct {

namespace {

constexpr double kDualClamp = 1e6;

// Powell-Hestenes-Rockafellar (PHR) two-sided inequality / equality Augmented
// Lagrangian: evaluates effective first-order multiplier s_eff = lam + rho * v
// and active quadratic penalty weight (always rho for equalities lb == ub).
void ActiveConstraintMultiplierAndWeight(double g, double lb, double ub,
                                         double lam, double rho, double* eff_s,
                                         double* weight) {
  const bool has_ub = std::isfinite(ub);
  const bool has_lb = std::isfinite(lb);

  if (has_lb && has_ub && ub <= lb) {
    *eff_s = lam + rho * (g - lb);
    *weight = rho;
    return;
  }
  if (has_ub) {
    const double v_up = g - ub;
    const double s_up = lam + rho * v_up;
    if (s_up > 0.0) {
      *eff_s = s_up;
      *weight = rho;
      return;
    }
  }
  if (has_lb) {
    const double v_lo = g - lb;
    const double s_lo = lam + rho * v_lo;
    if (s_lo < 0.0) {
      *eff_s = s_lo;
      *weight = rho;
      return;
    }
  }
  *eff_s = 0.0;
  *weight = 0.0;
}

double EvalAlScalar(double g, double lb, double ub, double lam, double rho) {
  const bool has_ub = std::isfinite(ub);
  const bool has_lb = std::isfinite(lb);

  if (has_lb && has_ub && ub <= lb) {
    const double v = g - lb;
    return lam * v + 0.5 * rho * v * v;
  }
  if (has_ub) {
    const double v_up = g - ub;
    const double s_up = lam + rho * v_up;
    if (s_up > 0.0) {
      return lam * v_up + 0.5 * rho * v_up * v_up;
    }
  }
  if (has_lb) {
    const double v_lo = g - lb;
    const double s_lo = lam + rho * v_lo;
    if (s_lo < 0.0) {
      return lam * v_lo + 0.5 * rho * v_lo * v_lo;
    }
  }
  return -0.5 * (lam * lam) / rho;
}

double UpdateDualScalar(double g, double lb, double ub, double lam,
                        double rho) {
  const bool has_ub = std::isfinite(ub);
  const bool has_lb = std::isfinite(lb);
  double updated = 0.0;
  if (has_lb && has_ub && ub <= lb) {
    updated = lam + rho * (g - lb);
  } else if (has_ub && lam + rho * (g - ub) > 0.0) {
    updated = lam + rho * (g - ub);
  } else if (has_lb && lam + rho * (g - lb) < 0.0) {
    updated = lam + rho * (g - lb);
  }
  return std::clamp(updated, -kDualClamp, kDualClamp);
}

}  // namespace

void ConstraintSet::AddPathConstraint(int ng, StageConstraintFn eval_fn,
                                      const ConstVectorRef& lb,
                                      const ConstVectorRef& ub,
                                      StageConstraintJacFn jac_fn,
                                      double fd_eps) {
  detail::CheckPositive(ng, "ng");
  if (!eval_fn) {
    throw std::invalid_argument("AddPathConstraint eval_fn must not be empty");
  }
  detail::CheckBounds(lb, ub, ng, "path constraint");
  if (!std::isfinite(fd_eps) || fd_eps <= 0.0) {
    throw std::invalid_argument("fd_eps must be finite and > 0");
  }

  PathEntry e;
  e.ng = ng;
  e.eval_fn = std::move(eval_fn);
  e.jac_fn = std::move(jac_fn);
  e.lb = lb;
  e.ub = ub;
  e.fd_eps = fd_eps;
  e.g.resize(ng);
  if (nx_ > 0 && nu_ > 0) {
    e.fd.set_eps(fd_eps);
    e.fd.set_scheme(FiniteDiffLinearizer::Scheme::kForward);
    e.fd.Resize(nx_, nu_, ng);
    e.C.resize(ng, nx_);
    e.D.resize(ng, nu_);
  }
  total_path_ng_ += ng;
  path_entries_.push_back(std::move(e));
  if (horizon_ > 0) {
    lambda_path_.assign(static_cast<std::size_t>(horizon_),
                        Vector::Zero(total_path_ng_));
  }
}

void ConstraintSet::AddTerminalConstraint(int ng, TerminalConstraintFn eval_fn,
                                          const ConstVectorRef& lb,
                                          const ConstVectorRef& ub,
                                          TerminalConstraintJacFn jac_fn,
                                          double fd_eps) {
  detail::CheckPositive(ng, "ng");
  if (!eval_fn) {
    throw std::invalid_argument(
        "AddTerminalConstraint eval_fn must not be empty");
  }
  detail::CheckBounds(lb, ub, ng, "terminal constraint");
  if (!std::isfinite(fd_eps) || fd_eps <= 0.0) {
    throw std::invalid_argument("fd_eps must be finite and > 0");
  }

  TermEntry e;
  e.ng = ng;
  e.eval_fn = std::move(eval_fn);
  e.jac_fn = std::move(jac_fn);
  e.lb = lb;
  e.ub = ub;
  e.fd_eps = fd_eps;
  e.g.resize(ng);
  e.g_plus.resize(ng);
  e.g_minus.resize(ng);
  if (nx_ > 0) {
    e.C.resize(ng, nx_);
    e.x_pert.resize(nx_);
  }
  total_term_ng_ += ng;
  term_entries_.push_back(std::move(e));
  lambda_term_ = Vector::Zero(total_term_ng_);
}

void ConstraintSet::Clear() {
  path_entries_.clear();
  term_entries_.clear();
  total_path_ng_ = 0;
  total_term_ng_ = 0;
  lambda_path_.clear();
  lambda_term_.resize(0);
}

void ConstraintSet::Resize(int nx, int nu, int horizon) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  detail::CheckPositive(horizon, "horizon");
  nx_ = nx;
  nu_ = nu;
  horizon_ = horizon;

  for (auto& e : path_entries_) {
    e.fd.set_eps(e.fd_eps);
    e.fd.set_scheme(FiniteDiffLinearizer::Scheme::kForward);
    e.fd.Resize(nx, nu, e.ng);
    e.g.resize(e.ng);
    e.C.resize(e.ng, nx);
    e.D.resize(e.ng, nu);
  }
  for (auto& e : term_entries_) {
    e.g.resize(e.ng);
    e.C.resize(e.ng, nx);
    e.x_pert.resize(nx);
    e.g_plus.resize(e.ng);
    e.g_minus.resize(e.ng);
  }

  lambda_path_.assign(static_cast<std::size_t>(horizon),
                      Vector::Zero(total_path_ng_));
  lambda_term_ = Vector::Zero(total_term_ng_);

  tmp_xx_.resize(nx, nx);
  tmp_uu_.resize(nu, nu);
  tmp_ux_.resize(nu, nx);
  tmp_x_.resize(nx);
  tmp_u_.resize(nu);
  active_grad_.resize(std::max(1, max_ng()));
}

void ConstraintSet::ResetDuals() {
  for (auto& v : lambda_path_) {
    v.setZero();
  }
  lambda_term_.setZero();
}

void ConstraintSet::EvalPathEntry(const PathEntry& e, double t,
                                  const ConstVectorRef& x,
                                  const ConstVectorRef& u) const {
  e.eval_fn(t, x, u, VectorRef(e.g));
}

void ConstraintSet::LinPathEntry(const PathEntry& e, double t,
                                 const ConstVectorRef& x,
                                 const ConstVectorRef& u) const {
  if (e.jac_fn) {
    e.jac_fn(t, x, u, MatrixRef(e.C), MatrixRef(e.D));
    return;
  }
  e.fd.LinearizeWithNominal(
      [&e](double ts, const ConstVectorRef& xs, const ConstVectorRef& us,
           VectorRef gs) { e.eval_fn(ts, xs, us, gs); },
      t, x, u, e.g, MatrixRef(e.C), MatrixRef(e.D));
}

void ConstraintSet::EvalTermEntry(const TermEntry& e, double t,
                                  const ConstVectorRef& x) const {
  e.eval_fn(t, x, VectorRef(e.g));
}

void ConstraintSet::LinTermEntry(const TermEntry& e, double t,
                                 const ConstVectorRef& x) const {
  if (e.jac_fn) {
    e.jac_fn(t, x, MatrixRef(e.C));
    return;
  }
  e.x_pert = x;
  for (int j = 0; j < nx_; ++j) {
    const double h = e.fd_eps * std::max(1.0, std::abs(x(j)));
    e.x_pert(j) = x(j) + h;
    e.eval_fn(t, e.x_pert, VectorRef(e.g_plus));
    e.x_pert(j) = x(j) - h;
    e.eval_fn(t, e.x_pert, VectorRef(e.g_minus));
    e.x_pert(j) = x(j);
    e.C.col(j).noalias() = (e.g_plus - e.g_minus) / (2.0 * h);
  }
}

double ConstraintSet::ComputeViolation(
    const double t0, const double dt, const std::vector<Vector>& x_traj,
    const std::vector<Vector>& u_traj) const {
  if (empty()) {
    return 0.0;
  }
  double viol = 0.0;
  if (!path_entries_.empty()) {
    for (int k = 0; k < horizon_; ++k) {
      const double t_k = t0 + static_cast<double>(k) * dt;
      const auto idx = static_cast<std::size_t>(k);
      for (const auto& e : path_entries_) {
        EvalPathEntry(e, t_k, x_traj[idx], u_traj[idx]);
        for (int i = 0; i < e.ng; ++i) {
          if (!std::isfinite(e.g(i))) {
            return std::numeric_limits<double>::infinity();
          }
          if (std::isfinite(e.lb(i)) && e.g(i) < e.lb(i)) {
            viol += e.lb(i) - e.g(i);
          } else if (std::isfinite(e.ub(i)) && e.g(i) > e.ub(i)) {
            viol += e.g(i) - e.ub(i);
          }
        }
      }
    }
  }
  if (!term_entries_.empty()) {
    const double t_N = t0 + static_cast<double>(horizon_) * dt;
    for (const auto& e : term_entries_) {
      EvalTermEntry(e, t_N, x_traj.back());
      for (int i = 0; i < e.ng; ++i) {
        if (!std::isfinite(e.g(i))) {
          return std::numeric_limits<double>::infinity();
        }
        if (std::isfinite(e.lb(i)) && e.g(i) < e.lb(i)) {
          viol += e.lb(i) - e.g(i);
        } else if (std::isfinite(e.ub(i)) && e.g(i) > e.ub(i)) {
          viol += e.g(i) - e.ub(i);
        }
      }
    }
  }
  return viol;
}

// Linearizes general path & terminal inequalities lb <= g(x, u) <= ub around
// (x_nom, u_nom) into QP general-constraint form lb - g <= C dx + D du <= ub -
// g.
void ConstraintSet::PopulateLQOCProblem(double t0, double dt,
                                        const std::vector<Vector>& x_nom,
                                        const std::vector<Vector>& u_nom,
                                        LQOCProblem& prob) const {
  const int ng_max = max_ng();
  if (ng_max <= 0) {
    prob.has_general_constraints = false;
    return;
  }
  if (prob.ng != ng_max) {
    throw std::runtime_error(
        "LQOCProblem::ng does not match ConstraintSet::max_ng()");
  }

  prob.has_general_constraints = true;
  const double inf = std::numeric_limits<double>::infinity();
  for (int k = 0; k < horizon_; ++k) {
    const double t_k = t0 + static_cast<double>(k) * dt;
    const auto idx = static_cast<std::size_t>(k);
    prob.C[idx].setZero();
    prob.D[idx].setZero();
    prob.d_lb[idx].setConstant(-inf);
    prob.d_ub[idx].setConstant(inf);

    int row = 0;
    for (const auto& e : path_entries_) {
      EvalPathEntry(e, t_k, x_nom[idx], u_nom[idx]);
      LinPathEntry(e, t_k, x_nom[idx], u_nom[idx]);
      prob.C[idx].middleRows(row, e.ng) = e.C;
      prob.D[idx].middleRows(row, e.ng) = e.D;
      for (int i = 0; i < e.ng; ++i) {
        // Stage k=0 has dx_0 = 0 fixed; mask pure-state constraints at k=0 so
        // an initially infeasible x0 cannot render the QP infeasible.
        const bool mask_pure_state_k0 =
            (k == 0 && e.D.row(i).cwiseAbs().maxCoeff() < 1e-12);
        if (!mask_pure_state_k0 && std::isfinite(e.lb(i))) {
          prob.d_lb[idx](row + i) = e.lb(i) - e.g(i);
        }
        if (!mask_pure_state_k0 && std::isfinite(e.ub(i))) {
          prob.d_ub[idx](row + i) = e.ub(i) - e.g(i);
        }
      }
      row += e.ng;
    }
  }

  const auto term_idx = static_cast<std::size_t>(horizon_);
  prob.C[term_idx].setZero();
  prob.d_lb[term_idx].setConstant(-inf);
  prob.d_ub[term_idx].setConstant(inf);
  if (!term_entries_.empty()) {
    const double t_N = t0 + static_cast<double>(horizon_) * dt;
    int row = 0;
    for (const auto& e : term_entries_) {
      EvalTermEntry(e, t_N, x_nom[term_idx]);
      LinTermEntry(e, t_N, x_nom[term_idx]);
      prob.C[term_idx].middleRows(row, e.ng) = e.C;
      for (int i = 0; i < e.ng; ++i) {
        if (std::isfinite(e.lb(i))) {
          prob.d_lb[term_idx](row + i) = e.lb(i) - e.g(i);
        }
        if (std::isfinite(e.ub(i))) {
          prob.d_ub[term_idx](row + i) = e.ub(i) - e.g(i);
        }
      }
      row += e.ng;
    }
  }
}

// Updates general-constraint QP bounds for Second-Order Correction (SOC):
// removes linearized step C*dx + D*du from actual trial evaluation g(x_try,
// u_try) so the SOC QP compensates for nonlinear constraint curvature without
// refactoring.
void ConstraintSet::ApplySocBoundOffset(double t0, double dt,
                                        const std::vector<Vector>& x_try,
                                        const std::vector<Vector>& u_try,
                                        const LQOCProblem::Solution& sol,
                                        LQOCProblem& prob) const {
  if (!prob.has_general_constraints || max_ng() <= 0) {
    return;
  }
  for (int k = 0; k < horizon_; ++k) {
    const double t_k = t0 + static_cast<double>(k) * dt;
    const auto idx = static_cast<std::size_t>(k);
    int row = 0;
    for (const auto& e : path_entries_) {
      EvalPathEntry(e, t_k, x_try[idx], u_try[idx]);
      for (int i = 0; i < e.ng; ++i) {
        if (!std::isfinite(e.g(i))) {
          continue;
        }
        const double lin = prob.C[idx].row(row + i).dot(sol.dx[idx]) +
                           prob.D[idx].row(row + i).dot(sol.du[idx]);
        if (std::isfinite(e.lb(i)) &&
            std::isfinite(prob.d_lb[idx](row + i))) {
          prob.d_lb[idx](row + i) = e.lb(i) - e.g(i) + lin;
        }
        if (std::isfinite(e.ub(i)) &&
            std::isfinite(prob.d_ub[idx](row + i))) {
          prob.d_ub[idx](row + i) = e.ub(i) - e.g(i) + lin;
        }
      }
      row += e.ng;
    }
  }
  if (!term_entries_.empty()) {
    const auto term_idx = static_cast<std::size_t>(horizon_);
    const double t_N = t0 + static_cast<double>(horizon_) * dt;
    int row = 0;
    for (const auto& e : term_entries_) {
      EvalTermEntry(e, t_N, x_try[term_idx]);
      for (int i = 0; i < e.ng; ++i) {
        if (!std::isfinite(e.g(i))) {
          continue;
        }
        const double lin = prob.C[term_idx].row(row + i).dot(sol.dx[term_idx]);
        if (std::isfinite(e.lb(i)) &&
            std::isfinite(prob.d_lb[term_idx](row + i))) {
          prob.d_lb[term_idx](row + i) = e.lb(i) - e.g(i) + lin;
        }
        if (std::isfinite(e.ub(i)) &&
            std::isfinite(prob.d_ub[term_idx](row + i))) {
          prob.d_ub[term_idx](row + i) = e.ub(i) - e.g(i) + lin;
        }
      }
      row += e.ng;
    }
  }
}

double ConstraintSet::EvaluateAugmentedLagrangian(
    double t0, double dt, double rho, const std::vector<Vector>& x_traj,
    const std::vector<Vector>& u_traj) const {
  if (empty()) {
    return 0.0;
  }
  double total = 0.0;
  if (!path_entries_.empty()) {
    for (int k = 0; k < horizon_; ++k) {
      const double t_k = t0 + static_cast<double>(k) * dt;
      const auto idx = static_cast<std::size_t>(k);
      int row = 0;
      for (const auto& e : path_entries_) {
        EvalPathEntry(e, t_k, x_traj[idx], u_traj[idx]);
        for (int i = 0; i < e.ng; ++i) {
          if (!std::isfinite(e.g(i))) {
            return std::numeric_limits<double>::infinity();
          }
          total += EvalAlScalar(e.g(i), e.lb(i), e.ub(i),
                                lambda_path_[idx](row + i), rho);
        }
        row += e.ng;
      }
    }
  }
  if (!term_entries_.empty()) {
    const double t_N = t0 + static_cast<double>(horizon_) * dt;
    int row = 0;
    for (const auto& e : term_entries_) {
      EvalTermEntry(e, t_N, x_traj.back());
      for (int i = 0; i < e.ng; ++i) {
        if (!std::isfinite(e.g(i))) {
          return std::numeric_limits<double>::infinity();
        }
        total +=
            EvalAlScalar(e.g(i), e.lb(i), e.ub(i), lambda_term_(row + i), rho);
      }
      row += e.ng;
    }
  }
  return total;
}

// Adds Gauss-Newton Hessian & gradient contributions of active PHR Augmented
// Lagrangian inequality penalties (q += s_eff * J^T, Q += rho * C^T C, ...).
void ConstraintSet::AddAugmentedLagrangianStageQuad(
    int stage, double t, double rho, const ConstVectorRef& x,
    const ConstVectorRef& u, MatrixRef Q, MatrixRef R, MatrixRef P, VectorRef q,
    VectorRef r) const {
  if (path_entries_.empty()) {
    return;
  }
  const auto idx = static_cast<std::size_t>(stage);
  int row = 0;
  for (const auto& e : path_entries_) {
    EvalPathEntry(e, t, x, u);
    LinPathEntry(e, t, x, u);
    for (int i = 0; i < e.ng; ++i) {
      double eff_s = 0.0;
      double weight = 0.0;
      ActiveConstraintMultiplierAndWeight(e.g(i), e.lb(i), e.ub(i),
                                          lambda_path_[idx](row + i), rho,
                                          &eff_s, &weight);
      if (weight <= 0.0) {
        continue;
      }
      q.noalias() += eff_s * e.C.row(i).transpose();
      r.noalias() += eff_s * e.D.row(i).transpose();
      tmp_xx_.noalias() = e.C.row(i).transpose() * e.C.row(i);
      tmp_xx_ *= weight;
      Q.noalias() += tmp_xx_;

      tmp_uu_.noalias() = e.D.row(i).transpose() * e.D.row(i);
      tmp_uu_ *= weight;
      R.noalias() += tmp_uu_;

      tmp_ux_.noalias() = e.D.row(i).transpose() * e.C.row(i);
      tmp_ux_ *= weight;
      P.noalias() += tmp_ux_;
    }
    row += e.ng;
  }
}

void ConstraintSet::AddAugmentedLagrangianTerminalQuad(double t, double rho,
                                                       const ConstVectorRef& x,
                                                       MatrixRef Qf,
                                                       VectorRef qf) const {
  if (term_entries_.empty()) {
    return;
  }
  int row = 0;
  for (const auto& e : term_entries_) {
    EvalTermEntry(e, t, x);
    LinTermEntry(e, t, x);
    for (int i = 0; i < e.ng; ++i) {
      double eff_s = 0.0;
      double weight = 0.0;
      ActiveConstraintMultiplierAndWeight(e.g(i), e.lb(i), e.ub(i),
                                          lambda_term_(row + i), rho, &eff_s,
                                          &weight);
      if (weight <= 0.0) {
        continue;
      }
      qf.noalias() += eff_s * e.C.row(i).transpose();
      tmp_xx_.noalias() = e.C.row(i).transpose() * e.C.row(i);
      tmp_xx_ *= weight;
      Qf.noalias() += tmp_xx_;
    }
    row += e.ng;
  }
}

void ConstraintSet::UpdateDuals(double t0, double dt, double rho,
                                const std::vector<Vector>& x_traj,
                                const std::vector<Vector>& u_traj) {
  if (!path_entries_.empty()) {
    for (int k = 0; k < horizon_; ++k) {
      const double t_k = t0 + static_cast<double>(k) * dt;
      const auto idx = static_cast<std::size_t>(k);
      int row = 0;
      for (const auto& e : path_entries_) {
        EvalPathEntry(e, t_k, x_traj[idx], u_traj[idx]);
        for (int i = 0; i < e.ng; ++i) {
          lambda_path_[idx](row + i) = UpdateDualScalar(
              e.g(i), e.lb(i), e.ub(i), lambda_path_[idx](row + i), rho);
        }
        row += e.ng;
      }
    }
  }
  if (!term_entries_.empty()) {
    const double t_N = t0 + static_cast<double>(horizon_) * dt;
    int row = 0;
    for (const auto& e : term_entries_) {
      EvalTermEntry(e, t_N, x_traj.back());
      for (int i = 0; i < e.ng; ++i) {
        lambda_term_(row + i) = UpdateDualScalar(e.g(i), e.lb(i), e.ub(i),
                                                 lambda_term_(row + i), rho);
      }
      row += e.ng;
    }
  }
}

void ConstraintSet::FillBounds(VectorRef path_lb, VectorRef path_ub,
                               VectorRef term_lb, VectorRef term_ub) const {
  if (total_path_ng_ > 0) {
    detail::CheckSize(path_lb, total_path_ng_, "path_lb");
    detail::CheckSize(path_ub, total_path_ng_, "path_ub");
    int row = 0;
    for (const auto& e : path_entries_) {
      path_lb.segment(row, e.ng) = e.lb;
      path_ub.segment(row, e.ng) = e.ub;
      row += e.ng;
    }
  }
  if (total_term_ng_ > 0) {
    detail::CheckSize(term_lb, total_term_ng_, "term_lb");
    detail::CheckSize(term_ub, total_term_ng_, "term_ub");
    int row = 0;
    for (const auto& e : term_entries_) {
      term_lb.segment(row, e.ng) = e.lb;
      term_ub.segment(row, e.ng) = e.ub;
      row += e.ng;
    }
  }
}

void ConstraintSet::EvalStage(double t, const ConstVectorRef& x,
                              const ConstVectorRef& u, VectorRef g, MatrixRef C,
                              MatrixRef D, bool compute_jac) const {
  if (total_path_ng_ == 0) {
    return;
  }
  int row = 0;
  for (const auto& e : path_entries_) {
    EvalPathEntry(e, t, x, u);
    g.segment(row, e.ng) = e.g;
    if (compute_jac) {
      LinPathEntry(e, t, x, u);
      C.middleRows(row, e.ng) = e.C;
      D.middleRows(row, e.ng) = e.D;
    }
    row += e.ng;
  }
}

void ConstraintSet::EvalTerminal(double t, const ConstVectorRef& x, VectorRef g,
                                 MatrixRef C, bool compute_jac) const {
  if (total_term_ng_ == 0) {
    return;
  }
  int row = 0;
  for (const auto& e : term_entries_) {
    EvalTermEntry(e, t, x);
    g.segment(row, e.ng) = e.g;
    if (compute_jac) {
      LinTermEntry(e, t, x);
      C.middleRows(row, e.ng) = e.C;
    }
    row += e.ng;
  }
}

}  // namespace ct
