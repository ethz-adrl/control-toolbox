#include "ct/dms.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>
#include <utility>

#ifdef CT_USE_IPOPT
#if __has_include(<IpIpoptApplication.hpp>)
#include <IpIpoptApplication.hpp>
#include <IpSolveStatistics.hpp>
#include <IpTNLP.hpp>
#elif __has_include(<coin-or/IpIpoptApplication.hpp>)
#include <coin-or/IpIpoptApplication.hpp>
#include <coin-or/IpSolveStatistics.hpp>
#include <coin-or/IpTNLP.hpp>
#else
#include <coin/IpIpoptApplication.hpp>
#include <coin/IpSolveStatistics.hpp>
#include <coin/IpTNLP.hpp>
#endif
#endif

namespace ct {

bool DmsSolver::HasIpoptSupport() {
#ifdef CT_USE_IPOPT
  return true;
#else
  return false;
#endif
}

DmsSolver::DmsSolver(DiscreteDynamics dynamics, CostModel cost, int horizon,
                     double dt)
    : DmsSolver(std::move(dynamics), std::move(cost), horizon, dt, Options{}) {}

DmsSolver::DmsSolver(DiscreteDynamics dynamics, CostModel cost, int horizon,
                     double dt, const Options& opts) {
  Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
}

void DmsSolver::Configure(DiscreteDynamics dynamics, CostModel cost,
                          int horizon, double dt, const Options& opts) {
  detail::CheckPositive(horizon, "horizon");
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("DmsSolver dt must be finite and > 0");
  }
  if (dynamics.nx() != cost.nx() || dynamics.nu() != cost.nu()) {
    throw std::invalid_argument(
        "DmsSolver dynamics and cost dimensions do not match");
  }
  SetOptions(opts);
  dynamics_ = std::move(dynamics);
  cost_ = std::move(cost);
  horizon_ = horizon;
  dt_ = dt;
  constraints_.Clear();
  has_u_bounds_ = false;
  has_x_bounds_ = false;
  u_lb_.resize(0);
  u_ub_.resize(0);
  x_lb_.resize(0);
  x_ub_.resize(0);
  AllocateWorkspace();
}

void DmsSolver::SetOptions(const Options& opts) {
  if (opts.max_iterations <= 0 ||
      !(opts.tol > 0.0) || !std::isfinite(opts.tol) ||
      !(opts.constr_viol_tol > 0.0) || !std::isfinite(opts.constr_viol_tol) ||
      !(opts.acceptable_tol > 0.0) || !std::isfinite(opts.acceptable_tol) ||
      !(opts.hessian_regularization >= 0.0) ||
      !std::isfinite(opts.hessian_regularization)) {
    throw std::invalid_argument("Invalid DmsSolver options");
  }
  opts_ = opts;
}

void DmsSolver::ResizeConstraintWorkspace() {
  if (horizon_ > 0 && nx_ > 0 && nu_ > 0) {
    constraints_.Resize(nx_, nu_, horizon_);
  }
}

void DmsSolver::AllocateWorkspace() {
  nx_ = dynamics_.nx();
  nu_ = dynamics_.nu();
  cost_.Resize(nx_, nu_, horizon_);
  if (horizon_ > 0 && nx_ > 0 && nu_ > 0) {
    constraints_.Resize(nx_, nu_, horizon_);
  }
  x_nom_.assign(static_cast<std::size_t>(horizon_) + 1, Vector::Zero(nx_));
  u_nom_.assign(static_cast<std::size_t>(horizon_), Vector::Zero(nu_));
}

void DmsSolver::SetInputBounds(const ConstVectorRef& u_lb,
                               const ConstVectorRef& u_ub) {
  detail::CheckBounds(u_lb, u_ub, nu_, "u");
  u_lb_ = u_lb;
  u_ub_ = u_ub;
  has_u_bounds_ = true;
}

void DmsSolver::SetStateBounds(const ConstVectorRef& x_lb,
                               const ConstVectorRef& x_ub) {
  detail::CheckBounds(x_lb, x_ub, nx_, "x");
  x_lb_ = x_lb;
  x_ub_ = x_ub;
  has_x_bounds_ = true;
}

void DmsSolver::ClearBounds() {
  has_u_bounds_ = false;
  has_x_bounds_ = false;
}

void DmsSolver::AddPathConstraint(int ng, StageConstraintFn eval_fn,
                                  const ConstVectorRef& lb,
                                  const ConstVectorRef& ub,
                                  StageConstraintJacFn jac_fn, double fd_eps) {
  constraints_.AddPathConstraint(ng, std::move(eval_fn), lb, ub,
                                 std::move(jac_fn), fd_eps);
  ResizeConstraintWorkspace();
}

void DmsSolver::AddTerminalConstraint(int ng, TerminalConstraintFn eval_fn,
                                      const ConstVectorRef& lb,
                                      const ConstVectorRef& ub,
                                      TerminalConstraintJacFn jac_fn,
                                      double fd_eps) {
  constraints_.AddTerminalConstraint(ng, std::move(eval_fn), lb, ub,
                                     std::move(jac_fn), fd_eps);
  ResizeConstraintWorkspace();
}

void DmsSolver::ClearConstraints() {
  constraints_.Clear();
  ResizeConstraintWorkspace();
}

void DmsSolver::SetInitialGuess(const std::vector<Vector>& x_init,
                                const std::vector<Vector>& u_init) {
  if (x_init.size() != static_cast<std::size_t>(horizon_) + 1 ||
      u_init.size() != static_cast<std::size_t>(horizon_)) {
    throw std::invalid_argument(
        "DmsSolver::SetInitialGuess expects x_init.size()==horizon+1 and "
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

void DmsSolver::SetControlInitialGuess(const ConstVectorRef& x0,
                                       const std::vector<Vector>& u_init,
                                       double t0) {
  detail::CheckSize(x0, nx_, "x0");
  if (u_init.size() != static_cast<std::size_t>(horizon_)) {
    throw std::invalid_argument("u_init size must match horizon");
  }
  x_nom_[0] = x0;
  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    detail::CheckSize(u_init[idx], nu_, "u_init[k]");
    u_nom_[idx] = u_init[idx];
    dynamics_.Evaluate(t0 + static_cast<double>(k) * dt_, x_nom_[idx],
                       u_nom_[idx], x_nom_[idx + 1]);
  }
}

#ifdef CT_USE_IPOPT
namespace {

constexpr double kIpoptInf = 1e19;

class CtDmsTNLP final : public Ipopt::TNLP {
 public:
  CtDmsTNLP(const DiscreteDynamics& dynamics, const CostModel& cost,
            const ConstraintSet& constraints, int horizon, double dt, double t0,
            const ConstVectorRef& x0, const std::vector<Vector>& x_init,
            const std::vector<Vector>& u_init, bool has_u_bounds,
            const ConstVectorRef& u_lb, const ConstVectorRef& u_ub,
            bool has_x_bounds, const ConstVectorRef& x_lb,
            const ConstVectorRef& x_ub, double hess_reg)
      : dynamics_(dynamics),
        cost_(cost),
        constraints_(constraints),
        N_(horizon),
        nx_(dynamics.nx()),
        nu_(dynamics.nu()),
        dt_(dt),
        t0_(t0),
        x0_(x0),
        x_init_(x_init),
        u_init_(u_init),
        has_u_bounds_(has_u_bounds),
        has_x_bounds_(has_x_bounds),
        hess_reg_(hess_reg),
        x_sol_(x_init),
        u_sol_(u_init) {
    if (has_u_bounds_) {
      u_lb_ = u_lb;
      u_ub_ = u_ub;
    }
    if (has_x_bounds_) {
      x_lb_ = x_lb;
      x_ub_ = x_ub;
    }

    ng_path_ = constraints_.total_path_ng();
    ng_term_ = constraints_.total_term_ng();

    n_vars_ = (N_ + 1) * nx_ + N_ * nu_;
    n_constr_ = N_ * nx_ + N_ * ng_path_ + ng_term_;

    nnz_jac_ = N_ * (nx_ * nx_ + nx_ * nu_ + nx_) +
               N_ * ng_path_ * (nx_ + nu_) + ng_term_ * nx_;

    const int stage_hess_nnz =
        (nx_ * (nx_ + 1)) / 2 + nu_ * nx_ + (nu_ * (nu_ + 1)) / 2;
    nnz_hess_ = N_ * stage_hess_nnz + (nx_ * (nx_ + 1)) / 2;

    if (ng_path_ > 0) {
      path_lb_.resize(ng_path_);
      path_ub_.resize(ng_path_);
      g_path_buf_.resize(ng_path_);
      C_path_buf_.resize(ng_path_, nx_);
      D_path_buf_.resize(ng_path_, nu_);
    }
    if (ng_term_ > 0) {
      term_lb_.resize(ng_term_);
      term_ub_.resize(ng_term_);
      g_term_buf_.resize(ng_term_);
      C_term_buf_.resize(ng_term_, nx_);
    }
    if (ng_path_ > 0 || ng_term_ > 0) {
      constraints_.FillBounds(VectorRef(path_lb_), VectorRef(path_ub_),
                              VectorRef(term_lb_), VectorRef(term_ub_));
    }

    x_buf_.assign(static_cast<std::size_t>(N_) + 1, Vector::Zero(nx_));
    u_buf_.assign(static_cast<std::size_t>(N_), Vector::Zero(nu_));
    x_next_buf_.resize(nx_);
    A_buf_.resize(nx_, nx_);
    B_buf_.resize(nx_, nu_);
    Q_buf_.resize(nx_, nx_);
    R_buf_.resize(nu_, nu_);
    P_buf_.resize(nu_, nx_);
    q_buf_.resize(nx_);
    r_buf_.resize(nu_);
  }

  // Direct Multiple Shooting sparse NLP layout for IPOPT:
  //   Decision vector z = [x_0, u_0, ..., x_{N-1}, u_{N-1}, x_N] (C 0-indexed)
  //   Constraints g(z) = [Phi(x_k, u_k) - x_{k+1} = 0, g_path_k, g_term]
  bool get_nlp_info(Ipopt::Index& n, Ipopt::Index& m, Ipopt::Index& nnz_jac_g,
                    Ipopt::Index& nnz_h_lag,
                    IndexStyleEnum& index_style) override {
    n = static_cast<Ipopt::Index>(n_vars_);
    m = static_cast<Ipopt::Index>(n_constr_);
    nnz_jac_g = static_cast<Ipopt::Index>(nnz_jac_);
    nnz_h_lag = static_cast<Ipopt::Index>(nnz_hess_);
    index_style = TNLP::C_STYLE;
    return true;
  }

  bool get_bounds_info(Ipopt::Index /*n*/, Ipopt::Number* x_l,
                       Ipopt::Number* x_u, Ipopt::Index /*m*/,
                       Ipopt::Number* g_l, Ipopt::Number* g_u) override {
    const int stride = nx_ + nu_;
    for (int k = 0; k <= N_; ++k) {
      const int x_off = k * stride;
      for (int i = 0; i < nx_; ++i) {
        if (k == 0) {
          x_l[x_off + i] = x0_(i);
          x_u[x_off + i] = x0_(i);
        } else if (has_x_bounds_) {
          x_l[x_off + i] = std::isfinite(x_lb_(i)) ? x_lb_(i) : -kIpoptInf;
          x_u[x_off + i] = std::isfinite(x_ub_(i)) ? x_ub_(i) : kIpoptInf;
        } else {
          x_l[x_off + i] = -kIpoptInf;
          x_u[x_off + i] = kIpoptInf;
        }
      }
      if (k < N_) {
        const int u_off = x_off + nx_;
        for (int i = 0; i < nu_; ++i) {
          if (has_u_bounds_) {
            x_l[u_off + i] = std::isfinite(u_lb_(i)) ? u_lb_(i) : -kIpoptInf;
            x_u[u_off + i] = std::isfinite(u_ub_(i)) ? u_ub_(i) : kIpoptInf;
          } else {
            x_l[u_off + i] = -kIpoptInf;
            x_u[u_off + i] = kIpoptInf;
          }
        }
      }
    }

    int row = 0;
    const int shoot_rows = N_ * nx_;
    for (; row < shoot_rows; ++row) {
      g_l[row] = 0.0;
      g_u[row] = 0.0;
    }
    for (int k = 0; k < N_; ++k) {
      for (int i = 0; i < ng_path_; ++i) {
        g_l[row] = std::isfinite(path_lb_(i)) ? path_lb_(i) : -kIpoptInf;
        g_u[row] = std::isfinite(path_ub_(i)) ? path_ub_(i) : kIpoptInf;
        ++row;
      }
    }
    for (int i = 0; i < ng_term_; ++i) {
      g_l[row] = std::isfinite(term_lb_(i)) ? term_lb_(i) : -kIpoptInf;
      g_u[row] = std::isfinite(term_ub_(i)) ? term_ub_(i) : kIpoptInf;
      ++row;
    }
    return true;
  }

  bool get_starting_point(Ipopt::Index /*n*/, bool init_x, Ipopt::Number* x,
                          bool init_z, Ipopt::Number* /*z_L*/,
                          Ipopt::Number* /*z_U*/, Ipopt::Index /*m*/,
                          bool init_lambda,
                          Ipopt::Number* /*lambda*/) override {
    if (init_z || init_lambda) {
      return false;
    }
    if (init_x) {
      const int stride = nx_ + nu_;
      for (int k = 0; k <= N_; ++k) {
        const int x_off = k * stride;
        const auto idx = static_cast<std::size_t>(k);
        for (int i = 0; i < nx_; ++i) {
          x[x_off + i] = (k == 0) ? x0_(i) : x_init_[idx](i);
        }
        if (k < N_) {
          const int u_off = x_off + nx_;
          for (int i = 0; i < nu_; ++i) {
            x[u_off + i] = u_init_[idx](i);
          }
        }
      }
    }
    return true;
  }

  bool eval_f(Ipopt::Index n, const Ipopt::Number* x, bool new_x,
              Ipopt::Number& obj_value) override {
    try {
      return EvalFImpl(n, x, new_x, obj_value);
    } catch (...) {
      if (!last_exception_) last_exception_ = std::current_exception();
      return false;
    }
  }

  bool eval_grad_f(Ipopt::Index n, const Ipopt::Number* x, bool new_x,
                   Ipopt::Number* grad_f) override {
    try {
      return EvalGradFImpl(n, x, new_x, grad_f);
    } catch (...) {
      if (!last_exception_) last_exception_ = std::current_exception();
      return false;
    }
  }

  bool eval_g(Ipopt::Index n, const Ipopt::Number* x, bool new_x,
              Ipopt::Index m, Ipopt::Number* g) override {
    try {
      return EvalGImpl(n, x, new_x, m, g);
    } catch (...) {
      if (!last_exception_) last_exception_ = std::current_exception();
      return false;
    }
  }

  bool eval_jac_g(Ipopt::Index n, const Ipopt::Number* x, bool new_x,
                  Ipopt::Index m, Ipopt::Index nele_jac,
                  Ipopt::Index* iRow, Ipopt::Index* jCol,
                  Ipopt::Number* values) override {
    try {
      return EvalJacGImpl(n, x, new_x, m, nele_jac, iRow, jCol, values);
    } catch (...) {
      if (!last_exception_) last_exception_ = std::current_exception();
      return false;
    }
  }

  bool eval_h(Ipopt::Index n, const Ipopt::Number* x, bool new_x,
              Ipopt::Number obj_factor, Ipopt::Index m,
              const Ipopt::Number* lambda, bool new_lambda,
              Ipopt::Index nele_hess, Ipopt::Index* iRow,
              Ipopt::Index* jCol, Ipopt::Number* values) override {
    try {
      return EvalHImpl(n, x, new_x, obj_factor, m, lambda, new_lambda,
                       nele_hess, iRow, jCol, values);
    } catch (...) {
      if (!last_exception_) last_exception_ = std::current_exception();
      return false;
    }
  }

  [[nodiscard]] std::exception_ptr take_exception() {
    return std::exchange(last_exception_, nullptr);
  }

 private:
  bool EvalFImpl(Ipopt::Index /*n*/, const Ipopt::Number* x, bool new_x,
                 Ipopt::Number& obj_value) {
    if (new_x) {
      Unpack(x);
    }
    double cost = 0.0;
    for (int k = 0; k < N_; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      const double t_k = t0_ + static_cast<double>(k) * dt_;
      const double c = cost_.EvaluateStage(k, t_k, x_buf_[idx], u_buf_[idx]);
      if (!std::isfinite(c)) {
        return false;
      }
      cost += c;
    }
    const double t_N = t0_ + static_cast<double>(N_) * dt_;
    const double ct_val = cost_.EvaluateTerminal(t_N, x_buf_.back());
    if (!std::isfinite(ct_val)) {
      return false;
    }
    obj_value = cost + ct_val;
    return true;
  }

  bool EvalGradFImpl(Ipopt::Index n, const Ipopt::Number* x, bool new_x,
                     Ipopt::Number* grad_f) {
    if (new_x) {
      Unpack(x);
    }
    std::fill(grad_f, grad_f + n, 0.0);
    const int stride = nx_ + nu_;
    for (int k = 0; k < N_; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      const double t_k = t0_ + static_cast<double>(k) * dt_;
      cost_.QuadraticizeStage(k, t_k, x_buf_[idx], u_buf_[idx],
                              MatrixRef(Q_buf_), MatrixRef(R_buf_),
                              MatrixRef(P_buf_), VectorRef(q_buf_),
                              VectorRef(r_buf_));
      if (!q_buf_.allFinite() || !r_buf_.allFinite()) {
        return false;
      }
      const int x_off = k * stride;
      const int u_off = x_off + nx_;
      for (int i = 0; i < nx_; ++i) grad_f[x_off + i] = q_buf_(i);
      for (int i = 0; i < nu_; ++i) grad_f[u_off + i] = r_buf_(i);
    }
    const double t_N = t0_ + static_cast<double>(N_) * dt_;
    cost_.QuadraticizeTerminal(t_N, x_buf_.back(), MatrixRef(Q_buf_),
                               VectorRef(q_buf_));
    if (!q_buf_.allFinite()) {
      return false;
    }
    const int x_N_off = N_ * stride;
    for (int i = 0; i < nx_; ++i) grad_f[x_N_off + i] = q_buf_(i);
    return true;
  }

  bool EvalGImpl(Ipopt::Index /*n*/, const Ipopt::Number* x, bool new_x,
                 Ipopt::Index /*m*/, Ipopt::Number* g) {
    if (new_x) {
      Unpack(x);
    }
    for (int k = 0; k < N_; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      const double t_k = t0_ + static_cast<double>(k) * dt_;
      dynamics_.Evaluate(t_k, x_buf_[idx], u_buf_[idx], VectorRef(x_next_buf_));
      if (!x_next_buf_.allFinite()) {
        return false;
      }
      const int row_off = k * nx_;
      for (int i = 0; i < nx_; ++i) {
        g[row_off + i] = x_next_buf_(i) - x_buf_[idx + 1](i);
      }
    }
    int nl_off = N_ * nx_;
    if (ng_path_ > 0) {
      for (int k = 0; k < N_; ++k) {
        const auto idx = static_cast<std::size_t>(k);
        const double t_k = t0_ + static_cast<double>(k) * dt_;
        constraints_.EvalStage(t_k, x_buf_[idx], u_buf_[idx],
                               VectorRef(g_path_buf_), MatrixRef(C_path_buf_),
                               MatrixRef(D_path_buf_), false);
        if (!g_path_buf_.allFinite()) {
          return false;
        }
        for (int i = 0; i < ng_path_; ++i) {
          g[nl_off + i] = g_path_buf_(i);
        }
        nl_off += ng_path_;
      }
    }
    if (ng_term_ > 0) {
      const double t_N = t0_ + static_cast<double>(N_) * dt_;
      constraints_.EvalTerminal(t_N, x_buf_.back(), VectorRef(g_term_buf_),
                                MatrixRef(C_term_buf_), false);
      if (!g_term_buf_.allFinite()) {
        return false;
      }
      for (int i = 0; i < ng_term_; ++i) {
        g[nl_off + i] = g_term_buf_(i);
      }
    }
    return true;
  }

  bool EvalJacGImpl(Ipopt::Index /*n*/, const Ipopt::Number* x, bool new_x,
                    Ipopt::Index /*m*/, Ipopt::Index /*nele_jac*/,
                    Ipopt::Index* iRow, Ipopt::Index* jCol,
                    Ipopt::Number* values) {
    const int stride = nx_ + nu_;
    if (values == nullptr) {
      int pos = 0;
      for (int k = 0; k < N_; ++k) {
        const int row_off = k * nx_;
        const int xk_off = k * stride;
        const int uk_off = xk_off + nx_;
        const int xk1_off = (k + 1) * stride;
        for (int c = 0; c < nx_; ++c) {
          for (int r = 0; r < nx_; ++r) {
            iRow[pos] = row_off + r;
            jCol[pos] = xk_off + c;
            ++pos;
          }
        }
        for (int c = 0; c < nu_; ++c) {
          for (int r = 0; r < nx_; ++r) {
            iRow[pos] = row_off + r;
            jCol[pos] = uk_off + c;
            ++pos;
          }
        }
        for (int i = 0; i < nx_; ++i) {
          iRow[pos] = row_off + i;
          jCol[pos] = xk1_off + i;
          ++pos;
        }
      }
      int nl_off = N_ * nx_;
      if (ng_path_ > 0) {
        for (int k = 0; k < N_; ++k) {
          const int xk_off = k * stride;
          const int uk_off = xk_off + nx_;
          for (int c = 0; c < nx_; ++c) {
            for (int r = 0; r < ng_path_; ++r) {
              iRow[pos] = nl_off + r;
              jCol[pos] = xk_off + c;
              ++pos;
            }
          }
          for (int c = 0; c < nu_; ++c) {
            for (int r = 0; r < ng_path_; ++r) {
              iRow[pos] = nl_off + r;
              jCol[pos] = uk_off + c;
              ++pos;
            }
          }
          nl_off += ng_path_;
        }
      }
      if (ng_term_ > 0) {
        const int x_N_off = N_ * stride;
        for (int c = 0; c < nx_; ++c) {
          for (int r = 0; r < ng_term_; ++r) {
            iRow[pos] = nl_off + r;
            jCol[pos] = x_N_off + c;
            ++pos;
          }
        }
      }
      return true;
    }

    if (new_x) {
      Unpack(x);
    }
    int pos = 0;
    for (int k = 0; k < N_; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      const double t_k = t0_ + static_cast<double>(k) * dt_;
      dynamics_.Linearize(t_k, x_buf_[idx], u_buf_[idx], MatrixRef(A_buf_),
                          MatrixRef(B_buf_));
      if (!A_buf_.allFinite() || !B_buf_.allFinite()) {
        return false;
      }
      for (int c = 0; c < nx_; ++c) {
        for (int r = 0; r < nx_; ++r) {
          values[pos++] = A_buf_(r, c);
        }
      }
      for (int c = 0; c < nu_; ++c) {
        for (int r = 0; r < nx_; ++r) {
          values[pos++] = B_buf_(r, c);
        }
      }
      for (int i = 0; i < nx_; ++i) {
        values[pos++] = -1.0;
      }
    }
    if (ng_path_ > 0) {
      for (int k = 0; k < N_; ++k) {
        const auto idx = static_cast<std::size_t>(k);
        const double t_k = t0_ + static_cast<double>(k) * dt_;
        constraints_.EvalStage(t_k, x_buf_[idx], u_buf_[idx],
                               VectorRef(g_path_buf_), MatrixRef(C_path_buf_),
                               MatrixRef(D_path_buf_), true);
        if (!C_path_buf_.allFinite() || !D_path_buf_.allFinite()) {
          return false;
        }
        for (int c = 0; c < nx_; ++c) {
          for (int r = 0; r < ng_path_; ++r) {
            values[pos++] = C_path_buf_(r, c);
          }
        }
        for (int c = 0; c < nu_; ++c) {
          for (int r = 0; r < ng_path_; ++r) {
            values[pos++] = D_path_buf_(r, c);
          }
        }
      }
    }
    if (ng_term_ > 0) {
      const double t_N = t0_ + static_cast<double>(N_) * dt_;
      constraints_.EvalTerminal(t_N, x_buf_.back(), VectorRef(g_term_buf_),
                                MatrixRef(C_term_buf_), true);
      if (!C_term_buf_.allFinite()) {
        return false;
      }
      for (int c = 0; c < nx_; ++c) {
        for (int r = 0; r < ng_term_; ++r) {
          values[pos++] = C_term_buf_(r, c);
        }
      }
    }
    return true;
  }

  // Lower-triangular sparse block-diagonal Gauss-Newton Hessian of the
  // objective scaled by obj_factor: blocks Q_k (nx x nx), P_k (nu x nx cross
  // term), and R_k (nu x nu), optionally damped by hess_reg_ * I.
  bool EvalHImpl(Ipopt::Index /*n*/, const Ipopt::Number* x, bool new_x,
                 Ipopt::Number obj_factor, Ipopt::Index /*m*/,
                 const Ipopt::Number* /*lambda*/, bool /*new_lambda*/,
                 Ipopt::Index /*nele_hess*/, Ipopt::Index* iRow,
                 Ipopt::Index* jCol, Ipopt::Number* values) {
    const int stride = nx_ + nu_;
    if (values == nullptr) {
      int pos = 0;
      for (int k = 0; k < N_; ++k) {
        const int x_off = k * stride;
        const int u_off = x_off + nx_;
        for (int c = 0; c < nx_; ++c) {
          for (int r = c; r < nx_; ++r) {
            iRow[pos] = x_off + r;
            jCol[pos] = x_off + c;
            ++pos;
          }
        }
        for (int c = 0; c < nx_; ++c) {
          for (int r = 0; r < nu_; ++r) {
            iRow[pos] = u_off + r;
            jCol[pos] = x_off + c;
            ++pos;
          }
        }
        for (int c = 0; c < nu_; ++c) {
          for (int r = c; r < nu_; ++r) {
            iRow[pos] = u_off + r;
            jCol[pos] = u_off + c;
            ++pos;
          }
        }
      }
      const int x_N_off = N_ * stride;
      for (int c = 0; c < nx_; ++c) {
        for (int r = c; r < nx_; ++r) {
          iRow[pos] = x_N_off + r;
          jCol[pos] = x_N_off + c;
          ++pos;
        }
      }
      return true;
    }

    if (new_x) {
      if (x == nullptr) {
        return false;
      }
      Unpack(x);
    }
    const double reg =
        (obj_factor == 0.0 && hess_reg_ <= 0.0) ? 1e-12 : hess_reg_;
    int pos = 0;
    for (int k = 0; k < N_; ++k) {
      const auto idx = static_cast<std::size_t>(k);
      const double t_k = t0_ + static_cast<double>(k) * dt_;
      cost_.QuadraticizeStage(k, t_k, x_buf_[idx], u_buf_[idx],
                              MatrixRef(Q_buf_), MatrixRef(R_buf_),
                              MatrixRef(P_buf_), VectorRef(q_buf_),
                              VectorRef(r_buf_));
      if (!Q_buf_.allFinite() || !R_buf_.allFinite() || !P_buf_.allFinite()) {
        return false;
      }
      for (int c = 0; c < nx_; ++c) {
        for (int r = c; r < nx_; ++r) {
          double v = obj_factor * Q_buf_(r, c);
          if (r == c) v += reg;
          values[pos++] = v;
        }
      }
      for (int c = 0; c < nx_; ++c) {
        for (int r = 0; r < nu_; ++r) {
          values[pos++] = obj_factor * P_buf_(r, c);
        }
      }
      for (int c = 0; c < nu_; ++c) {
        for (int r = c; r < nu_; ++r) {
          double v = obj_factor * R_buf_(r, c);
          if (r == c) v += reg;
          values[pos++] = v;
        }
      }
    }
    const double t_N = t0_ + static_cast<double>(N_) * dt_;
    cost_.QuadraticizeTerminal(t_N, x_buf_.back(), MatrixRef(Q_buf_),
                               VectorRef(q_buf_));
    if (!Q_buf_.allFinite()) {
      return false;
    }
    for (int c = 0; c < nx_; ++c) {
      for (int r = c; r < nx_; ++r) {
        double v = obj_factor * Q_buf_(r, c);
        if (r == c) v += reg;
        values[pos++] = v;
      }
    }
    return true;
  }

 public:
  void finalize_solution(Ipopt::SolverReturn status, Ipopt::Index /*n*/,
                         const Ipopt::Number* x, const Ipopt::Number* /*z_L*/,
                         const Ipopt::Number* /*z_U*/, Ipopt::Index m,
                         const Ipopt::Number* g,
                         const Ipopt::Number* /*lambda*/,
                         Ipopt::Number obj_value,
                         const Ipopt::IpoptData* /*ip_data*/,
                         Ipopt::IpoptCalculatedQuantities* /*ip_cq*/) override {
    final_status_ = static_cast<int>(status);
    final_obj_ = obj_value;
    if (x != nullptr) {
      Unpack(x);
      x_sol_ = x_buf_;
      u_sol_ = u_buf_;
    }
    if (g != nullptr) {
      double max_def = 0.0;
      for (int i = 0; i < N_ * nx_ && i < m; ++i) {
        max_def = std::max(max_def, std::abs(g[i]));
      }
      max_defect_ = max_def;
    }
  }

  [[nodiscard]] int final_status() const { return final_status_; }
  [[nodiscard]] double final_obj() const { return final_obj_; }
  [[nodiscard]] double max_defect() const { return max_defect_; }
  [[nodiscard]] const std::vector<Vector>& x_sol() const { return x_sol_; }
  [[nodiscard]] const std::vector<Vector>& u_sol() const { return u_sol_; }

 private:
  void Unpack(const Ipopt::Number* z) {
    const int stride = nx_ + nu_;
    for (int k = 0; k <= N_; ++k) {
      const int x_off = k * stride;
      const auto idx = static_cast<std::size_t>(k);
      for (int i = 0; i < nx_; ++i) x_buf_[idx](i) = z[x_off + i];
      if (k < N_) {
        const int u_off = x_off + nx_;
        for (int i = 0; i < nu_; ++i) u_buf_[idx](i) = z[u_off + i];
      }
    }
  }

  const DiscreteDynamics& dynamics_;
  const CostModel& cost_;
  const ConstraintSet& constraints_;
  int N_ = 0;
  int nx_ = 0;
  int nu_ = 0;
  double dt_ = 0.01;
  double t0_ = 0.0;
  Vector x0_;
  std::vector<Vector> x_init_;
  std::vector<Vector> u_init_;
  bool has_u_bounds_ = false;
  Vector u_lb_;
  Vector u_ub_;
  bool has_x_bounds_ = false;
  Vector x_lb_;
  Vector x_ub_;
  double hess_reg_ = 0.0;

  int ng_path_ = 0;
  int ng_term_ = 0;
  int n_vars_ = 0;
  int n_constr_ = 0;
  int nnz_jac_ = 0;
  int nnz_hess_ = 0;

  Vector path_lb_;
  Vector path_ub_;
  Vector term_lb_;
  Vector term_ub_;
  Vector g_path_buf_;
  Matrix C_path_buf_;
  Matrix D_path_buf_;
  Vector g_term_buf_;
  Matrix C_term_buf_;

  std::vector<Vector> x_buf_;
  std::vector<Vector> u_buf_;
  Vector x_next_buf_;
  Matrix A_buf_;
  Matrix B_buf_;
  Matrix Q_buf_;
  Matrix R_buf_;
  Matrix P_buf_;
  Vector q_buf_;
  Vector r_buf_;

  int final_status_ = -1;
  double final_obj_ = std::numeric_limits<double>::quiet_NaN();
  double max_defect_ = std::numeric_limits<double>::quiet_NaN();
  std::vector<Vector> x_sol_;
  std::vector<Vector> u_sol_;
  std::exception_ptr last_exception_;
};

}  // namespace
#endif  // CT_USE_IPOPT

DmsSolver::Result DmsSolver::Solve(const ConstVectorRef& x0,
                                   StateFeedbackPolicy& policy, double t0) {
  if (horizon_ <= 0) {
    throw std::runtime_error("DmsSolver is unconfigured");
  }
  detail::CheckSize(x0, nx_, "x0");

  if (policy.nx() != nx_ || policy.nu() != nu_ ||
      policy.num_steps() != horizon_) {
    policy.Resize(nx_, nu_, horizon_);
  }

#ifndef CT_USE_IPOPT
  (void)t0;
  throw std::runtime_error(
      "DmsSolver::Solve requires CT_ENABLE_IPOPT=ON with IPOPT installed");
#else
  x_nom_[0] = x0;
  double init_cost = 0.0;
  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    init_cost += cost_.EvaluateStage(k, t0 + static_cast<double>(k) * dt_,
                                     x_nom_[idx], u_nom_[idx]);
  }
  init_cost += cost_.EvaluateTerminal(t0 + static_cast<double>(horizon_) * dt_,
                                      x_nom_.back());

  auto* raw_nlp =
      new CtDmsTNLP(dynamics_, cost_, constraints_, horizon_, dt_, t0, x0,
                    x_nom_, u_nom_, has_u_bounds_, u_lb_, u_ub_, has_x_bounds_,
                    x_lb_, x_ub_, opts_.hessian_regularization);
  Ipopt::SmartPtr<Ipopt::TNLP> nlp(raw_nlp);

  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
  // Configure IPOPT with either the exact Gauss-Newton stagewise Hessian
  // above or limited-memory BFGS when custom non-convex Hessians are skipped.
  Ipopt::SmartPtr<Ipopt::OptionsList> ip_opts = app->Options();
  ip_opts->SetIntegerValue("print_level", opts_.print_level);
  ip_opts->SetStringValue("sb", opts_.print_level == 0 ? "yes" : "no");
  ip_opts->SetIntegerValue("max_iter", opts_.max_iterations);
  ip_opts->SetNumericValue("tol", opts_.tol);
  ip_opts->SetNumericValue("constr_viol_tol", opts_.constr_viol_tol);
  ip_opts->SetNumericValue("acceptable_tol", opts_.acceptable_tol);
  ip_opts->SetStringValue("hessian_approximation",
                          opts_.hessian_mode == HessianMode::kExactGaussNewton
                              ? "exact"
                              : "limited-memory");
  ip_opts->SetStringValue("mu_strategy", "adaptive");

  const Ipopt::ApplicationReturnStatus init_stat = app->Initialize();
  if (init_stat != Ipopt::Solve_Succeeded) {
    throw std::runtime_error("Failed to initialize IPOPT Application");
  }

  const Ipopt::ApplicationReturnStatus solve_stat = app->OptimizeTNLP(nlp);
  if (std::exception_ptr cb_err = raw_nlp->take_exception()) {
    nlp = nullptr;
    std::rethrow_exception(cb_err);
  }
  x_nom_ = raw_nlp->x_sol();
  u_nom_ = raw_nlp->u_sol();

  Result res;
  res.initial_cost = init_cost;
  res.final_cost = raw_nlp->final_obj();
  res.max_defect_norm = raw_nlp->max_defect();
  res.status = static_cast<int>(solve_stat);
  res.converged = (solve_stat == Ipopt::Solve_Succeeded ||
                   solve_stat == Ipopt::Solved_To_Acceptable_Level);
  Ipopt::SmartPtr<Ipopt::SolveStatistics> stats = app->Statistics();
  if (Ipopt::IsValid(stats)) {
    res.iterations = stats->IterationCount();
  }
  res.max_constraint_violation =
      constraints_.empty()
          ? 0.0
          : constraints_.ComputeViolation(t0, dt_, x_nom_, u_nom_);

  const Matrix K_zero = Matrix::Zero(nu_, nx_);
  for (int k = 0; k < horizon_; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    policy.SetTimeStep(k, t0 + static_cast<double>(k) * dt_, x_nom_[idx],
                       u_nom_[idx], K_zero);
  }
  return res;
#endif
}

}  // namespace ct
