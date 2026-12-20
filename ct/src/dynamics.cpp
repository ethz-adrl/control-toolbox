#include "ct/dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#if defined(__unix__) || defined(__APPLE__)
#include <dlfcn.h>
#endif

namespace ct {

FiniteDiffLinearizer::FiniteDiffLinearizer(int nx, int nu, int ny, double eps,
                                           Scheme scheme)
    : scheme_(scheme) {
  set_eps(eps);
  Resize(nx, nu, ny);
}

void FiniteDiffLinearizer::Resize(int nx, int nu, int ny) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  const int resolved_ny = (ny <= 0) ? nx : ny;
  detail::CheckPositive(resolved_ny, "ny");

  nx_ = nx;
  nu_ = nu;
  ny_ = resolved_ny;

  x_pert_.resize(nx_);
  u_pert_.resize(nu_);
  y_plus_.resize(ny_);
  y_minus_.resize(ny_);
}

void FiniteDiffLinearizer::set_eps(double eps) {
  if (!std::isfinite(eps) || eps <= 0.0) {
    throw std::invalid_argument(
        "FiniteDiffLinearizer eps must be finite and > 0");
  }
  eps_ = eps;
}

void FiniteDiffLinearizer::Linearize(const MapFn& fn, double t,
                                     const ConstVectorRef& x,
                                     const ConstVectorRef& u, MatrixRef A,
                                     MatrixRef B) const {
  if (!fn) {
    throw std::runtime_error("FiniteDiffLinearizer map function is empty");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckShape(A, ny_, nx_, "A");
  detail::CheckShape(B, ny_, nu_, "B");

  if (scheme_ == Scheme::kForward) {
    fn(t, x, u, y_minus_);
    LinearizeWithNominal(fn, t, x, u, y_minus_, A, B);
    return;
  }

  x_pert_ = x;
  u_pert_ = u;

  for (int j = 0; j < nx_; ++j) {
    const double h = eps_ * std::max(1.0, std::abs(x(j)));
    x_pert_(j) = x(j) + h;
    fn(t, x_pert_, u, y_plus_);
    x_pert_(j) = x(j) - h;
    fn(t, x_pert_, u, y_minus_);
    x_pert_(j) = x(j);
    A.col(j).noalias() = (y_plus_ - y_minus_) / (2.0 * h);
  }

  for (int j = 0; j < nu_; ++j) {
    const double h = eps_ * std::max(1.0, std::abs(u(j)));
    u_pert_(j) = u(j) + h;
    fn(t, x, u_pert_, y_plus_);
    u_pert_(j) = u(j) - h;
    fn(t, x, u_pert_, y_minus_);
    u_pert_(j) = u(j);
    B.col(j).noalias() = (y_plus_ - y_minus_) / (2.0 * h);
  }
}

void FiniteDiffLinearizer::LinearizeWithNominal(
    const MapFn& fn, double t, const ConstVectorRef& x, const ConstVectorRef& u,
    const ConstVectorRef& y0, MatrixRef A, MatrixRef B) const {
  if (!fn) {
    throw std::runtime_error("FiniteDiffLinearizer map function is empty");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckSize(y0, ny_, "y0");
  detail::CheckShape(A, ny_, nx_, "A");
  detail::CheckShape(B, ny_, nu_, "B");

  x_pert_ = x;
  u_pert_ = u;

  for (int j = 0; j < nx_; ++j) {
    const double h = eps_ * std::max(1.0, std::abs(x(j)));
    x_pert_(j) = x(j) + h;
    fn(t, x_pert_, u, y_plus_);
    x_pert_(j) = x(j);
    A.col(j).noalias() = (y_plus_ - y0) / h;
  }

  for (int j = 0; j < nu_; ++j) {
    const double h = eps_ * std::max(1.0, std::abs(u(j)));
    u_pert_(j) = u(j) + h;
    fn(t, x, u_pert_, y_plus_);
    u_pert_(j) = u(j);
    B.col(j).noalias() = (y_plus_ - y0) / h;
  }
}

void FiniteDiffLinearizer::LinearizeStateWithNominal(const MapFn& fn, double t,
                                                     const ConstVectorRef& x,
                                                     const ConstVectorRef& u,
                                                     const ConstVectorRef& y0,
                                                     MatrixRef A) const {
  if (!fn) {
    throw std::runtime_error("FiniteDiffLinearizer map function is empty");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckSize(y0, ny_, "y0");
  detail::CheckShape(A, ny_, nx_, "A");

  x_pert_ = x;
  for (int j = 0; j < nx_; ++j) {
    const double h = eps_ * std::max(1.0, std::abs(x(j)));
    x_pert_(j) = x(j) + h;
    fn(t, x_pert_, u, y_plus_);
    x_pert_(j) = x(j);
    A.col(j).noalias() = (y_plus_ - y0) / h;
  }
}

DiscreteDynamics::DiscreteDynamics(int nx, int nu, DiscreteDynamicsFn step_fn,
                                   LinearizeFn linearize_fn, double fd_eps,
                                   FdScheme fd_scheme) {
  Configure(nx, nu, std::move(step_fn), std::move(linearize_fn), nullptr,
            fd_eps, fd_scheme);
}

DiscreteDynamics::DiscreteDynamics(int nx, int nu, DiscreteDynamicsFn step_fn,
                                   LinearizeFn linearize_fn,
                                   EvalAndLinearizeFn step_and_lin_fn,
                                   double fd_eps, FdScheme fd_scheme) {
  Configure(nx, nu, std::move(step_fn), std::move(linearize_fn),
            std::move(step_and_lin_fn), fd_eps, fd_scheme);
}

void DiscreteDynamics::Configure(int nx, int nu, DiscreteDynamicsFn step_fn,
                                 LinearizeFn linearize_fn, double fd_eps,
                                 FdScheme fd_scheme) {
  Configure(nx, nu, std::move(step_fn), std::move(linearize_fn), nullptr,
            fd_eps, fd_scheme);
}

void DiscreteDynamics::Configure(int nx, int nu, DiscreteDynamicsFn step_fn,
                                 LinearizeFn linearize_fn,
                                 EvalAndLinearizeFn step_and_lin_fn,
                                 double fd_eps, FdScheme fd_scheme) {
  if (!step_fn) {
    throw std::invalid_argument("DiscreteDynamics step_fn must not be empty");
  }
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  nx_ = nx;
  nu_ = nu;
  step_fn_ = std::move(step_fn);
  linearize_fn_ = std::move(linearize_fn);
  step_and_lin_fn_ = std::move(step_and_lin_fn);
  fd_.set_eps(fd_eps);
  fd_.set_scheme(fd_scheme);
  fd_.Resize(nx_, nu_, nx_);
}

void DiscreteDynamics::Evaluate(double t, const ConstVectorRef& x,
                                const ConstVectorRef& u,
                                VectorRef x_next) const {
  if (!step_fn_) {
    throw std::runtime_error("DiscreteDynamics is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckSize(x_next, nx_, "x_next");
  step_fn_(t, x, u, x_next);
}

void DiscreteDynamics::Linearize(double t, const ConstVectorRef& x,
                                 const ConstVectorRef& u, MatrixRef A,
                                 MatrixRef B) const {
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckShape(A, nx_, nx_, "A");
  detail::CheckShape(B, nx_, nu_, "B");
  if (linearize_fn_) {
    linearize_fn_(t, x, u, A, B);
    return;
  }
  fd_.Linearize(step_fn_, t, x, u, A, B);
}

void DiscreteDynamics::LinearizeAt(double t, const ConstVectorRef& x,
                                   const ConstVectorRef& u,
                                   const ConstVectorRef& x_next_nominal,
                                   MatrixRef A, MatrixRef B) const {
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckShape(A, nx_, nx_, "A");
  detail::CheckShape(B, nx_, nu_, "B");
  if (linearize_fn_) {
    linearize_fn_(t, x, u, A, B);
    return;
  }
  if (fd_.scheme() == FdScheme::kForward) {
    fd_.LinearizeWithNominal(step_fn_, t, x, u, x_next_nominal, A, B);
    return;
  }
  fd_.Linearize(step_fn_, t, x, u, A, B);
}

void DiscreteDynamics::EvaluateAndLinearize(double t, const ConstVectorRef& x,
                                            const ConstVectorRef& u,
                                            VectorRef x_next, MatrixRef A,
                                            MatrixRef B) const {
  if (!step_fn_) {
    throw std::runtime_error("DiscreteDynamics is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckSize(x_next, nx_, "x_next");
  detail::CheckShape(A, nx_, nx_, "A");
  detail::CheckShape(B, nx_, nu_, "B");
  // Dispatch tier: (1) fused integrator/Pinocchio pass sharing stage evals,
  // (2) step + caller analytic Jacobian, or (3) forward FD reusing x_next as
  // the unperturbed nominal evaluation (avoids an extra step_fn_ call).
  if (step_and_lin_fn_) {
    step_and_lin_fn_(t, x, u, x_next, A, B);
    return;
  }
  step_fn_(t, x, u, x_next);
  if (linearize_fn_) {
    linearize_fn_(t, x, u, A, B);
    return;
  }
  if (fd_.scheme() == FdScheme::kForward) {
    fd_.LinearizeWithNominal(step_fn_, t, x, u, x_next, A, B);
    return;
  }
  fd_.Linearize(step_fn_, t, x, u, A, B);
}

RK4Integrator::RK4Integrator(int nx, int nu, ContinuousOdeFn ode_fn,
                             LinearizeFn jacobian_fn,
                             EvalAndLinearizeFn eval_and_lin_fn) {
  Configure(nx, nu, std::move(ode_fn), std::move(jacobian_fn),
            std::move(eval_and_lin_fn));
}

void RK4Integrator::Configure(int nx, int nu, ContinuousOdeFn ode_fn,
                              LinearizeFn jacobian_fn,
                              EvalAndLinearizeFn eval_and_lin_fn) {
  if (!ode_fn) {
    throw std::invalid_argument("RK4Integrator ode_fn must not be empty");
  }
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  nx_ = nx;
  nu_ = nu;
  ode_fn_ = std::move(ode_fn);
  jacobian_fn_ = std::move(jacobian_fn);
  eval_and_lin_fn_ = std::move(eval_and_lin_fn);

  k1_.resize(nx_);
  k2_.resize(nx_);
  k3_.resize(nx_);
  k4_.resize(nx_);
  x_cur_.resize(nx_);
  x_tmp_.resize(nx_);

  ac_.resize(nx_, nx_);
  bc_.resize(nx_, nu_);
  phi_x_.resize(nx_, nx_);
  phi_u_.resize(nx_, nu_);
  s1x_.resize(nx_, nx_);
  s2x_.resize(nx_, nx_);
  s3x_.resize(nx_, nx_);
  s4x_.resize(nx_, nx_);
  s1u_.resize(nx_, nu_);
  s2u_.resize(nx_, nu_);
  s3u_.resize(nx_, nu_);
  s4u_.resize(nx_, nu_);
  tmp_xx_.resize(nx_, nx_);
  tmp_xu_.resize(nx_, nu_);
}

// Propagates RK4 states and/or discrete variational sensitivities
// (Phi_x = dx_{t+dt}/dx_t, Phi_u = dx_{t+dt}/du) in a single pass.
bool RK4Integrator::StepImpl(double t, double dt, const ConstVectorRef& x,
                             const ConstVectorRef& u, VectorRef* x_out,
                             MatrixRef* A_out, MatrixRef* B_out, int substeps,
                             const StepObserverFn& observer) const {
  if (!ode_fn_) {
    throw std::runtime_error("RK4Integrator is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  const bool need_x = (x_out != nullptr);
  const bool need_jac = (A_out != nullptr && B_out != nullptr);
  if (need_x) {
    detail::CheckSize(*x_out, nx_, "x_next");
  }
  if (need_jac) {
    detail::CheckShape(*A_out, nx_, nx_, "A");
    detail::CheckShape(*B_out, nx_, nu_, "B");
    if (!jacobian_fn_ && !eval_and_lin_fn_) {
      throw std::runtime_error(
          "RK4Integrator sensitivity propagation requires jacobian_fn or "
          "eval_and_lin_fn");
    }
    phi_x_.setIdentity();
    phi_u_.setZero();
  }
  detail::CheckPositive(substeps, "substeps");

  const double h = dt / static_cast<double>(substeps);
  const double half_h = 0.5 * h;
  const double sixth_h = h / 6.0;

  x_cur_ = x;
  double t_cur = t;
  if (observer && !observer(t_cur, x_cur_)) {
    if (need_x) {
      *x_out = x_cur_;
    }
    return false;
  }

  auto eval_stage = [&](double t_st, const ConstVectorRef& x_st, VectorRef k_st,
                        bool need_k_st) {
    if (need_jac) {
      if (eval_and_lin_fn_) {
        eval_and_lin_fn_(t_st, x_st, u, k_st, ac_, bc_);
      } else {
        if (need_k_st) {
          ode_fn_(t_st, x_st, u, k_st);
        }
        jacobian_fn_(t_st, x_st, u, ac_, bc_);
      }
    } else if (need_k_st) {
      ode_fn_(t_st, x_st, u, k_st);
    }
  };

  for (int s = 0; s < substeps; ++s) {
    const bool advance_state = need_x || observer || (s + 1 < substeps);

    eval_stage(t_cur, x_cur_, k1_, true);
    if (need_jac) {
      s1x_.noalias() = ac_ * phi_x_;
      s1u_ = bc_;
      s1u_.noalias() += ac_ * phi_u_;
    }

    x_tmp_.noalias() = x_cur_ + half_h * k1_;
    eval_stage(t_cur + half_h, x_tmp_, k2_, true);
    if (need_jac) {
      tmp_xx_.noalias() = phi_x_ + half_h * s1x_;
      tmp_xu_.noalias() = phi_u_ + half_h * s1u_;
      s2x_.noalias() = ac_ * tmp_xx_;
      s2u_ = bc_;
      s2u_.noalias() += ac_ * tmp_xu_;
    }

    x_tmp_.noalias() = x_cur_ + half_h * k2_;
    eval_stage(t_cur + half_h, x_tmp_, k3_, true);
    if (need_jac) {
      tmp_xx_.noalias() = phi_x_ + half_h * s2x_;
      tmp_xu_.noalias() = phi_u_ + half_h * s2u_;
      s3x_.noalias() = ac_ * tmp_xx_;
      s3u_ = bc_;
      s3u_.noalias() += ac_ * tmp_xu_;
    }

    x_tmp_.noalias() = x_cur_ + h * k3_;
    eval_stage(t_cur + h, x_tmp_, k4_, advance_state);
    if (need_jac) {
      tmp_xx_.noalias() = phi_x_ + h * s3x_;
      tmp_xu_.noalias() = phi_u_ + h * s3u_;
      s4x_.noalias() = ac_ * tmp_xx_;
      s4u_ = bc_;
      s4u_.noalias() += ac_ * tmp_xu_;

      phi_x_.noalias() += sixth_h * (s1x_ + 2.0 * s2x_ + 2.0 * s3x_ + s4x_);
      phi_u_.noalias() += sixth_h * (s1u_ + 2.0 * s2u_ + 2.0 * s3u_ + s4u_);
    }

    if (advance_state) {
      x_cur_.noalias() += sixth_h * (k1_ + 2.0 * k2_ + 2.0 * k3_ + k4_);
      t_cur += h;
      if (observer && !observer(t_cur, x_cur_)) {
        if (need_x) {
          *x_out = x_cur_;
        }
        return false;
      }
    }
  }

  if (need_x) {
    *x_out = x_cur_;
  }
  if (need_jac) {
    *A_out = phi_x_;
    *B_out = phi_u_;
  }
  return true;
}

void RK4Integrator::Step(double t, double dt, const ConstVectorRef& x,
                         const ConstVectorRef& u, VectorRef x_next,
                         int substeps) const {
  StepImpl(t, dt, x, u, &x_next, nullptr, nullptr, substeps, nullptr);
}

bool RK4Integrator::StepWithObserver(double t, double dt,
                                     const ConstVectorRef& x,
                                     const ConstVectorRef& u, VectorRef x_next,
                                     int substeps,
                                     const StepObserverFn& observer) const {
  return StepImpl(t, dt, x, u, &x_next, nullptr, nullptr, substeps, observer);
}

void RK4Integrator::LinearizeStep(double t, double dt, const ConstVectorRef& x,
                                  const ConstVectorRef& u, MatrixRef A,
                                  MatrixRef B, int substeps) const {
  StepImpl(t, dt, x, u, nullptr, &A, &B, substeps, nullptr);
}

void RK4Integrator::StepAndLinearize(double t, double dt,
                                     const ConstVectorRef& x,
                                     const ConstVectorRef& u, VectorRef x_next,
                                     MatrixRef A, MatrixRef B,
                                     int substeps) const {
  StepImpl(t, dt, x, u, &x_next, &A, &B, substeps, nullptr);
}

DiscreteDynamics RK4Integrator::AsDiscreteDynamics(
    double dt, int substeps, double fd_eps,
    FiniteDiffLinearizer::Scheme fd_scheme) const {
  detail::CheckPositive(substeps, "substeps");
  if (!ode_fn_) {
    throw std::runtime_error("RK4Integrator is unconfigured");
  }
  // Copy *this so the returned DiscreteDynamics owns independent pre-allocated
  // stage buffers safe against lifetime or finite-diff re-entrancy.
  RK4Integrator integr = *this;
  LinearizeFn lin_fn;
  EvalAndLinearizeFn step_and_lin_fn;
  if (has_analytic_jacobian()) {
    lin_fn = [integr, dt, substeps](double t, const ConstVectorRef& x,
                                    const ConstVectorRef& u, MatrixRef A,
                                    MatrixRef B) {
      integr.LinearizeStep(t, dt, x, u, A, B, substeps);
    };
    step_and_lin_fn = [integr, dt, substeps](double t, const ConstVectorRef& x,
                                             const ConstVectorRef& u,
                                             VectorRef x_next, MatrixRef A,
                                             MatrixRef B) {
      integr.StepAndLinearize(t, dt, x, u, x_next, A, B, substeps);
    };
  }
  return {nx_,
          nu_,
          [integr, dt, substeps](double t, const ConstVectorRef& x,
                                 const ConstVectorRef& u, VectorRef x_next) {
            integr.Step(t, dt, x, u, x_next, substeps);
          },
          std::move(lin_fn),
          std::move(step_and_lin_fn),
          fd_eps,
          fd_scheme};
}

DiscreteDynamics RK4Integrator::AsDiscreteDynamics(
    double dt, int substeps, LinearizeFn continuous_jacobian_fn,
    double fd_eps) const {
  detail::CheckPositive(substeps, "substeps");
  if (!ode_fn_) {
    throw std::runtime_error("RK4Integrator is unconfigured");
  }
  if (!continuous_jacobian_fn) {
    return AsDiscreteDynamics(dt, substeps, fd_eps);
  }
  RK4Integrator integr = *this;
  integr.jacobian_fn_ = std::move(continuous_jacobian_fn);
  integr.eval_and_lin_fn_ = nullptr;
  return integr.AsDiscreteDynamics(dt, substeps, fd_eps);
}

namespace {

std::shared_ptr<void> OpenSharedLibrary(const std::string& library_path) {
#if defined(__unix__) || defined(__APPLE__)
  if (library_path.empty()) {
    throw std::invalid_argument("library_path must not be empty");
  }
  void* raw_handle = dlopen(library_path.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (raw_handle == nullptr) {
    const char* err = dlerror();
    throw std::runtime_error("Failed to open shared library '" + library_path +
                             "': " + (err != nullptr ? err : "unknown error"));
  }
  return {raw_handle, [](void* handle) {
            if (handle != nullptr) {
              dlclose(handle);
            }
          }};
#else
  (void)library_path;
  throw std::runtime_error("FromCLibrary is only supported on POSIX platforms");
#endif
}

template <typename FnPtr>
FnPtr LoadCSymbol(const std::shared_ptr<void>& handle,
                  const std::string& library_path, const std::string& symbol) {
#if defined(__unix__) || defined(__APPLE__)
  if (symbol.empty()) {
    throw std::invalid_argument("C symbol name must not be empty");
  }
  dlerror();
  void* raw_sym = dlsym(handle.get(), symbol.c_str());
  const char* err = dlerror();
  if (err != nullptr || raw_sym == nullptr) {
    throw std::runtime_error("Failed to resolve symbol '" + symbol + "' in '" +
                             library_path +
                             "': " + (err != nullptr ? err : "null symbol"));
  }
#if defined(__GNUC__) || defined(__clang__)
  return __extension__ reinterpret_cast<FnPtr>(raw_sym);
#else
  return reinterpret_cast<FnPtr>(raw_sym);
#endif
#else
  (void)handle;
  (void)library_path;
  (void)symbol;
  return nullptr;
#endif
}

std::pair<ContinuousOdeFn, LinearizeFn> LoadCOdeAndJacobian(
    int nx, int nu, const std::string& library_path,
    const std::string& ode_symbol, const std::string& lin_symbol) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  auto lib = OpenSharedLibrary(library_path);
  auto ode_sym = LoadCSymbol<CContinuousOdeFn>(lib, library_path, ode_symbol);

  Vector x_buf = Vector::Zero(nx);
  Vector u_buf = Vector::Zero(nu);
  Vector out_buf = Vector::Zero(nx);
  ContinuousOdeFn ode_fn = [lib, ode_sym, x_buf, u_buf, out_buf](
                               double t, const ConstVectorRef& x,
                               const ConstVectorRef& u,
                               VectorRef x_dot) mutable {
    x_buf = x;
    u_buf = u;
    ode_sym(t, x_buf.data(), u_buf.data(), out_buf.data());
    x_dot = out_buf;
  };

  LinearizeFn lin_fn;
  if (!lin_symbol.empty()) {
    auto lin_sym = LoadCSymbol<CLinearizeFn>(lib, library_path, lin_symbol);
    Matrix A_buf = Matrix::Zero(nx, nx);
    Matrix B_buf = Matrix::Zero(nx, nu);
    lin_fn = [lib, lin_sym, x_buf, u_buf, A_buf, B_buf](
                 double t, const ConstVectorRef& x, const ConstVectorRef& u,
                 MatrixRef A, MatrixRef B) mutable {
      x_buf = x;
      u_buf = u;
      lin_sym(t, x_buf.data(), u_buf.data(), A_buf.data(), B_buf.data());
      A = A_buf;
      B = B_buf;
    };
  }
  return {std::move(ode_fn), std::move(lin_fn)};
}

bool FactorizeLUInPlace(Matrix& m, std::vector<int>& piv) {
  if (!m.allFinite()) {
    return false;
  }
  const int n = static_cast<int>(m.rows());
  for (int k = 0; k < n; ++k) {
    int pivot_row = k;
    double max_val = std::abs(m(k, k));
    for (int i = k + 1; i < n; ++i) {
      const double v = std::abs(m(i, k));
      if (v > max_val) {
        max_val = v;
        pivot_row = i;
      }
    }
    if (!std::isfinite(max_val) || max_val < 1e-14) {
      return false;
    }
    piv[static_cast<std::size_t>(k)] = pivot_row;
    if (pivot_row != k) {
      m.row(k).swap(m.row(pivot_row));
    }
    const double inv_diag = 1.0 / m(k, k);
    for (int i = k + 1; i < n; ++i) {
      const double mult = m(i, k) * inv_diag;
      m(i, k) = mult;
      for (int j = k + 1; j < n; ++j) {
        m(i, j) -= mult * m(k, j);
      }
    }
  }
  return true;
}

template <typename Derived>
void SolveLUInPlace(const Matrix& lu, const std::vector<int>& piv,
                    Derived rhs_and_sol) {
  const int n = static_cast<int>(lu.rows());
  const int cols = static_cast<int>(rhs_and_sol.cols());
  for (int k = 0; k < n; ++k) {
    const int swap_row = piv[static_cast<std::size_t>(k)];
    if (swap_row != k) {
      rhs_and_sol.row(k).swap(rhs_and_sol.row(swap_row));
    }
  }
  // Forward substitution L y = P b (unit lower diagonal)
  for (int i = 0; i < n; ++i) {
    for (int k = 0; k < i; ++k) {
      const double lij = lu(i, k);
      for (int c = 0; c < cols; ++c) {
        rhs_and_sol(i, c) -= lij * rhs_and_sol(k, c);
      }
    }
  }
  // Backward substitution U x = y
  for (int i = n - 1; i >= 0; --i) {
    const double inv_diag = 1.0 / lu(i, i);
    for (int k = i + 1; i < n && k < n; ++k) {
      const double uik = lu(i, k);
      for (int c = 0; c < cols; ++c) {
        rhs_and_sol(i, c) -= uik * rhs_and_sol(k, c);
      }
    }
    for (int c = 0; c < cols; ++c) {
      rhs_and_sol(i, c) *= inv_diag;
    }
  }
}

}  // namespace

DiscreteDynamics DiscreteDynamics::FromCLibrary(int nx, int nu,
                                                const std::string& library_path,
                                                const std::string& step_symbol,
                                                const std::string& lin_symbol,
                                                double fd_eps,
                                                FdScheme fd_scheme) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  auto lib = OpenSharedLibrary(library_path);
  auto step_sym = LoadCSymbol<CDiscreteStepFn>(lib, library_path, step_symbol);

  Vector x_buf = Vector::Zero(nx);
  Vector u_buf = Vector::Zero(nu);
  Vector out_buf = Vector::Zero(nx);
  auto step_fn = [lib, step_sym, x_buf, u_buf, out_buf](
                     double t, const ConstVectorRef& x, const ConstVectorRef& u,
                     VectorRef x_next) mutable {
    x_buf = x;
    u_buf = u;
    step_sym(t, x_buf.data(), u_buf.data(), out_buf.data());
    x_next = out_buf;
  };

  LinearizeFn lin_fn;
  if (!lin_symbol.empty()) {
    auto lin_sym = LoadCSymbol<CLinearizeFn>(lib, library_path, lin_symbol);
    Matrix A_buf = Matrix::Zero(nx, nx);
    Matrix B_buf = Matrix::Zero(nx, nu);
    lin_fn = [lib, lin_sym, x_buf, u_buf, A_buf, B_buf](
                 double t, const ConstVectorRef& x, const ConstVectorRef& u,
                 MatrixRef A, MatrixRef B) mutable {
      x_buf = x;
      u_buf = u;
      lin_sym(t, x_buf.data(), u_buf.data(), A_buf.data(), B_buf.data());
      A = A_buf;
      B = B_buf;
    };
  }

  return {nx, nu, std::move(step_fn), std::move(lin_fn), fd_eps, fd_scheme};
}

RK4Integrator RK4Integrator::FromCLibrary(int nx, int nu,
                                          const std::string& library_path,
                                          const std::string& ode_symbol,
                                          const std::string& lin_symbol) {
  auto [ode_fn, lin_fn] =
      LoadCOdeAndJacobian(nx, nu, library_path, ode_symbol, lin_symbol);
  return {nx, nu, std::move(ode_fn), std::move(lin_fn)};
}

SemiImplicitEulerIntegrator::SemiImplicitEulerIntegrator(
    int nq, int nv, int nu, ContinuousOdeFn ode_fn, LinearizeFn jacobian_fn,
    bool velocity_is_qdot, EvalAndLinearizeFn eval_and_lin_fn) {
  Configure(nq, nv, nu, std::move(ode_fn), std::move(jacobian_fn),
            velocity_is_qdot, std::move(eval_and_lin_fn));
}

SemiImplicitEulerIntegrator SemiImplicitEulerIntegrator::FromCLibrary(
    int nq, int nv, int nu, const std::string& library_path,
    const std::string& ode_symbol, const std::string& lin_symbol,
    bool velocity_is_qdot) {
  detail::CheckPositive(nq, "nq");
  detail::CheckPositive(nv, "nv");
  auto [ode_fn, lin_fn] =
      LoadCOdeAndJacobian(nq + nv, nu, library_path, ode_symbol, lin_symbol);
  return {nq, nv, nu, std::move(ode_fn), std::move(lin_fn), velocity_is_qdot};
}

void SemiImplicitEulerIntegrator::Configure(
    int nq, int nv, int nu, ContinuousOdeFn ode_fn, LinearizeFn jacobian_fn,
    bool velocity_is_qdot, EvalAndLinearizeFn eval_and_lin_fn) {
  if (!ode_fn) {
    throw std::invalid_argument(
        "SemiImplicitEulerIntegrator ode_fn must not be empty");
  }
  detail::CheckPositive(nq, "nq");
  detail::CheckPositive(nv, "nv");
  detail::CheckPositive(nu, "nu");
  if (velocity_is_qdot && nq != nv) {
    throw std::invalid_argument(
        "SemiImplicitEulerIntegrator with velocity_is_qdot=true requires "
        "nq == nv");
  }
  nq_ = nq;
  nv_ = nv;
  nx_ = nq + nv;
  nu_ = nu;
  velocity_is_qdot_ = velocity_is_qdot;
  ode_fn_ = std::move(ode_fn);
  jacobian_fn_ = std::move(jacobian_fn);
  eval_and_lin_fn_ = std::move(eval_and_lin_fn);

  k1_.resize(nx_);
  k2_.resize(nx_);
  x_cur_.resize(nx_);
  x_tmp_.resize(nx_);

  ac1_.resize(nx_, nx_);
  bc1_.resize(nx_, nu_);
  ac2_.resize(nx_, nx_);
  bc2_.resize(nx_, nu_);
  phi_x_.resize(nx_, nx_);
  phi_u_.resize(nx_, nu_);
  svx_.resize(nv_, nx_);
  svu_.resize(nv_, nu_);
  sqx_.resize(nq_, nx_);
  squ_.resize(nq_, nu_);
  tmp_vx_.resize(nv_, nx_);
  tmp_vu_.resize(nv_, nu_);
  tmp_qx_.resize(nq_, nx_);
  tmp_qu_.resize(nq_, nu_);
}

// Symplectic / semi-implicit Euler integration and variational sensitivity
// propagation:
// first advance velocity v_{s+1} = v_s + h * a(q_s, v_s, u) and update (svx,
// svu), then feed the updated velocity sensitivities into position q_{s+1} =
// q_s + h * qdot(q_s, v_{s+1}).
bool SemiImplicitEulerIntegrator::StepImpl(
    double t, double dt, const ConstVectorRef& x, const ConstVectorRef& u,
    VectorRef* x_out, MatrixRef* A_out, MatrixRef* B_out, int substeps,
    const StepObserverFn& observer) const {
  if (!ode_fn_) {
    throw std::runtime_error("SemiImplicitEulerIntegrator is unconfigured");
  }
  const bool need_x = (x_out != nullptr);
  const bool need_jac = (A_out != nullptr && B_out != nullptr);
  if (need_jac && !has_analytic_jacobian()) {
    throw std::runtime_error(
        "SemiImplicitEulerIntegrator::LinearizeStep requires jacobian_fn or "
        "eval_and_lin_fn");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  if (need_x) {
    detail::CheckSize(*x_out, nx_, "x_next");
  }
  if (need_jac) {
    detail::CheckShape(*A_out, nx_, nx_, "A");
    detail::CheckShape(*B_out, nx_, nu_, "B");
    phi_x_.setIdentity();
    phi_u_.setZero();
  }
  detail::CheckPositive(substeps, "substeps");

  const double h = dt / static_cast<double>(substeps);
  x_cur_ = x;
  double t_cur = t;
  if (observer && !observer(t_cur, x_cur_)) {
    if (need_x) {
      *x_out = x_cur_;
    }
    if (need_jac) {
      *A_out = phi_x_;
      *B_out = phi_u_;
    }
    return false;
  }

  for (int s = 0; s < substeps; ++s) {
    const bool advance_state =
        need_x || static_cast<bool>(observer) || (s + 1 < substeps);
    const bool need_k1 = advance_state || !velocity_is_qdot_;

    if (need_jac) {
      if (eval_and_lin_fn_ && (need_k1 || !jacobian_fn_)) {
        eval_and_lin_fn_(t_cur, x_cur_, u, k1_, ac1_, bc1_);
      } else {
        if (need_k1) {
          ode_fn_(t_cur, x_cur_, u, k1_);
        }
        jacobian_fn_(t_cur, x_cur_, u, ac1_, bc1_);
      }

      const auto a1_vq = ac1_.block(nq_, 0, nv_, nq_);
      const auto a1_vv = ac1_.block(nq_, nq_, nv_, nv_);
      const auto b1_v = bc1_.bottomRows(nv_);
      const auto phi_q = phi_x_.topRows(nq_);
      const auto phi_v = phi_x_.bottomRows(nv_);
      const auto phi_qu = phi_u_.topRows(nq_);
      const auto phi_vu = phi_u_.bottomRows(nv_);

      tmp_vx_.noalias() = a1_vq * phi_q;
      svx_.noalias() = phi_v + h * tmp_vx_;
      tmp_vx_.noalias() = a1_vv * phi_v;
      svx_.noalias() += h * tmp_vx_;

      tmp_vu_.noalias() = a1_vq * phi_qu;
      svu_.noalias() = phi_vu + h * (b1_v + tmp_vu_);
      tmp_vu_.noalias() = a1_vv * phi_vu;
      svu_.noalias() += h * tmp_vu_;
    } else if (need_k1) {
      ode_fn_(t_cur, x_cur_, u, k1_);
    }

    if (velocity_is_qdot_) {
      if (need_jac) {
        sqx_.noalias() = phi_x_.topRows(nq_) + h * svx_;
        squ_.noalias() = phi_u_.topRows(nq_) + h * svu_;
      }
      if (advance_state) {
        x_cur_.tail(nv_).noalias() += h * k1_.tail(nv_);
        x_cur_.head(nq_).noalias() += h * x_cur_.tail(nv_);
      }
    } else {
      x_tmp_.head(nq_) = x_cur_.head(nq_);
      x_tmp_.tail(nv_).noalias() = x_cur_.tail(nv_) + h * k1_.tail(nv_);

      if (need_jac) {
        if (eval_and_lin_fn_ && (advance_state || !jacobian_fn_)) {
          eval_and_lin_fn_(t_cur, x_tmp_, u, k2_, ac2_, bc2_);
        } else {
          if (advance_state) {
            ode_fn_(t_cur, x_tmp_, u, k2_);
          }
          jacobian_fn_(t_cur, x_tmp_, u, ac2_, bc2_);
        }

        const auto phi_q = phi_x_.topRows(nq_);
        const auto phi_qu = phi_u_.topRows(nq_);
        const auto a2_qq = ac2_.block(0, 0, nq_, nq_);
        const auto a2_qv = ac2_.block(0, nq_, nq_, nv_);
        const auto b2_q = bc2_.topRows(nq_);
        tmp_qx_.noalias() = a2_qq * phi_q;
        sqx_.noalias() = phi_q + h * tmp_qx_;
        tmp_qx_.noalias() = a2_qv * svx_;
        sqx_.noalias() += h * tmp_qx_;

        tmp_qu_.noalias() = a2_qq * phi_qu;
        squ_.noalias() = phi_qu + h * (b2_q + tmp_qu_);
        tmp_qu_.noalias() = a2_qv * svu_;
        squ_.noalias() += h * tmp_qu_;
      } else if (advance_state) {
        ode_fn_(t_cur, x_tmp_, u, k2_);
      }

      if (advance_state) {
        x_cur_.head(nq_).noalias() += h * k2_.head(nq_);
        x_cur_.tail(nv_) = x_tmp_.tail(nv_);
      }
    }

    if (need_jac) {
      phi_x_.topRows(nq_) = sqx_;
      phi_x_.bottomRows(nv_) = svx_;
      phi_u_.topRows(nq_) = squ_;
      phi_u_.bottomRows(nv_) = svu_;
    }
    t_cur += h;
    if (observer && !observer(t_cur, x_cur_)) {
      if (need_x) {
        *x_out = x_cur_;
      }
      if (need_jac) {
        *A_out = phi_x_;
        *B_out = phi_u_;
      }
      return false;
    }
  }

  if (need_x) {
    *x_out = x_cur_;
  }
  if (need_jac) {
    *A_out = phi_x_;
    *B_out = phi_u_;
  }
  return true;
}

void SemiImplicitEulerIntegrator::Step(double t, double dt,
                                       const ConstVectorRef& x,
                                       const ConstVectorRef& u,
                                       VectorRef x_next, int substeps) const {
  StepImpl(t, dt, x, u, &x_next, nullptr, nullptr, substeps, nullptr);
}

bool SemiImplicitEulerIntegrator::StepWithObserver(
    double t, double dt, const ConstVectorRef& x, const ConstVectorRef& u,
    VectorRef x_next, int substeps, const StepObserverFn& observer) const {
  return StepImpl(t, dt, x, u, &x_next, nullptr, nullptr, substeps, observer);
}

void SemiImplicitEulerIntegrator::LinearizeStep(double t, double dt,
                                                const ConstVectorRef& x,
                                                const ConstVectorRef& u,
                                                MatrixRef A, MatrixRef B,
                                                int substeps) const {
  StepImpl(t, dt, x, u, nullptr, &A, &B, substeps, nullptr);
}

void SemiImplicitEulerIntegrator::StepAndLinearize(
    double t, double dt, const ConstVectorRef& x, const ConstVectorRef& u,
    VectorRef x_next, MatrixRef A, MatrixRef B, int substeps) const {
  StepImpl(t, dt, x, u, &x_next, &A, &B, substeps, nullptr);
}

DiscreteDynamics SemiImplicitEulerIntegrator::AsDiscreteDynamics(
    double dt, int substeps, double fd_eps,
    FiniteDiffLinearizer::Scheme fd_scheme) const {
  detail::CheckPositive(substeps, "substeps");
  if (!ode_fn_) {
    throw std::runtime_error("SemiImplicitEulerIntegrator is unconfigured");
  }
  SemiImplicitEulerIntegrator integr = *this;
  LinearizeFn lin_fn;
  EvalAndLinearizeFn step_and_lin_fn;
  if (has_analytic_jacobian()) {
    lin_fn = [integr, dt, substeps](double t, const ConstVectorRef& x,
                                    const ConstVectorRef& u, MatrixRef A,
                                    MatrixRef B) {
      integr.LinearizeStep(t, dt, x, u, A, B, substeps);
    };
    step_and_lin_fn = [integr, dt, substeps](double t, const ConstVectorRef& x,
                                             const ConstVectorRef& u,
                                             VectorRef x_next, MatrixRef A,
                                             MatrixRef B) {
      integr.StepAndLinearize(t, dt, x, u, x_next, A, B, substeps);
    };
  }
  return {nx_,
          nu_,
          [integr, dt, substeps](double t, const ConstVectorRef& x,
                                 const ConstVectorRef& u, VectorRef x_next) {
            integr.Step(t, dt, x, u, x_next, substeps);
          },
          std::move(lin_fn),
          std::move(step_and_lin_fn),
          fd_eps,
          fd_scheme};
}

DiscreteDynamics SemiImplicitEulerIntegrator::AsDiscreteDynamics(
    double dt, int substeps, LinearizeFn continuous_jacobian_fn,
    double fd_eps) const {
  detail::CheckPositive(substeps, "substeps");
  if (!ode_fn_) {
    throw std::runtime_error("SemiImplicitEulerIntegrator is unconfigured");
  }
  if (!continuous_jacobian_fn) {
    return AsDiscreteDynamics(dt, substeps, fd_eps);
  }
  SemiImplicitEulerIntegrator integr = *this;
  integr.jacobian_fn_ = std::move(continuous_jacobian_fn);
  integr.eval_and_lin_fn_ = nullptr;
  return integr.AsDiscreteDynamics(dt, substeps, fd_eps);
}

ImplicitEulerIntegrator::ImplicitEulerIntegrator(
    int nx, int nu, ContinuousOdeFn ode_fn, LinearizeFn jacobian_fn,
    EvalAndLinearizeFn eval_and_lin_fn) {
  Configure(nx, nu, std::move(ode_fn), std::move(jacobian_fn),
            std::move(eval_and_lin_fn));
}

ImplicitEulerIntegrator ImplicitEulerIntegrator::FromCLibrary(
    int nx, int nu, const std::string& library_path,
    const std::string& ode_symbol, const std::string& lin_symbol) {
  auto [ode_fn, lin_fn] =
      LoadCOdeAndJacobian(nx, nu, library_path, ode_symbol, lin_symbol);
  return {nx, nu, std::move(ode_fn), std::move(lin_fn)};
}

void ImplicitEulerIntegrator::Configure(int nx, int nu, ContinuousOdeFn ode_fn,
                                        LinearizeFn jacobian_fn,
                                        EvalAndLinearizeFn eval_and_lin_fn) {
  if (!ode_fn) {
    throw std::invalid_argument(
        "ImplicitEulerIntegrator ode_fn must not be empty");
  }
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  nx_ = nx;
  nu_ = nu;
  ode_fn_ = std::move(ode_fn);
  jacobian_fn_ = std::move(jacobian_fn);
  eval_and_lin_fn_ = std::move(eval_and_lin_fn);

  fd_.set_eps(opts_.fd_eps);
  fd_.set_scheme(FiniteDiffLinearizer::Scheme::kForward);
  fd_.Resize(nx_, nu_, nx_);

  f_buf_.resize(nx_);
  res_.resize(nx_);
  delta_.resize(nx_);
  x_cur_.resize(nx_);
  x_next_.resize(nx_);
  x_cand_.resize(nx_);
  f_cand_.resize(nx_);
  res_cand_.resize(nx_);

  eye_ = Matrix::Identity(nx_, nx_);
  ac_.resize(nx_, nx_);
  bc_.resize(nx_, nu_);
  jg_.resize(nx_, nx_);
  phi_x_.resize(nx_, nx_);
  phi_u_.resize(nx_, nu_);
  rhs_u_.resize(nx_, nu_);
  tmp_xx_.resize(nx_, nx_);
  tmp_xu_.resize(nx_, nu_);
  lu_mat_.resize(nx_, nx_);
  piv_.assign(static_cast<std::size_t>(nx_), 0);
}

void ImplicitEulerIntegrator::SetOptions(const Options& opts) {
  if (opts.max_newton_iters <= 0) {
    throw std::invalid_argument(
        "ImplicitEulerIntegrator max_newton_iters must be > 0");
  }
  if (!std::isfinite(opts.newton_tol) || opts.newton_tol <= 0.0) {
    throw std::invalid_argument(
        "ImplicitEulerIntegrator newton_tol must be finite and > 0");
  }
  if (!std::isfinite(opts.fd_eps) || opts.fd_eps <= 0.0) {
    throw std::invalid_argument(
        "ImplicitEulerIntegrator fd_eps must be finite and > 0");
  }
  opts_ = opts;
  fd_.set_eps(opts_.fd_eps);
}

// Solves the backward Euler nonlinear implicit equation per substep:
//   F(x_next) = x_next - x_cur - h * f(t_next, x_next, u) = 0
// via damped Newton iteration (I - h * df/dx) * delta = F(x_next).
void ImplicitEulerIntegrator::SolveSubstep(double t_cur, double h,
                                           const ConstVectorRef& u,
                                           VectorRef x_io) const {
  const double t_next = t_cur + h;
  ode_fn_(t_cur, x_io, u, f_buf_);
  x_next_.noalias() = x_io + h * f_buf_;

  for (int iter = 0; iter < opts_.max_newton_iters; ++iter) {
    ode_fn_(t_next, x_next_, u, f_buf_);
    res_.noalias() = x_next_ - x_io - h * f_buf_;
    const double res_norm = res_.lpNorm<Eigen::Infinity>();
    if (!std::isfinite(res_norm) || res_norm <= opts_.newton_tol) {
      break;
    }

    if (jacobian_fn_) {
      jacobian_fn_(t_next, x_next_, u, ac_, bc_);
    } else if (eval_and_lin_fn_) {
      eval_and_lin_fn_(t_next, x_next_, u, f_cand_, ac_, bc_);
    } else {
      fd_.LinearizeStateWithNominal(ode_fn_, t_next, x_next_, u, f_buf_, ac_);
    }

    lu_mat_.noalias() = eye_ - h * ac_;
    if (!FactorizeLUInPlace(lu_mat_, piv_)) {
      break;
    }
    delta_ = res_;
    SolveLUInPlace(lu_mat_, piv_, VectorRef(delta_));

    if (!opts_.use_line_search) {
      x_next_.noalias() -= delta_;
      continue;
    }

    double alpha = 1.0;
    bool accepted = false;
    for (int ls = 0; ls < 5; ++ls) {
      x_cand_.noalias() = x_next_ - alpha * delta_;
      ode_fn_(t_next, x_cand_, u, f_cand_);
      res_cand_.noalias() = x_cand_ - x_io - h * f_cand_;
      const double cand_norm = res_cand_.lpNorm<Eigen::Infinity>();
      if (std::isfinite(cand_norm) && cand_norm < res_norm) {
        x_next_ = x_cand_;
        accepted = true;
        break;
      }
      alpha *= 0.5;
    }
    if (!accepted) {
      break;
    }
  }
  x_io = x_next_;
}

bool ImplicitEulerIntegrator::StepImpl(double t, double dt,
                                       const ConstVectorRef& x,
                                       const ConstVectorRef& u,
                                       VectorRef* x_out, MatrixRef* A_out,
                                       MatrixRef* B_out, int substeps,
                                       const StepObserverFn& observer) const {
  if (!ode_fn_) {
    throw std::runtime_error("ImplicitEulerIntegrator is unconfigured");
  }
  const bool need_x = (x_out != nullptr);
  const bool need_jac = (A_out != nullptr && B_out != nullptr);
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  if (need_x) {
    detail::CheckSize(*x_out, nx_, "x_next");
  }
  if (need_jac) {
    detail::CheckShape(*A_out, nx_, nx_, "A");
    detail::CheckShape(*B_out, nx_, nu_, "B");
    phi_x_.setIdentity();
    phi_u_.setZero();
  }
  detail::CheckPositive(substeps, "substeps");

  const double h = dt / static_cast<double>(substeps);
  x_cur_ = x;
  double t_cur = t;
  if (observer && !observer(t_cur, x_cur_)) {
    if (need_x) {
      *x_out = x_cur_;
    }
    if (need_jac) {
      *A_out = phi_x_;
      *B_out = phi_u_;
    }
    return false;
  }

  for (int s = 0; s < substeps; ++s) {
    SolveSubstep(t_cur, h, u, VectorRef(x_cur_));
    const double t_next = t_cur + h;
    if (need_jac) {
      if (jacobian_fn_) {
        jacobian_fn_(t_next, x_cur_, u, ac_, bc_);
      } else if (eval_and_lin_fn_) {
        eval_and_lin_fn_(t_next, x_cur_, u, f_buf_, ac_, bc_);
      } else {
        ode_fn_(t_next, x_cur_, u, f_buf_);
        fd_.LinearizeWithNominal(ode_fn_, t_next, x_cur_, u, f_buf_, ac_, bc_);
      }

      // Implicit Function Theorem (IFT) sensitivity propagation along
      // x_{s+1} - h * f(x_{s+1}, u) = x_s:
      //   (I - h A_c) * Phi_x^{+} = Phi_x
      //   (I - h A_c) * Phi_u^{+} = Phi_u + h * B_c
      lu_mat_.noalias() = eye_ - h * ac_;
      if (!FactorizeLUInPlace(lu_mat_, piv_)) {
        throw std::runtime_error(
            "ImplicitEulerIntegrator singular Jacobian (I - h * A_c)");
      }
      rhs_u_.noalias() = phi_u_ + h * bc_;
      SolveLUInPlace(lu_mat_, piv_, MatrixRef(phi_x_));
      SolveLUInPlace(lu_mat_, piv_, MatrixRef(rhs_u_));
      phi_u_ = rhs_u_;
    }
    t_cur = t_next;
    if (observer && !observer(t_cur, x_cur_)) {
      if (need_x) {
        *x_out = x_cur_;
      }
      if (need_jac) {
        *A_out = phi_x_;
        *B_out = phi_u_;
      }
      return false;
    }
  }

  if (need_x) {
    *x_out = x_cur_;
  }
  if (need_jac) {
    *A_out = phi_x_;
    *B_out = phi_u_;
  }
  return true;
}

void ImplicitEulerIntegrator::Step(double t, double dt, const ConstVectorRef& x,
                                   const ConstVectorRef& u, VectorRef x_next,
                                   int substeps) const {
  StepImpl(t, dt, x, u, &x_next, nullptr, nullptr, substeps, nullptr);
}

bool ImplicitEulerIntegrator::StepWithObserver(
    double t, double dt, const ConstVectorRef& x, const ConstVectorRef& u,
    VectorRef x_next, int substeps, const StepObserverFn& observer) const {
  return StepImpl(t, dt, x, u, &x_next, nullptr, nullptr, substeps, observer);
}

void ImplicitEulerIntegrator::LinearizeStep(double t, double dt,
                                            const ConstVectorRef& x,
                                            const ConstVectorRef& u,
                                            MatrixRef A, MatrixRef B,
                                            int substeps) const {
  StepImpl(t, dt, x, u, nullptr, &A, &B, substeps, nullptr);
}

void ImplicitEulerIntegrator::StepAndLinearize(
    double t, double dt, const ConstVectorRef& x, const ConstVectorRef& u,
    VectorRef x_next, MatrixRef A, MatrixRef B, int substeps) const {
  StepImpl(t, dt, x, u, &x_next, &A, &B, substeps, nullptr);
}

DiscreteDynamics ImplicitEulerIntegrator::AsDiscreteDynamics(
    double dt, int substeps, double fd_eps) const {
  detail::CheckPositive(substeps, "substeps");
  if (!ode_fn_) {
    throw std::runtime_error("ImplicitEulerIntegrator is unconfigured");
  }
  ImplicitEulerIntegrator integr = *this;
  Options opts = integr.options();
  opts.fd_eps = fd_eps;
  integr.SetOptions(opts);
  return {nx_,
          nu_,
          [integr, dt, substeps](double t, const ConstVectorRef& x,
                                 const ConstVectorRef& u, VectorRef x_next) {
            integr.Step(t, dt, x, u, x_next, substeps);
          },
          [integr, dt, substeps](double t, const ConstVectorRef& x,
                                 const ConstVectorRef& u, MatrixRef A,
                                 MatrixRef B) {
            integr.LinearizeStep(t, dt, x, u, A, B, substeps);
          },
          [integr, dt, substeps](double t, const ConstVectorRef& x,
                                 const ConstVectorRef& u, VectorRef x_next,
                                 MatrixRef A, MatrixRef B) {
            integr.StepAndLinearize(t, dt, x, u, x_next, A, B, substeps);
          },
          fd_eps,
          FiniteDiffLinearizer::Scheme::kForward};
}

DiscreteDynamics ImplicitEulerIntegrator::AsDiscreteDynamics(
    double dt, int substeps, LinearizeFn continuous_jacobian_fn,
    double fd_eps) const {
  detail::CheckPositive(substeps, "substeps");
  if (!ode_fn_) {
    throw std::runtime_error("ImplicitEulerIntegrator is unconfigured");
  }
  if (!continuous_jacobian_fn) {
    return AsDiscreteDynamics(dt, substeps, fd_eps);
  }
  ImplicitEulerIntegrator integr = *this;
  integr.jacobian_fn_ = std::move(continuous_jacobian_fn);
  integr.eval_and_lin_fn_ = nullptr;
  return integr.AsDiscreteDynamics(dt, substeps, fd_eps);
}

LtiDiscretization ExactDiscretize(const ConstMatrixRef& A_c,
                                  const ConstMatrixRef& B_c, double dt) {
  const int nx = static_cast<int>(A_c.rows());
  const int nu = static_cast<int>(B_c.cols());
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  detail::CheckShape(A_c, nx, nx, "A_c");
  detail::CheckShape(B_c, nx, nu, "B_c");
  detail::CheckFinite(A_c, "A_c");
  detail::CheckFinite(B_c, "B_c");
  if (!std::isfinite(dt) || dt < 0.0) {
    throw std::invalid_argument("ExactDiscretize requires dt >= 0");
  }

  if (dt == 0.0) {
    return LtiDiscretization{.A_d = Matrix::Identity(nx, nx),
                             .B_d = Matrix::Zero(nx, nu)};
  }

  // Van Loan block matrix exponential identity:
  //   exp([[A_c dt, B_c dt], [0, 0]]) = [[A_d, B_d], [0, I]]
  // giving exact zero-order-hold (ZOH) discretization without inverting A_c.
  const int n = nx + nu;
  Matrix M = Matrix::Zero(n, n);
  M.topLeftCorner(nx, nx) = A_c * dt;
  M.topRightCorner(nx, nu) = B_c * dt;
  detail::CheckFinite(M, "ExactDiscretize scaled system matrix");

  // Scaling and squaring with Padé [6/6] approximant.
  const double norm1 = M.cwiseAbs().colwise().sum().maxCoeff();
  if (!std::isfinite(norm1)) {
    throw std::overflow_error("ExactDiscretize norm overflow");
  }
  int squarings = 0;
  if (norm1 > 0.25) {
    squarings = static_cast<int>(std::ceil(std::log2(norm1 / 0.25)));
    const double scale = std::ldexp(1.0, -squarings);
    M *= scale;
  }

  const Matrix I = Matrix::Identity(n, n);
  const Matrix M2 = M * M;
  const Matrix M4 = M2 * M2;
  const Matrix M6 = M4 * M2;

  constexpr double kB0 = 1.0;
  constexpr double kB1 = 0.5;
  constexpr double kB2 = 5.0 / 44.0;
  constexpr double kB3 = 1.0 / 66.0;
  constexpr double kB4 = 1.0 / 792.0;
  constexpr double kB5 = 1.0 / 15840.0;
  constexpr double kB6 = 1.0 / 665280.0;

  const Matrix U = kB0 * I + kB2 * M2 + kB4 * M4 + kB6 * M6;
  const Matrix V = M * (kB1 * I + kB3 * M2 + kB5 * M4);
  Matrix E = (U - V).partialPivLu().solve(U + V);

  for (int s = 0; s < squarings; ++s) {
    E = E * E;
  }
  if (!E.allFinite()) {
    throw std::overflow_error("ExactDiscretize matrix exponential overflow");
  }

  return LtiDiscretization{.A_d = E.topLeftCorner(nx, nx),
                           .B_d = E.topRightCorner(nx, nu)};
}

PhaseSequence::PhaseSequence(int initial_mode) : initial_mode_(initial_mode) {}

void PhaseSequence::Reset(int initial_mode) {
  initial_mode_ = initial_mode;
  switches_.clear();
}

void PhaseSequence::AddSwitch(double time, int mode) {
  if (!std::isfinite(time)) {
    throw std::invalid_argument("PhaseSequence switch time must be finite");
  }
  for (auto& sw : switches_) {
    if (sw.time == time) {
      sw.mode = mode;
      return;
    }
  }
  switches_.push_back(ModeSwitch{.time = time, .mode = mode});
  std::ranges::sort(switches_, [](const ModeSwitch& a, const ModeSwitch& b) {
    return a.time < b.time;
  });
}

int PhaseSequence::ModeAt(double t) const {
  int mode = initial_mode_;
  for (const auto& sw : switches_) {
    if (t >= sw.time) {
      mode = sw.mode;
    } else {
      break;
    }
  }
  return mode;
}

DiscreteDynamics DiscreteDynamics::FromLTI(const ConstMatrixRef& A_d,
                                           const ConstMatrixRef& B_d) {
  const int nx = static_cast<int>(A_d.rows());
  const int nu = static_cast<int>(B_d.cols());
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  detail::CheckShape(A_d, nx, nx, "A_d");
  detail::CheckShape(B_d, nx, nu, "B_d");

  Matrix A_copy = A_d;
  Matrix B_copy = B_d;
  Vector x_tmp = Vector::Zero(nx);
  auto eval_lti = [A_copy, B_copy, x_tmp, nx](
                      double /*t*/, const ConstVectorRef& x,
                      const ConstVectorRef& u, VectorRef x_next) mutable {
    const double* x_lo = x.data();
    const double* x_hi = x_lo + (nx > 0 ? (nx - 1) * x.innerStride() + 1 : 0);
    const double* o_lo = x_next.data();
    const double* o_hi =
        o_lo + (nx > 0 ? (nx - 1) * x_next.innerStride() + 1 : 0);
    if (o_lo < x_hi && x_lo < o_hi) {
      x_tmp.noalias() = A_copy * x + B_copy * u;
      x_next = x_tmp;
    } else {
      x_next.noalias() = A_copy * x + B_copy * u;
    }
  };
  return {
      nx, nu, eval_lti,
      [A_copy, B_copy](double /*t*/, const ConstVectorRef& /*x*/,
                       const ConstVectorRef& /*u*/, MatrixRef A, MatrixRef B) {
        A = A_copy;
        B = B_copy;
      },
      [eval_lti, A_copy, B_copy](double t, const ConstVectorRef& x,
                                 const ConstVectorRef& u, VectorRef x_next,
                                 MatrixRef A, MatrixRef B) mutable {
        eval_lti(t, x, u, x_next);
        A = A_copy;
        B = B_copy;
      }};
}

DiscreteDynamics DiscreteDynamics::FromContinuousLTI(const ConstMatrixRef& A_c,
                                                     const ConstMatrixRef& B_c,
                                                     double dt) {
  const LtiDiscretization disc = ExactDiscretize(A_c, B_c, dt);
  return FromLTI(disc.A_d, disc.B_d);
}

DiscreteDynamics DiscreteDynamics::FromSecondOrder(int nq, double wn,
                                                   double zeta, double dt,
                                                   int nu) {
  detail::CheckPositive(nq, "nq");
  if (!std::isfinite(wn) || wn < 0.0) {
    throw std::invalid_argument("FromSecondOrder requires wn >= 0");
  }
  if (!std::isfinite(zeta) || zeta < 0.0) {
    throw std::invalid_argument("FromSecondOrder requires zeta >= 0");
  }
  const int resolved_nu = (nu <= 0) ? nq : nu;
  detail::CheckPositive(resolved_nu, "nu");

  const int nx = 2 * nq;
  Matrix A_c = Matrix::Zero(nx, nx);
  A_c.topRightCorner(nq, nq).setIdentity();
  A_c.bottomLeftCorner(nq, nq).diagonal().setConstant(-wn * wn);
  A_c.bottomRightCorner(nq, nq).diagonal().setConstant(-2.0 * zeta * wn);

  Matrix B_c = Matrix::Zero(nx, resolved_nu);
  const int active = std::min(nq, resolved_nu);
  for (int i = 0; i < active; ++i) {
    B_c(nq + i, i) = 1.0;
  }

  return FromContinuousLTI(A_c, B_c, dt);
}

DiscreteDynamics DiscreteDynamics::FromSwitched(
    int nx, int nu, std::vector<DiscreteDynamics> modes,
    const PhaseSequence& schedule) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  if (modes.empty()) {
    throw std::invalid_argument(
        "DiscreteDynamics::FromSwitched requires at least one mode");
  }
  const int num_modes = static_cast<int>(modes.size());
  auto validate_mode = [num_modes](int m) {
    if (m < 0 || m >= num_modes) {
      throw std::out_of_range(
          "PhaseSequence references out-of-range mode index");
    }
  };
  validate_mode(schedule.initial_mode());
  for (const auto& sw : schedule.switches()) {
    validate_mode(sw.mode);
  }
  for (const auto& mode : modes) {
    if (mode.nx() != nx || mode.nu() != nu) {
      throw std::invalid_argument(
          "Switched mode dimensions must match (nx, nu)");
    }
  }

  auto resolve_mode = [schedule, num_modes](double t) -> std::size_t {
    if (!std::isfinite(t)) {
      throw std::invalid_argument(
          "Switched DiscreteDynamics time t must be finite");
    }
    const int idx = schedule.ModeAt(t);
    if (idx < 0 || idx >= num_modes) {
      throw std::out_of_range("Switched mode index out of range");
    }
    return static_cast<std::size_t>(idx);
  };
  return {nx, nu,
          [modes_eval = modes, resolve_mode](double t, const ConstVectorRef& x,
                                             const ConstVectorRef& u,
                                             VectorRef x_next) {
            modes_eval[resolve_mode(t)].Evaluate(t, x, u, x_next);
          },
          [modes_lin = modes, resolve_mode](double t, const ConstVectorRef& x,
                                            const ConstVectorRef& u,
                                            MatrixRef A, MatrixRef B) {
            modes_lin[resolve_mode(t)].Linearize(t, x, u, A, B);
          },
          [modes_fused = std::move(modes), resolve_mode](
              double t, const ConstVectorRef& x, const ConstVectorRef& u,
              VectorRef x_next, MatrixRef A, MatrixRef B) {
            modes_fused[resolve_mode(t)].EvaluateAndLinearize(t, x, u, x_next,
                                                              A, B);
          }};
}

ODE45Integrator::ODE45Integrator(int nx, int nu, ContinuousOdeFn ode_fn,
                                 LinearizeFn jacobian_fn,
                                 EvalAndLinearizeFn eval_and_lin_fn) {
  Configure(nx, nu, std::move(ode_fn), std::move(jacobian_fn),
            std::move(eval_and_lin_fn));
}

ODE45Integrator ODE45Integrator::FromCLibrary(int nx, int nu,
                                              const std::string& library_path,
                                              const std::string& ode_symbol,
                                              const std::string& lin_symbol) {
  auto fns = LoadCOdeAndJacobian(nx, nu, library_path, ode_symbol, lin_symbol);
  return {nx, nu, std::move(fns.first), std::move(fns.second)};
}

void ODE45Integrator::Configure(int nx, int nu, ContinuousOdeFn ode_fn,
                                LinearizeFn jacobian_fn,
                                EvalAndLinearizeFn eval_and_lin_fn) {
  if (!ode_fn) {
    throw std::invalid_argument("ODE45Integrator ode_fn must not be empty");
  }
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  nx_ = nx;
  nu_ = nu;
  ode_fn_ = std::move(ode_fn);
  jacobian_fn_ = std::move(jacobian_fn);
  eval_and_lin_fn_ = std::move(eval_and_lin_fn);

  k1_.resize(nx_);
  k2_.resize(nx_);
  k3_.resize(nx_);
  k4_.resize(nx_);
  k5_.resize(nx_);
  k6_.resize(nx_);
  k7_.resize(nx_);
  x_cur_.resize(nx_);
  x_next_.resize(nx_);
  x_tmp_.resize(nx_);
  err_vec_.resize(nx_);
  x_discard_.resize(nx_);

  ac_.resize(nx_, nx_);
  bc_.resize(nx_, nu_);
  phi_x_.resize(nx_, nx_);
  phi_u_.resize(nx_, nu_);
  s1x_.resize(nx_, nx_);
  s2x_.resize(nx_, nx_);
  s3x_.resize(nx_, nx_);
  s4x_.resize(nx_, nx_);
  s5x_.resize(nx_, nx_);
  s6x_.resize(nx_, nx_);
  s1u_.resize(nx_, nu_);
  s2u_.resize(nx_, nu_);
  s3u_.resize(nx_, nu_);
  s4u_.resize(nx_, nu_);
  s5u_.resize(nx_, nu_);
  s6u_.resize(nx_, nu_);
  tmp_xx_.resize(nx_, nx_);
  tmp_xu_.resize(nx_, nu_);
}

void ODE45Integrator::SetOptions(const Options& opts) {
  if (!std::isfinite(opts.abs_tol) || opts.abs_tol <= 0.0 ||
      !std::isfinite(opts.rel_tol) || opts.rel_tol <= 0.0 ||
      !std::isfinite(opts.dt_init) || opts.dt_init <= 0.0 ||
      !std::isfinite(opts.min_dt) || opts.min_dt <= 0.0 ||
      opts.max_steps <= 0) {
    throw std::invalid_argument(
        "ODE45Integrator tolerances, step sizes, and max_steps must be "
        "finite and > 0");
  }
  opts_ = opts;
}

bool ODE45Integrator::IntegrateImpl(double t0, double t1,
                                    const ConstVectorRef& x,
                                    const ConstVectorRef& u, VectorRef x_out,
                                    const StepObserverFn& observer,
                                    MatrixRef* A_out, MatrixRef* B_out) const {
  if (!ode_fn_) {
    throw std::runtime_error("ODE45Integrator is unconfigured");
  }
  if (!std::isfinite(t0) || !std::isfinite(t1)) {
    throw std::invalid_argument("ODE45Integrator requires finite t0 and t1");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckSize(x_out, nx_, "x_out");
  const bool track_jac = (A_out != nullptr && B_out != nullptr);
  if (track_jac) {
    if (!has_analytic_jacobian()) {
      throw std::runtime_error(
          "ODE45Integrator LinearizeStep requires jacobian_fn or "
          "eval_and_lin_fn");
    }
    detail::CheckShape(*A_out, nx_, nx_, "A");
    detail::CheckShape(*B_out, nx_, nu_, "B");
    phi_x_.setIdentity();
    phi_u_.setZero();
  }

  x_cur_ = x;
  if (observer && !observer(t0, x_cur_)) {
    x_out = x_cur_;
    if (track_jac) {
      *A_out = phi_x_;
      *B_out = phi_u_;
    }
    return false;
  }

  const double span = t1 - t0;
  if (span == 0.0) {
    x_out = x_cur_;
    if (track_jac) {
      *A_out = phi_x_;
      *B_out = phi_u_;
    }
    return true;
  }

  const double dir = (span > 0.0) ? 1.0 : -1.0;
  double t_cur = t0;
  double h_mag = std::min(opts_.dt_init, std::abs(span));

  // Dormand-Prince 5(4) FSAL coefficients.
  // Adaptive Dormand-Prince RK4(5) Butcher tableau (7 stages with FSAL reuse):
  // advances x with 5th-order weights (b_i), estimates local error via the
  // embedded 4th-order difference (e_i), and accepts when scaled err_norm <= 1.
  constexpr double c2 = 1.0 / 5.0;
  constexpr double c3 = 3.0 / 10.0;
  constexpr double c4 = 4.0 / 5.0;
  constexpr double c5 = 8.0 / 9.0;

  constexpr double a21 = 1.0 / 5.0;
  constexpr double a31 = 3.0 / 40.0, a32 = 9.0 / 40.0;
  constexpr double a41 = 44.0 / 45.0, a42 = -56.0 / 15.0, a43 = 32.0 / 9.0;
  constexpr double a51 = 19372.0 / 6561.0, a52 = -25360.0 / 2187.0,
                   a53 = 64448.0 / 6561.0, a54 = -212.0 / 729.0;
  constexpr double a61 = 9017.0 / 3168.0, a62 = -355.0 / 33.0,
                   a63 = 46732.0 / 5247.0, a64 = 49.0 / 176.0,
                   a65 = -5103.0 / 18656.0;

  constexpr double b1 = 35.0 / 384.0, b3 = 500.0 / 1113.0, b4 = 125.0 / 192.0,
                   b5 = -2187.0 / 6784.0, b6 = 11.0 / 84.0;

  constexpr double e1 = 71.0 / 57600.0, e3 = -71.0 / 16695.0,
                   e4 = 71.0 / 1920.0, e5 = -17253.0 / 339200.0,
                   e6 = 22.0 / 525.0, e7 = -1.0 / 40.0;

  ode_fn_(t_cur, x_cur_, u, k1_);

  int steps = 0;
  while (dir * (t1 - t_cur) > 1e-14 * (1.0 + std::abs(t1))) {
    if (steps >= opts_.max_steps) {
      throw std::runtime_error("ODE45Integrator exceeded max_steps");
    }
    const double rem = std::abs(t1 - t_cur);
    h_mag = std::min(h_mag, rem);
    const double h = dir * h_mag;

    x_tmp_.noalias() = x_cur_ + (h * a21) * k1_;
    ode_fn_(t_cur + c2 * h, x_tmp_, u, k2_);

    x_tmp_.noalias() = x_cur_ + h * (a31 * k1_ + a32 * k2_);
    ode_fn_(t_cur + c3 * h, x_tmp_, u, k3_);

    x_tmp_.noalias() = x_cur_ + h * (a41 * k1_ + a42 * k2_ + a43 * k3_);
    ode_fn_(t_cur + c4 * h, x_tmp_, u, k4_);

    x_tmp_.noalias() =
        x_cur_ + h * (a51 * k1_ + a52 * k2_ + a53 * k3_ + a54 * k4_);
    ode_fn_(t_cur + c5 * h, x_tmp_, u, k5_);

    x_tmp_.noalias() = x_cur_ + h * (a61 * k1_ + a62 * k2_ + a63 * k3_ +
                                     a64 * k4_ + a65 * k5_);
    ode_fn_(t_cur + h, x_tmp_, u, k6_);

    x_next_.noalias() =
        x_cur_ + h * (b1 * k1_ + b3 * k3_ + b4 * k4_ + b5 * k5_ + b6 * k6_);
    ode_fn_(t_cur + h, x_next_, u, k7_);

    err_vec_.noalias() =
        h * (e1 * k1_ + e3 * k3_ + e4 * k4_ + e5 * k5_ + e6 * k6_ + e7 * k7_);

    double sq_sum = 0.0;
    for (int i = 0; i < nx_; ++i) {
      const double scale =
          opts_.abs_tol +
          opts_.rel_tol * std::max(std::abs(x_cur_(i)), std::abs(x_next_(i)));
      const double r = err_vec_(i) / scale;
      sq_sum += r * r;
    }
    const double err_norm = std::sqrt(sq_sum / static_cast<double>(nx_));

    if (!std::isfinite(err_norm)) {
      h_mag *= 0.25;
      if (h_mag < opts_.min_dt) {
        throw std::runtime_error(
            "ODE45Integrator step size fell below min_dt on non-finite state");
      }
      ++steps;
      continue;
    }

    if (err_norm <= 1.0) {
      if (track_jac) {
        auto eval_jac = [&](double t_s, const Vector& x_s) {
          if (jacobian_fn_) {
            jacobian_fn_(t_s, x_s, u, ac_, bc_);
          } else {
            eval_and_lin_fn_(t_s, x_s, u, VectorRef(err_vec_), ac_, bc_);
          }
        };
        // Stage 1 Jacobian at (t_cur, x_cur_)
        eval_jac(t_cur, x_cur_);
        s1x_.noalias() = ac_ * phi_x_;
        s1u_ = bc_;
        s1u_.noalias() += ac_ * phi_u_;
        // Stage 2
        x_tmp_.noalias() = x_cur_ + (h * a21) * k1_;
        eval_jac(t_cur + c2 * h, x_tmp_);
        tmp_xx_.noalias() = phi_x_ + (h * a21) * s1x_;
        tmp_xu_.noalias() = phi_u_ + (h * a21) * s1u_;
        s2x_.noalias() = ac_ * tmp_xx_;
        s2u_ = bc_;
        s2u_.noalias() += ac_ * tmp_xu_;
        // Stage 3
        x_tmp_.noalias() = x_cur_ + h * (a31 * k1_ + a32 * k2_);
        eval_jac(t_cur + c3 * h, x_tmp_);
        tmp_xx_.noalias() = phi_x_ + h * (a31 * s1x_ + a32 * s2x_);
        tmp_xu_.noalias() = phi_u_ + h * (a31 * s1u_ + a32 * s2u_);
        s3x_.noalias() = ac_ * tmp_xx_;
        s3u_ = bc_;
        s3u_.noalias() += ac_ * tmp_xu_;
        // Stage 4
        x_tmp_.noalias() = x_cur_ + h * (a41 * k1_ + a42 * k2_ + a43 * k3_);
        eval_jac(t_cur + c4 * h, x_tmp_);
        tmp_xx_.noalias() = phi_x_ + h * (a41 * s1x_ + a42 * s2x_ + a43 * s3x_);
        tmp_xu_.noalias() = phi_u_ + h * (a41 * s1u_ + a42 * s2u_ + a43 * s3u_);
        s4x_.noalias() = ac_ * tmp_xx_;
        s4u_ = bc_;
        s4u_.noalias() += ac_ * tmp_xu_;
        // Stage 5
        x_tmp_.noalias() =
            x_cur_ + h * (a51 * k1_ + a52 * k2_ + a53 * k3_ + a54 * k4_);
        eval_jac(t_cur + c5 * h, x_tmp_);
        tmp_xx_.noalias() =
            phi_x_ + h * (a51 * s1x_ + a52 * s2x_ + a53 * s3x_ + a54 * s4x_);
        tmp_xu_.noalias() =
            phi_u_ + h * (a51 * s1u_ + a52 * s2u_ + a53 * s3u_ + a54 * s4u_);
        s5x_.noalias() = ac_ * tmp_xx_;
        s5u_ = bc_;
        s5u_.noalias() += ac_ * tmp_xu_;
        // Stage 6
        x_tmp_.noalias() = x_cur_ + h * (a61 * k1_ + a62 * k2_ + a63 * k3_ +
                                         a64 * k4_ + a65 * k5_);
        eval_jac(t_cur + h, x_tmp_);
        tmp_xx_.noalias() = phi_x_ + h * (a61 * s1x_ + a62 * s2x_ + a63 * s3x_ +
                                          a64 * s4x_ + a65 * s5x_);
        tmp_xu_.noalias() = phi_u_ + h * (a61 * s1u_ + a62 * s2u_ + a63 * s3u_ +
                                          a64 * s4u_ + a65 * s5u_);
        s6x_.noalias() = ac_ * tmp_xx_;
        s6u_ = bc_;
        s6u_.noalias() += ac_ * tmp_xu_;

        phi_x_.noalias() +=
            h * (b1 * s1x_ + b3 * s3x_ + b4 * s4x_ + b5 * s5x_ + b6 * s6x_);
        phi_u_.noalias() +=
            h * (b1 * s1u_ + b3 * s3u_ + b4 * s4u_ + b5 * s5u_ + b6 * s6u_);
      }
      t_cur += h;
      x_cur_ = x_next_;
      k1_ = k7_;  // FSAL reuse
      ++steps;
      if (observer && !observer(t_cur, x_cur_)) {
        x_out = x_cur_;
        if (track_jac) {
          *A_out = phi_x_;
          *B_out = phi_u_;
        }
        return false;
      }
      const double factor = (err_norm > 1e-16)
                                ? std::min(5.0, 0.9 * std::pow(err_norm, -0.2))
                                : 5.0;
      h_mag = std::max(opts_.min_dt, h_mag * std::max(0.2, factor));
    } else if (h_mag <= opts_.min_dt) {
      throw std::runtime_error(
          "ODE45Integrator exceeded error tolerance at min_dt");
    } else {
      const double factor = std::max(0.2, 0.9 * std::pow(err_norm, -0.25));
      h_mag = std::max(opts_.min_dt, h_mag * factor);
      ++steps;
    }
  }

  x_out = x_cur_;
  if (track_jac) {
    *A_out = phi_x_;
    *B_out = phi_u_;
  }
  return true;
}

bool ODE45Integrator::Integrate(double t0, double t1, const ConstVectorRef& x,
                                const ConstVectorRef& u, VectorRef x_out,
                                const StepObserverFn& observer) const {
  return IntegrateImpl(t0, t1, x, u, x_out, observer, nullptr, nullptr);
}

void ODE45Integrator::Step(double t, double dt, const ConstVectorRef& x,
                           const ConstVectorRef& u, VectorRef x_next) const {
  IntegrateImpl(t, t + dt, x, u, x_next, nullptr, nullptr, nullptr);
}

void ODE45Integrator::LinearizeStep(double t, double dt,
                                    const ConstVectorRef& x,
                                    const ConstVectorRef& u, MatrixRef A,
                                    MatrixRef B) const {
  if (!ode_fn_) {
    throw std::runtime_error("ODE45Integrator is unconfigured");
  }
  IntegrateImpl(t, t + dt, x, u, VectorRef(x_discard_), nullptr, &A, &B);
}

void ODE45Integrator::StepAndLinearize(double t, double dt,
                                       const ConstVectorRef& x,
                                       const ConstVectorRef& u,
                                       VectorRef x_next, MatrixRef A,
                                       MatrixRef B) const {
  IntegrateImpl(t, t + dt, x, u, x_next, nullptr, &A, &B);
}

DiscreteDynamics ODE45Integrator::AsDiscreteDynamics(
    double dt, double fd_eps, FiniteDiffLinearizer::Scheme fd_scheme) const {
  if (!ode_fn_) {
    throw std::runtime_error("ODE45Integrator is unconfigured");
  }
  ODE45Integrator integr = *this;
  LinearizeFn lin_fn = nullptr;
  EvalAndLinearizeFn step_and_lin_fn = nullptr;
  if (integr.has_analytic_jacobian()) {
    lin_fn = [integr, dt](double t, const ConstVectorRef& x,
                          const ConstVectorRef& u, MatrixRef A, MatrixRef B) {
      integr.LinearizeStep(t, dt, x, u, A, B);
    };
    step_and_lin_fn = [integr, dt](double t, const ConstVectorRef& x,
                                   const ConstVectorRef& u, VectorRef x_next,
                                   MatrixRef A, MatrixRef B) {
      integr.StepAndLinearize(t, dt, x, u, x_next, A, B);
    };
  }
  return {
      nx_,
      nu_,
      [integr, dt](double t, const ConstVectorRef& x, const ConstVectorRef& u,
                   VectorRef x_next) { integr.Step(t, dt, x, u, x_next); },
      std::move(lin_fn),
      std::move(step_and_lin_fn),
      fd_eps,
      fd_scheme};
}

}  // namespace ct
