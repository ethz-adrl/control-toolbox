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
  if (eps <= 0.0) {
    throw std::invalid_argument("FiniteDiffLinearizer eps must be > 0");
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

DiscreteDynamics::DiscreteDynamics(int nx, int nu, DiscreteDynamicsFn step_fn,
                                   LinearizeFn linearize_fn, double fd_eps,
                                   FdScheme fd_scheme) {
  Configure(nx, nu, std::move(step_fn), std::move(linearize_fn), fd_eps,
            fd_scheme);
}

void DiscreteDynamics::Configure(int nx, int nu, DiscreteDynamicsFn step_fn,
                                 LinearizeFn linearize_fn, double fd_eps,
                                 FdScheme fd_scheme) {
  if (!step_fn) {
    throw std::invalid_argument("DiscreteDynamics step_fn must not be empty");
  }
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  nx_ = nx;
  nu_ = nu;
  step_fn_ = std::move(step_fn);
  linearize_fn_ = std::move(linearize_fn);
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

RK4Integrator::RK4Integrator(int nx, int nu, ContinuousOdeFn ode_fn,
                             LinearizeFn jacobian_fn) {
  Configure(nx, nu, std::move(ode_fn), std::move(jacobian_fn));
}

void RK4Integrator::Configure(int nx, int nu, ContinuousOdeFn ode_fn,
                              LinearizeFn jacobian_fn) {
  if (!ode_fn) {
    throw std::invalid_argument("RK4Integrator ode_fn must not be empty");
  }
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  nx_ = nx;
  nu_ = nu;
  ode_fn_ = std::move(ode_fn);
  jacobian_fn_ = std::move(jacobian_fn);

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

void RK4Integrator::Step(double t, double dt, const ConstVectorRef& x,
                         const ConstVectorRef& u, VectorRef x_next,
                         int substeps) const {
  if (!ode_fn_) {
    throw std::runtime_error("RK4Integrator is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckSize(x_next, nx_, "x_next");
  detail::CheckPositive(substeps, "substeps");

  const double h = dt / static_cast<double>(substeps);
  const double half_h = 0.5 * h;
  const double sixth_h = h / 6.0;

  x_cur_ = x;
  double t_cur = t;
  for (int s = 0; s < substeps; ++s) {
    ode_fn_(t_cur, x_cur_, u, k1_);

    x_tmp_.noalias() = x_cur_ + half_h * k1_;
    ode_fn_(t_cur + half_h, x_tmp_, u, k2_);

    x_tmp_.noalias() = x_cur_ + half_h * k2_;
    ode_fn_(t_cur + half_h, x_tmp_, u, k3_);

    x_tmp_.noalias() = x_cur_ + h * k3_;
    ode_fn_(t_cur + h, x_tmp_, u, k4_);

    x_cur_.noalias() += sixth_h * (k1_ + 2.0 * k2_ + 2.0 * k3_ + k4_);
    t_cur += h;
  }
  x_next = x_cur_;
}

void RK4Integrator::LinearizeStep(double t, double dt, const ConstVectorRef& x,
                                  const ConstVectorRef& u, MatrixRef A,
                                  MatrixRef B, int substeps) const {
  if (!ode_fn_ || !jacobian_fn_) {
    throw std::runtime_error(
        "RK4Integrator::LinearizeStep requires both ode_fn and jacobian_fn");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckShape(A, nx_, nx_, "A");
  detail::CheckShape(B, nx_, nu_, "B");
  detail::CheckPositive(substeps, "substeps");

  const double h = dt / static_cast<double>(substeps);
  const double half_h = 0.5 * h;
  const double sixth_h = h / 6.0;

  x_cur_ = x;
  phi_x_.setIdentity();
  phi_u_.setZero();
  double t_cur = t;

  for (int s = 0; s < substeps; ++s) {
    // Stage 1
    ode_fn_(t_cur, x_cur_, u, k1_);
    jacobian_fn_(t_cur, x_cur_, u, ac_, bc_);
    s1x_.noalias() = ac_ * phi_x_;
    s1u_.noalias() = bc_ + ac_ * phi_u_;

    // Stage 2
    x_tmp_.noalias() = x_cur_ + half_h * k1_;
    ode_fn_(t_cur + half_h, x_tmp_, u, k2_);
    jacobian_fn_(t_cur + half_h, x_tmp_, u, ac_, bc_);
    tmp_xx_.noalias() = phi_x_ + half_h * s1x_;
    tmp_xu_.noalias() = phi_u_ + half_h * s1u_;
    s2x_.noalias() = ac_ * tmp_xx_;
    s2u_.noalias() = bc_ + ac_ * tmp_xu_;

    // Stage 3
    x_tmp_.noalias() = x_cur_ + half_h * k2_;
    ode_fn_(t_cur + half_h, x_tmp_, u, k3_);
    jacobian_fn_(t_cur + half_h, x_tmp_, u, ac_, bc_);
    tmp_xx_.noalias() = phi_x_ + half_h * s2x_;
    tmp_xu_.noalias() = phi_u_ + half_h * s2u_;
    s3x_.noalias() = ac_ * tmp_xx_;
    s3u_.noalias() = bc_ + ac_ * tmp_xu_;

    // Stage 4 (skip redundant ODE evaluation on final substep)
    x_tmp_.noalias() = x_cur_ + h * k3_;
    if (s + 1 < substeps) {
      ode_fn_(t_cur + h, x_tmp_, u, k4_);
    }
    jacobian_fn_(t_cur + h, x_tmp_, u, ac_, bc_);
    tmp_xx_.noalias() = phi_x_ + h * s3x_;
    tmp_xu_.noalias() = phi_u_ + h * s3u_;
    s4x_.noalias() = ac_ * tmp_xx_;
    s4u_.noalias() = bc_ + ac_ * tmp_xu_;

    phi_x_.noalias() += sixth_h * (s1x_ + 2.0 * s2x_ + 2.0 * s3x_ + s4x_);
    phi_u_.noalias() += sixth_h * (s1u_ + 2.0 * s2u_ + 2.0 * s3u_ + s4u_);
    if (s + 1 < substeps) {
      x_cur_.noalias() += sixth_h * (k1_ + 2.0 * k2_ + 2.0 * k3_ + k4_);
      t_cur += h;
    }
  }
  A = phi_x_;
  B = phi_u_;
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
  if (jacobian_fn_) {
    lin_fn = [integr, dt, substeps](double t, const ConstVectorRef& x,
                                    const ConstVectorRef& u, MatrixRef A,
                                    MatrixRef B) {
      integr.LinearizeStep(t, dt, x, u, A, B, substeps);
    };
  }
  return {nx_,
          nu_,
          [integr, dt, substeps](double t, const ConstVectorRef& x,
                                 const ConstVectorRef& u, VectorRef x_next) {
            integr.Step(t, dt, x, u, x_next, substeps);
          },
          std::move(lin_fn),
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
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  auto lib = OpenSharedLibrary(library_path);
  auto ode_sym = LoadCSymbol<CContinuousOdeFn>(lib, library_path, ode_symbol);

  Vector x_buf = Vector::Zero(nx);
  Vector u_buf = Vector::Zero(nu);
  Vector out_buf = Vector::Zero(nx);
  auto ode_fn = [lib, ode_sym, x_buf, u_buf, out_buf](
                    double t, const ConstVectorRef& x, const ConstVectorRef& u,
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

  return {nx, nu, std::move(ode_fn), std::move(lin_fn)};
}

}  // namespace ct
