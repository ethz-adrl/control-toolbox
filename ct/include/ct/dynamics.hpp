#pragma once

#include <functional>
#include <string>

#include "ct/types.hpp"

namespace ct {

using DiscreteDynamicsFn =
    std::function<void(double t, const ConstVectorRef& x,
                       const ConstVectorRef& u, VectorRef x_next)>;

using ContinuousOdeFn =
    std::function<void(double t, const ConstVectorRef& x,
                       const ConstVectorRef& u, VectorRef x_dot)>;

using LinearizeFn =
    std::function<void(double t, const ConstVectorRef& x,
                       const ConstVectorRef& u, MatrixRef A, MatrixRef B)>;

/// Plain-C ABI callbacks for zero-overhead shared-library dynamics
/// (column-major A [nx*nx] and B [nx*nu] matching Eigen's default memory
/// layout).
using CDiscreteStepFn = void (*)(double t, const double* x, const double* u,
                                 double* x_next);
using CContinuousOdeFn = void (*)(double t, const double* x, const double* u,
                                  double* x_dot);
using CLinearizeFn = void (*)(double t, const double* x, const double* u,
                              double* A_col_major, double* B_col_major);

/// Finite-difference Jacobian evaluator for any R^nx x R^nu -> R^ny map.
/// All perturbation buffers are pre-allocated at construction/Resize().
class FiniteDiffLinearizer {
 public:
  using MapFn = std::function<void(double t, const ConstVectorRef& x,
                                   const ConstVectorRef& u, VectorRef y)>;

  FiniteDiffLinearizer() = default;
  FiniteDiffLinearizer(int nx, int nu, int ny = -1, double eps = 1e-6);

  void Resize(int nx, int nu, int ny = -1);
  void set_eps(double eps);
  [[nodiscard]] double eps() const { return eps_; }

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] int ny() const { return ny_; }

  /// Computes A = df/dx (ny x nx) and B = df/du (ny x nu) using central
  /// differences with adaptive step h_j = eps * max(1, |z_j|).
  void Linearize(const MapFn& fn, double t, const ConstVectorRef& x,
                 const ConstVectorRef& u, MatrixRef A, MatrixRef B) const;

 private:
  int nx_ = 0;
  int nu_ = 0;
  int ny_ = 0;
  double eps_ = 1e-6;

  mutable Vector x_pert_;
  mutable Vector u_pert_;
  mutable Vector y_plus_;
  mutable Vector y_minus_;
};

/// Encapsulates discrete-time system dynamics x_{k+1} = f(t, x_k, u_k) and its
/// linearization A = df/dx, B = df/du. Uses a caller-supplied analytic Jacobian
/// if given, or falls back to central finite differences with zero allocations.
class DiscreteDynamics {
 public:
  DiscreteDynamics() = default;
  DiscreteDynamics(int nx, int nu, DiscreteDynamicsFn step_fn,
                   LinearizeFn linearize_fn = nullptr, double fd_eps = 1e-6);

  [[nodiscard]] static DiscreteDynamics FromCLibrary(
      int nx, int nu, const std::string& library_path,
      const std::string& step_symbol = "ct_step",
      const std::string& lin_symbol = "", double fd_eps = 1e-6);

  void Configure(int nx, int nu, DiscreteDynamicsFn step_fn,
                 LinearizeFn linearize_fn = nullptr, double fd_eps = 1e-6);

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] bool has_analytic_jacobian() const {
    return static_cast<bool>(linearize_fn_);
  }

  void Evaluate(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                VectorRef x_next) const;

  void Linearize(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                 MatrixRef A, MatrixRef B) const;

 private:
  int nx_ = 0;
  int nu_ = 0;
  DiscreteDynamicsFn step_fn_;
  LinearizeFn linearize_fn_;
  FiniteDiffLinearizer fd_;
};

/// Fixed-step 4th-order Runge-Kutta integrator for continuous ODEs
/// x_dot = f(t, x, u). Pre-allocates all stage buffers.
class RK4Integrator {
 public:
  RK4Integrator() = default;
  RK4Integrator(int nx, int nu, ContinuousOdeFn ode_fn);

  [[nodiscard]] static RK4Integrator FromCLibrary(
      int nx, int nu, const std::string& library_path,
      const std::string& ode_symbol = "ct_ode");

  void Configure(int nx, int nu, ContinuousOdeFn ode_fn);

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }

  void Step(double t, double dt, const ConstVectorRef& x,
            const ConstVectorRef& u, VectorRef x_next, int substeps = 1) const;

  /// Wraps this integrator with fixed dt/substeps into a DiscreteDynamics.
  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(double dt, int substeps = 1,
                                                    double fd_eps = 1e-6) const;

 private:
  int nx_ = 0;
  int nu_ = 0;
  ContinuousOdeFn ode_fn_;

  mutable Vector k1_;
  mutable Vector k2_;
  mutable Vector k3_;
  mutable Vector k4_;
  mutable Vector x_cur_;
  mutable Vector x_tmp_;
};

}  // namespace ct
