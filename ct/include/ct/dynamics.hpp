#pragma once

#include <cstdint>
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
  enum class Scheme : std::uint8_t {
    kCentral = 0,
    kForward = 1,
  };

  using MapFn = std::function<void(double t, const ConstVectorRef& x,
                                   const ConstVectorRef& u, VectorRef y)>;

  FiniteDiffLinearizer() = default;
  FiniteDiffLinearizer(int nx, int nu, int ny = -1, double eps = 1e-6,
                       Scheme scheme = Scheme::kCentral);

  void Resize(int nx, int nu, int ny = -1);
  void set_eps(double eps);
  void set_scheme(Scheme scheme) { scheme_ = scheme; }
  [[nodiscard]] double eps() const { return eps_; }
  [[nodiscard]] Scheme scheme() const { return scheme_; }

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] int ny() const { return ny_; }

  /// Computes A = df/dx (ny x nx) and B = df/du (ny x nu) using the
  /// configured finite-difference scheme (central or forward).
  void Linearize(const MapFn& fn, double t, const ConstVectorRef& x,
                 const ConstVectorRef& u, MatrixRef A, MatrixRef B) const;

  /// Forward-difference Jacobian reusing a pre-evaluated nominal output y0 =
  /// fn(t, x, u), avoiding the nominal evaluation (nx + nu map calls total).
  void LinearizeWithNominal(const MapFn& fn, double t, const ConstVectorRef& x,
                            const ConstVectorRef& u, const ConstVectorRef& y0,
                            MatrixRef A, MatrixRef B) const;

 private:
  int nx_ = 0;
  int nu_ = 0;
  int ny_ = 0;
  double eps_ = 1e-6;
  Scheme scheme_ = Scheme::kCentral;

  mutable Vector x_pert_;
  mutable Vector u_pert_;
  mutable Vector y_plus_;
  mutable Vector y_minus_;
};

/// Encapsulates discrete-time system dynamics x_{k+1} = f(t, x_k, u_k) and its
/// linearization A = df/dx, B = df/du. Uses a caller-supplied analytic Jacobian
/// if given, or falls back to finite differences with zero allocations.
class DiscreteDynamics {
 public:
  using FdScheme = FiniteDiffLinearizer::Scheme;

  DiscreteDynamics() = default;
  DiscreteDynamics(int nx, int nu, DiscreteDynamicsFn step_fn,
                   LinearizeFn linearize_fn = nullptr, double fd_eps = 1e-6,
                   FdScheme fd_scheme = FdScheme::kForward);

  [[nodiscard]] static DiscreteDynamics FromCLibrary(
      int nx, int nu, const std::string& library_path,
      const std::string& step_symbol = "ct_step",
      const std::string& lin_symbol = "", double fd_eps = 1e-6,
      FdScheme fd_scheme = FdScheme::kForward);

  void Configure(int nx, int nu, DiscreteDynamicsFn step_fn,
                 LinearizeFn linearize_fn = nullptr, double fd_eps = 1e-6,
                 FdScheme fd_scheme = FdScheme::kForward);

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] bool has_analytic_jacobian() const {
    return static_cast<bool>(linearize_fn_);
  }
  [[nodiscard]] FdScheme fd_scheme() const { return fd_.scheme(); }

  void Evaluate(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                VectorRef x_next) const;

  void Linearize(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                 MatrixRef A, MatrixRef B) const;

  /// Linearizes using analytic Jacobian if available, reusing a caller-supplied
  /// nominal next state x_next_nominal when using forward finite differences.
  void LinearizeAt(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                   const ConstVectorRef& x_next_nominal, MatrixRef A,
                   MatrixRef B) const;

 private:
  int nx_ = 0;
  int nu_ = 0;
  DiscreteDynamicsFn step_fn_;
  LinearizeFn linearize_fn_;
  FiniteDiffLinearizer fd_;
};

/// Fixed-step 4th-order Runge-Kutta integrator for continuous ODEs
/// x_dot = f(t, x, u), with optional continuous-time Jacobian (A_c, B_c) for
/// exact variational sensitivity propagation. Pre-allocates all stage buffers.
class RK4Integrator {
 public:
  RK4Integrator() = default;
  RK4Integrator(int nx, int nu, ContinuousOdeFn ode_fn,
                LinearizeFn jacobian_fn = nullptr);

  [[nodiscard]] static RK4Integrator FromCLibrary(
      int nx, int nu, const std::string& library_path,
      const std::string& ode_symbol = "ct_ode",
      const std::string& lin_symbol = "");

  void Configure(int nx, int nu, ContinuousOdeFn ode_fn,
                 LinearizeFn jacobian_fn = nullptr);

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] bool has_analytic_jacobian() const {
    return static_cast<bool>(jacobian_fn_);
  }

  void Step(double t, double dt, const ConstVectorRef& x,
            const ConstVectorRef& u, VectorRef x_next, int substeps = 1) const;

  /// Propagates discrete sensitivities (A_d, B_d) across substeps RK4 stages
  /// using the configured continuous-time Jacobian function.
  void LinearizeStep(double t, double dt, const ConstVectorRef& x,
                     const ConstVectorRef& u, MatrixRef A, MatrixRef B,
                     int substeps = 1) const;

  /// Wraps this integrator with fixed dt/substeps into a DiscreteDynamics.
  /// Automatically uses exact RK4 variational sensitivities when a continuous
  /// Jacobian was configured on this integrator; otherwise uses finite
  /// differences (forward differences by default).
  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(
      double dt, int substeps = 1, double fd_eps = 1e-6,
      FiniteDiffLinearizer::Scheme fd_scheme =
          FiniteDiffLinearizer::Scheme::kForward) const;

  /// Wraps this integrator with an explicit continuous-time Jacobian (A_c, B_c)
  /// propagated through RK4 variational sensitivity equations.
  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(
      double dt, int substeps, LinearizeFn continuous_jacobian_fn,
      double fd_eps = 1e-6) const;

 private:
  int nx_ = 0;
  int nu_ = 0;
  ContinuousOdeFn ode_fn_;
  LinearizeFn jacobian_fn_;

  mutable Vector k1_;
  mutable Vector k2_;
  mutable Vector k3_;
  mutable Vector k4_;
  mutable Vector x_cur_;
  mutable Vector x_tmp_;

  mutable Matrix ac_;
  mutable Matrix bc_;
  mutable Matrix phi_x_;
  mutable Matrix phi_u_;
  mutable Matrix s1x_;
  mutable Matrix s2x_;
  mutable Matrix s3x_;
  mutable Matrix s4x_;
  mutable Matrix s1u_;
  mutable Matrix s2u_;
  mutable Matrix s3u_;
  mutable Matrix s4u_;
  mutable Matrix tmp_xx_;
  mutable Matrix tmp_xu_;
};

}  // namespace ct
