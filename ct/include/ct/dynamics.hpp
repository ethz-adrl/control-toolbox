#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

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

using EvalAndLinearizeFn = std::function<void(
    double t, const ConstVectorRef& x, const ConstVectorRef& u, VectorRef y,
    MatrixRef A, MatrixRef B)>;

/// Optional step/substep observer callback used during multi-step ODE
/// rollouts. Return true to continue integration, false to stop early.
using StepObserverFn = std::function<bool(double t, const ConstVectorRef& x)>;

struct LtiDiscretization {
  Matrix A_d;
  Matrix B_d;
};

/// Exact zero-order-hold (Van Loan) matrix-exponential discretization of
/// continuous LTI dynamics x_dot = A_c * x + B_c * u over step dt.
[[nodiscard]] LtiDiscretization ExactDiscretize(const ConstMatrixRef& A_c,
                                                const ConstMatrixRef& B_c,
                                                double dt);

struct ModeSwitch {
  double time = 0.0;
  int mode = 0;
};

/// Time-indexed mode schedule for switched / hybrid dynamics.
class PhaseSequence {
 public:
  PhaseSequence() = default;
  explicit PhaseSequence(int initial_mode);

  void Reset(int initial_mode);
  void AddSwitch(double time, int mode);
  [[nodiscard]] int initial_mode() const { return initial_mode_; }
  [[nodiscard]] int ModeAt(double t) const;
  [[nodiscard]] const std::vector<ModeSwitch>& switches() const {
    return switches_;
  }

 private:
  int initial_mode_ = 0;
  std::vector<ModeSwitch> switches_;
};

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

  /// Forward-difference state Jacobian A = df/dx (ny x nx) reusing nominal y0.
  void LinearizeStateWithNominal(const MapFn& fn, double t,
                                 const ConstVectorRef& x,
                                 const ConstVectorRef& u,
                                 const ConstVectorRef& y0, MatrixRef A) const;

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
  DiscreteDynamics(int nx, int nu, DiscreteDynamicsFn step_fn,
                   LinearizeFn linearize_fn, EvalAndLinearizeFn step_and_lin_fn,
                   double fd_eps = 1e-6,
                   FdScheme fd_scheme = FdScheme::kForward);

  [[nodiscard]] static DiscreteDynamics FromCLibrary(
      int nx, int nu, const std::string& library_path,
      const std::string& step_symbol = "ct_step",
      const std::string& lin_symbol = "", double fd_eps = 1e-6,
      FdScheme fd_scheme = FdScheme::kForward);

  /// Discrete linear dynamics x_{k+1} = A_d x_k + B_d u_k with exact Jacobian.
  [[nodiscard]] static DiscreteDynamics FromLTI(const ConstMatrixRef& A_d,
                                                const ConstMatrixRef& B_d);

  /// Continuous LTI x_dot = A_c x + B_c u exactly ZOH-discretized at step dt.
  [[nodiscard]] static DiscreteDynamics FromContinuousLTI(
      const ConstMatrixRef& A_c, const ConstMatrixRef& B_c, double dt);

  /// Multi-DOF damped second-order system q_ddot + 2*zeta*wn*q_dot + wn^2*q =
  /// B_v * u, exactly ZOH-discretized at step dt (states x = [q; q_dot]).
  [[nodiscard]] static DiscreteDynamics FromSecondOrder(int nq, double wn,
                                                        double zeta, double dt,
                                                        int nu = -1);

  /// Switched discrete-time dynamics dispatching to modes[schedule.ModeAt(t)].
  [[nodiscard]] static DiscreteDynamics FromSwitched(
      int nx, int nu, std::vector<DiscreteDynamics> modes,
      const PhaseSequence& schedule);

  void Configure(int nx, int nu, DiscreteDynamicsFn step_fn,
                 LinearizeFn linearize_fn = nullptr, double fd_eps = 1e-6,
                 FdScheme fd_scheme = FdScheme::kForward);
  void Configure(int nx, int nu, DiscreteDynamicsFn step_fn,
                 LinearizeFn linearize_fn, EvalAndLinearizeFn step_and_lin_fn,
                 double fd_eps = 1e-6, FdScheme fd_scheme = FdScheme::kForward);

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] bool has_analytic_jacobian() const {
    return static_cast<bool>(linearize_fn_) ||
           static_cast<bool>(step_and_lin_fn_);
  }
  [[nodiscard]] bool has_fused_eval_and_linearize() const {
    return static_cast<bool>(step_and_lin_fn_);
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

  /// Evaluates x_next = f(t, x, u) and discrete sensitivities (A, B) in a
  /// single fused pass whenever supported by the underlying integrator or
  /// model.
  void EvaluateAndLinearize(double t, const ConstVectorRef& x,
                            const ConstVectorRef& u, VectorRef x_next,
                            MatrixRef A, MatrixRef B) const;

 private:
  int nx_ = 0;
  int nu_ = 0;
  DiscreteDynamicsFn step_fn_;
  LinearizeFn linearize_fn_;
  EvalAndLinearizeFn step_and_lin_fn_;
  FiniteDiffLinearizer fd_;
};

/// Fixed-step 4th-order Runge-Kutta integrator for continuous ODEs
/// x_dot = f(t, x, u), with optional continuous-time Jacobian (A_c, B_c) for
/// exact variational sensitivity propagation. Pre-allocates all stage buffers.
class RK4Integrator {
 public:
  RK4Integrator() = default;
  RK4Integrator(int nx, int nu, ContinuousOdeFn ode_fn,
                LinearizeFn jacobian_fn = nullptr,
                EvalAndLinearizeFn eval_and_lin_fn = nullptr);

  [[nodiscard]] static RK4Integrator FromCLibrary(
      int nx, int nu, const std::string& library_path,
      const std::string& ode_symbol = "ct_ode",
      const std::string& lin_symbol = "");

  void Configure(int nx, int nu, ContinuousOdeFn ode_fn,
                 LinearizeFn jacobian_fn = nullptr,
                 EvalAndLinearizeFn eval_and_lin_fn = nullptr);

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] bool has_analytic_jacobian() const {
    return static_cast<bool>(jacobian_fn_) ||
           static_cast<bool>(eval_and_lin_fn_);
  }

  void Step(double t, double dt, const ConstVectorRef& x,
            const ConstVectorRef& u, VectorRef x_next, int substeps = 1) const;

  /// Integrates dt across substeps while invoking observer(t_cur, x_cur).
  /// Returns false if stopped early by observer.
  bool StepWithObserver(double t, double dt, const ConstVectorRef& x,
                        const ConstVectorRef& u, VectorRef x_next, int substeps,
                        const StepObserverFn& observer) const;

  /// Propagates discrete sensitivities (A_d, B_d) across substeps RK4 stages
  /// using the configured continuous-time Jacobian function.
  void LinearizeStep(double t, double dt, const ConstVectorRef& x,
                     const ConstVectorRef& u, MatrixRef A, MatrixRef B,
                     int substeps = 1) const;

  /// Computes both x_next and discrete sensitivities (A_d, B_d) in a single
  /// fused RK4 pass without duplicate ODE evaluations.
  void StepAndLinearize(double t, double dt, const ConstVectorRef& x,
                        const ConstVectorRef& u, VectorRef x_next, MatrixRef A,
                        MatrixRef B, int substeps = 1) const;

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
  bool StepImpl(double t, double dt, const ConstVectorRef& x,
                const ConstVectorRef& u, VectorRef* x_out, MatrixRef* A_out,
                MatrixRef* B_out, int substeps,
                const StepObserverFn& observer) const;

  int nx_ = 0;
  int nu_ = 0;
  ContinuousOdeFn ode_fn_;
  LinearizeFn jacobian_fn_;
  EvalAndLinearizeFn eval_and_lin_fn_;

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

/// Semi-implicit (symplectic) Euler integrator for partitioned states
/// x = [q; v] (nq positions followed by nv velocities, nx = nq + nv):
///   v_{k+1} = v_k + h * f_v(t, q_k, v_k, u)
///   q_{k+1} = q_k + h * f_q(t, q_k, v_{k+1}, u)
/// Setting velocity_is_qdot = true skips the second evaluation when q_dot == v.
/// Supports exact multi-substep variational sensitivities with zero malloc.
class SemiImplicitEulerIntegrator {
 public:
  SemiImplicitEulerIntegrator() = default;
  SemiImplicitEulerIntegrator(int nq, int nv, int nu, ContinuousOdeFn ode_fn,
                              LinearizeFn jacobian_fn = nullptr,
                              bool velocity_is_qdot = false,
                              EvalAndLinearizeFn eval_and_lin_fn = nullptr);

  [[nodiscard]] static SemiImplicitEulerIntegrator FromCLibrary(
      int nq, int nv, int nu, const std::string& library_path,
      const std::string& ode_symbol = "ct_ode",
      const std::string& lin_symbol = "", bool velocity_is_qdot = false);

  void Configure(int nq, int nv, int nu, ContinuousOdeFn ode_fn,
                 LinearizeFn jacobian_fn = nullptr,
                 bool velocity_is_qdot = false,
                 EvalAndLinearizeFn eval_and_lin_fn = nullptr);

  [[nodiscard]] int nq() const { return nq_; }
  [[nodiscard]] int nv() const { return nv_; }
  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] bool velocity_is_qdot() const { return velocity_is_qdot_; }
  [[nodiscard]] bool has_analytic_jacobian() const {
    return static_cast<bool>(jacobian_fn_) ||
           static_cast<bool>(eval_and_lin_fn_);
  }

  void Step(double t, double dt, const ConstVectorRef& x,
            const ConstVectorRef& u, VectorRef x_next, int substeps = 1) const;

  bool StepWithObserver(double t, double dt, const ConstVectorRef& x,
                        const ConstVectorRef& u, VectorRef x_next, int substeps,
                        const StepObserverFn& observer) const;

  void LinearizeStep(double t, double dt, const ConstVectorRef& x,
                     const ConstVectorRef& u, MatrixRef A, MatrixRef B,
                     int substeps = 1) const;

  void StepAndLinearize(double t, double dt, const ConstVectorRef& x,
                        const ConstVectorRef& u, VectorRef x_next, MatrixRef A,
                        MatrixRef B, int substeps = 1) const;

  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(
      double dt, int substeps = 1, double fd_eps = 1e-6,
      FiniteDiffLinearizer::Scheme fd_scheme =
          FiniteDiffLinearizer::Scheme::kForward) const;

  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(
      double dt, int substeps, LinearizeFn continuous_jacobian_fn,
      double fd_eps = 1e-6) const;

 private:
  bool StepImpl(double t, double dt, const ConstVectorRef& x,
                const ConstVectorRef& u, VectorRef* x_out, MatrixRef* A_out,
                MatrixRef* B_out, int substeps,
                const StepObserverFn& observer) const;

  int nq_ = 0;
  int nv_ = 0;
  int nx_ = 0;
  int nu_ = 0;
  bool velocity_is_qdot_ = false;
  ContinuousOdeFn ode_fn_;
  LinearizeFn jacobian_fn_;
  EvalAndLinearizeFn eval_and_lin_fn_;

  mutable Vector k1_;
  mutable Vector k2_;
  mutable Vector x_cur_;
  mutable Vector x_tmp_;

  mutable Matrix ac1_;
  mutable Matrix bc1_;
  mutable Matrix ac2_;
  mutable Matrix bc2_;
  mutable Matrix phi_x_;
  mutable Matrix phi_u_;
  mutable Matrix svx_;
  mutable Matrix svu_;
  mutable Matrix sqx_;
  mutable Matrix squ_;
  mutable Matrix tmp_vx_;
  mutable Matrix tmp_vu_;
  mutable Matrix tmp_qx_;
  mutable Matrix tmp_qu_;
};

/// Implicit Backward-Euler integrator solving
///   x_{k+1} = x_k + h * f(t + h, x_{k+1}, u)
/// via damped Newton iterations per substep, with exact Implicit Function
/// Theorem (IFT) discrete sensitivities (A_d, B_d). Zero runtime malloc.
class ImplicitEulerIntegrator {
 public:
  struct Options {
    int max_newton_iters = 12;
    double newton_tol = 1e-10;
    bool use_line_search = true;
    double fd_eps = 1e-6;
  };

  ImplicitEulerIntegrator() = default;
  ImplicitEulerIntegrator(int nx, int nu, ContinuousOdeFn ode_fn,
                          LinearizeFn jacobian_fn = nullptr,
                          EvalAndLinearizeFn eval_and_lin_fn = nullptr);

  [[nodiscard]] static ImplicitEulerIntegrator FromCLibrary(
      int nx, int nu, const std::string& library_path,
      const std::string& ode_symbol = "ct_ode",
      const std::string& lin_symbol = "");

  void Configure(int nx, int nu, ContinuousOdeFn ode_fn,
                 LinearizeFn jacobian_fn = nullptr,
                 EvalAndLinearizeFn eval_and_lin_fn = nullptr);

  void SetOptions(const Options& opts);
  [[nodiscard]] const Options& options() const { return opts_; }

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] bool has_analytic_jacobian() const {
    return static_cast<bool>(jacobian_fn_) ||
           static_cast<bool>(eval_and_lin_fn_);
  }

  void Step(double t, double dt, const ConstVectorRef& x,
            const ConstVectorRef& u, VectorRef x_next, int substeps = 1) const;

  bool StepWithObserver(double t, double dt, const ConstVectorRef& x,
                        const ConstVectorRef& u, VectorRef x_next, int substeps,
                        const StepObserverFn& observer) const;

  void LinearizeStep(double t, double dt, const ConstVectorRef& x,
                     const ConstVectorRef& u, MatrixRef A, MatrixRef B,
                     int substeps = 1) const;

  void StepAndLinearize(double t, double dt, const ConstVectorRef& x,
                        const ConstVectorRef& u, VectorRef x_next, MatrixRef A,
                        MatrixRef B, int substeps = 1) const;

  /// Wraps Backward Euler as DiscreteDynamics using exact IFT sensitivities
  /// (analytic Ac/Bc when configured, or continuous forward-FD Ac/Bc).
  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(double dt, int substeps = 1,
                                                    double fd_eps = 1e-6) const;

  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(
      double dt, int substeps, LinearizeFn continuous_jacobian_fn,
      double fd_eps = 1e-6) const;

 private:
  bool StepImpl(double t, double dt, const ConstVectorRef& x,
                const ConstVectorRef& u, VectorRef* x_out, MatrixRef* A_out,
                MatrixRef* B_out, int substeps,
                const StepObserverFn& observer) const;
  void SolveSubstep(double t_cur, double h, const ConstVectorRef& u,
                    VectorRef x_io) const;

  int nx_ = 0;
  int nu_ = 0;
  Options opts_;
  ContinuousOdeFn ode_fn_;
  LinearizeFn jacobian_fn_;
  EvalAndLinearizeFn eval_and_lin_fn_;
  FiniteDiffLinearizer fd_;

  mutable Vector f_buf_;
  mutable Vector res_;
  mutable Vector delta_;
  mutable Vector x_cur_;
  mutable Vector x_next_;
  mutable Vector x_cand_;
  mutable Vector f_cand_;
  mutable Vector res_cand_;

  mutable Matrix eye_;
  mutable Matrix ac_;
  mutable Matrix bc_;
  mutable Matrix jg_;
  mutable Matrix phi_x_;
  mutable Matrix phi_u_;
  mutable Matrix rhs_u_;
  mutable Matrix tmp_xx_;
  mutable Matrix tmp_xu_;
  mutable Matrix lu_mat_;
  mutable std::vector<int> piv_;
};

/// Adaptive 5(4) Dormand-Prince ODE45 integrator (Boost-free, pre-allocated).
class ODE45Integrator {
 public:
  struct Options {
    double abs_tol = 1e-8;
    double rel_tol = 1e-6;
    double dt_init = 1e-3;
    double min_dt = 1e-9;
    int max_steps = 10000;
  };

  ODE45Integrator() = default;
  ODE45Integrator(int nx, int nu, ContinuousOdeFn ode_fn,
                  LinearizeFn jacobian_fn = nullptr,
                  EvalAndLinearizeFn eval_and_lin_fn = nullptr);

  [[nodiscard]] static ODE45Integrator FromCLibrary(
      int nx, int nu, const std::string& library_path,
      const std::string& ode_symbol = "ct_ode",
      const std::string& lin_symbol = "");

  void Configure(int nx, int nu, ContinuousOdeFn ode_fn,
                 LinearizeFn jacobian_fn = nullptr,
                 EvalAndLinearizeFn eval_and_lin_fn = nullptr);
  void SetOptions(const Options& opts);
  [[nodiscard]] const Options& options() const { return opts_; }

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] bool has_analytic_jacobian() const {
    return static_cast<bool>(jacobian_fn_) ||
           static_cast<bool>(eval_and_lin_fn_);
  }

  /// Integrates x over [t0, t1] adaptively with optional observer callback.
  /// Returns false if stopped early by observer; throws if max_steps exceeded.
  bool Integrate(double t0, double t1, const ConstVectorRef& x,
                 const ConstVectorRef& u, VectorRef x_out,
                 const StepObserverFn& observer = nullptr) const;

  void Step(double t, double dt, const ConstVectorRef& x,
            const ConstVectorRef& u, VectorRef x_next) const;

  /// Propagates discrete sensitivities (A_d, B_d) over [t, t + dt] along the
  /// adaptive Dormand-Prince steps using jacobian_fn_.
  void LinearizeStep(double t, double dt, const ConstVectorRef& x,
                     const ConstVectorRef& u, MatrixRef A, MatrixRef B) const;

  /// Computes both x_next and discrete sensitivities (A_d, B_d) in a single
  /// adaptive Dormand-Prince integration pass.
  void StepAndLinearize(double t, double dt, const ConstVectorRef& x,
                        const ConstVectorRef& u, VectorRef x_next, MatrixRef A,
                        MatrixRef B) const;

  [[nodiscard]] DiscreteDynamics AsDiscreteDynamics(
      double dt, double fd_eps = 1e-6,
      FiniteDiffLinearizer::Scheme fd_scheme =
          FiniteDiffLinearizer::Scheme::kForward) const;

 private:
  bool IntegrateImpl(double t0, double t1, const ConstVectorRef& x,
                     const ConstVectorRef& u, VectorRef x_out,
                     const StepObserverFn& observer, MatrixRef* A_out,
                     MatrixRef* B_out) const;

  int nx_ = 0;
  int nu_ = 0;
  Options opts_{};
  ContinuousOdeFn ode_fn_;
  LinearizeFn jacobian_fn_;
  EvalAndLinearizeFn eval_and_lin_fn_;

  mutable Vector k1_;
  mutable Vector k2_;
  mutable Vector k3_;
  mutable Vector k4_;
  mutable Vector k5_;
  mutable Vector k6_;
  mutable Vector k7_;
  mutable Vector x_cur_;
  mutable Vector x_next_;
  mutable Vector x_tmp_;
  mutable Vector err_vec_;
  mutable Vector x_discard_;

  mutable Matrix ac_;
  mutable Matrix bc_;
  mutable Matrix phi_x_;
  mutable Matrix phi_u_;
  mutable Matrix s1x_;
  mutable Matrix s2x_;
  mutable Matrix s3x_;
  mutable Matrix s4x_;
  mutable Matrix s5x_;
  mutable Matrix s6x_;
  mutable Matrix s1u_;
  mutable Matrix s2u_;
  mutable Matrix s3u_;
  mutable Matrix s4u_;
  mutable Matrix s5u_;
  mutable Matrix s6u_;
  mutable Matrix tmp_xx_;
  mutable Matrix tmp_xu_;
};

}  // namespace ct
