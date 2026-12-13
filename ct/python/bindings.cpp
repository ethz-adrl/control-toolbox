#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/function.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "ct/ct.hpp"
#ifdef CT_USE_MUJOCO
#include "ct/mujoco.hpp"
#endif

namespace nb = nanobind;
using namespace nb::literals;

namespace {

using PyStageQuadTuple =
    std::tuple<ct::Matrix, ct::Matrix, ct::Matrix, ct::Vector, ct::Vector>;
using PyTerminalQuadTuple = std::pair<ct::Matrix, ct::Vector>;

// Borrowed Python reference whose owner sits inside the owning Python
// object's __dict__["_ct_keepalive"] alongside a capsule deleter. With
// nb::dynamic_attr(), CPython's cyclic GC traverses and breaks cross-language
// lambda.__globals__ cycles cleanly without nanobind shutdown leak warnings.
struct PyCallbackSlot {
  PyObject* fn = nullptr;
};

constexpr const char* kKeepaliveAttr = "_ct_keepalive";

nb::list EnsureKeepaliveList(nb::handle owner) {
  if (!nb::hasattr(owner, kKeepaliveAttr)) {
    nb::list items;
    nb::setattr(owner, kKeepaliveAttr, items);
    return items;
  }
  return nb::cast<nb::list>(nb::getattr(owner, kKeepaliveAttr));
}

std::shared_ptr<PyCallbackSlot> AttachPyCallable(nb::handle owner,
                                                 nb::object fn) {
  if (!PyCallable_Check(fn.ptr())) {
    throw std::invalid_argument("Expected a callable Python object");
  }
  auto slot = std::make_shared<PyCallbackSlot>();
  slot->fn = fn.ptr();

  auto* sp = new std::shared_ptr<PyCallbackSlot>(slot);
  nb::capsule guard(sp, [](void* raw) noexcept {
    auto* ptr = static_cast<std::shared_ptr<PyCallbackSlot>*>(raw);
    if (*ptr) {
      (*ptr)->fn = nullptr;
    }
    delete ptr;
  });

  nb::list items = EnsureKeepaliveList(owner);
  items.append(nb::make_tuple(std::move(fn), std::move(guard)));
  return slot;
}

void InheritKeepalive(nb::handle dst, nb::handle src) {
  if (!src || src.is_none() || !nb::hasattr(src, kKeepaliveAttr)) {
    return;
  }
  nb::list src_items = nb::cast<nb::list>(nb::getattr(src, kKeepaliveAttr));
  if (nb::len(src_items) == 0) {
    return;
  }
  nb::list dst_items = EnsureKeepaliveList(dst);
  for (nb::handle item : src_items) {
    dst_items.append(item);
  }
}

nb::handle BorrowCallable(const std::shared_ptr<PyCallbackSlot>& slot,
                          const char* name) {
  if (!slot || slot->fn == nullptr) {
    throw std::runtime_error(std::string(name) +
                             " Python callback is no longer alive");
  }
  return nb::handle(slot->fn);
}

ct::DiscreteDynamicsFn WrapStepSlot(int nx,
                                    std::shared_ptr<PyCallbackSlot> slot) {
  return [nx, slot = std::move(slot)](double t, const ct::ConstVectorRef& x,
                                      const ct::ConstVectorRef& u,
                                      ct::VectorRef x_next) {
    nb::gil_scoped_acquire gil;
    nb::object res =
        BorrowCallable(slot, "step_fn")(t, ct::Vector(x), ct::Vector(u));
    auto out = nb::cast<ct::Vector>(res);
    ct::detail::CheckSize(out, nx, "python step_fn output");
    x_next = out;
  };
}

ct::LinearizeFn WrapLinearizeSlot(int nx, int nu,
                                  std::shared_ptr<PyCallbackSlot> slot) {
  return [nx, nu, slot = std::move(slot)](double t, const ct::ConstVectorRef& x,
                                          const ct::ConstVectorRef& u,
                                          ct::MatrixRef A, ct::MatrixRef B) {
    nb::gil_scoped_acquire gil;
    nb::object res =
        BorrowCallable(slot, "linearize_fn")(t, ct::Vector(x), ct::Vector(u));
    auto [A_out, B_out] = nb::cast<std::pair<ct::Matrix, ct::Matrix>>(res);
    ct::detail::CheckShape(A_out, nx, nx, "python linearize A");
    ct::detail::CheckShape(B_out, nx, nu, "python linearize B");
    A = A_out;
    B = B_out;
  };
}

ct::ContinuousOdeFn WrapOdeSlot(int nx, std::shared_ptr<PyCallbackSlot> slot) {
  return [nx, slot = std::move(slot)](double t, const ct::ConstVectorRef& x,
                                      const ct::ConstVectorRef& u,
                                      ct::VectorRef x_dot) {
    nb::gil_scoped_acquire gil;
    nb::object res =
        BorrowCallable(slot, "ode_fn")(t, ct::Vector(x), ct::Vector(u));
    auto out = nb::cast<ct::Vector>(res);
    ct::detail::CheckSize(out, nx, "python ode_fn output");
    x_dot = out;
  };
}

ct::MeasurementFn WrapMeasSlot(int ny, std::shared_ptr<PyCallbackSlot> slot) {
  return [ny, slot = std::move(slot)](double t, const ct::ConstVectorRef& x,
                                      ct::VectorRef y) {
    nb::gil_scoped_acquire gil;
    nb::object res = BorrowCallable(slot, "h_fn")(t, ct::Vector(x));
    auto out = nb::cast<ct::Vector>(res);
    ct::detail::CheckSize(out, ny, "python h_fn output");
    y = out;
  };
}

}  // namespace

NB_MODULE(_ct, m) {
  m.doc() = "Modern C++20 Control Toolbox dynamic bindings";

  nb::class_<ct::PID::Parameters>(
      m, "PIDParameters", "Configuration parameters for a scalar PID loop.")
      .def(nb::init<>())
      .def_rw("kp", &ct::PID::Parameters::kp)
      .def_rw("ki", &ct::PID::Parameters::ki)
      .def_rw("kd", &ct::PID::Parameters::kd)
      .def_rw("dt", &ct::PID::Parameters::dt)
      .def_rw("u_min", &ct::PID::Parameters::u_min)
      .def_rw("u_max", &ct::PID::Parameters::u_max)
      .def_rw("i_max", &ct::PID::Parameters::i_max)
      .def_rw("anti_windup", &ct::PID::Parameters::anti_windup);

  nb::class_<ct::PID>(
      m, "PID", "Scalar PID controller with anti-windup and output saturation.")
      .def(nb::init<>())
      .def(nb::init<const ct::PID::Parameters&>(), "params"_a)
      .def("set_parameters", &ct::PID::SetParameters, "params"_a,
           "Update PID gains and saturation limits.")
      .def("set_setpoint", &ct::PID::SetSetpoint, "state"_a,
           "derivative"_a = 0.0, "Set desired target state and velocity.")
      .def("reset", &ct::PID::Reset, "initial_state"_a = 0.0,
           "initial_integral"_a = 0.0,
           "Reset integrator and finite-difference state.")
      .def("compute", &ct::PID::Compute, "state"_a, "derivative"_a,
           "dt"_a = -1.0, "Compute control from measured state and derivative.")
      .def("compute_from_state", &ct::PID::ComputeFromState, "state"_a,
           "dt"_a = -1.0,
           "Compute control using internal backward-difference derivative.")
      .def_prop_ro("integral_error", &ct::PID::integral_error);

  nb::enum_<ct::InterpolationType>(
      m, "InterpolationType", "Time interpolation mode for feedback policies.")
      .value("ZeroOrderHold", ct::InterpolationType::kZeroOrderHold)
      .value("Linear", ct::InterpolationType::kLinear);

  nb::class_<ct::StateFeedbackPolicy>(m, "StateFeedbackPolicy",
                                      "Time-varying affine feedback policy "
                                      "u(t, x) = u_ff(t) - K(t)(x - x_ref(t)).")
      .def(nb::init<>())
      .def(nb::init<int, int, int, ct::InterpolationType>(), "nx"_a, "nu"_a,
           "num_steps"_a, "interp"_a = ct::InterpolationType::kZeroOrderHold)
      .def("resize", &ct::StateFeedbackPolicy::Resize, "nx"_a, "nu"_a,
           "num_steps"_a, "Resize pre-allocated trajectory buffers.")
      .def("set_trajectory", &ct::StateFeedbackPolicy::SetTrajectory, "t"_a,
           "x_ref"_a, "u_ff"_a, "K"_a,
           "interp"_a = ct::InterpolationType::kZeroOrderHold,
           "Set time, reference state, feedforward, and feedback gain "
           "sequences.")
      .def(
          "evaluate",
          [](const ct::StateFeedbackPolicy& self, double t,
             const ct::Vector& x) {
            ct::Vector u(self.nu());
            self.Evaluate(t, x, u);
            return u;
          },
          "t"_a, "x"_a, "Evaluate control law u(t, x) at query time t.")
      .def_prop_ro("nx", &ct::StateFeedbackPolicy::nx)
      .def_prop_ro("nu", &ct::StateFeedbackPolicy::nu)
      .def_prop_ro("num_steps", &ct::StateFeedbackPolicy::num_steps)
      .def_prop_ro("time", &ct::StateFeedbackPolicy::time)
      .def_prop_ro("x_ref", &ct::StateFeedbackPolicy::x_ref)
      .def_prop_ro("u_ff", &ct::StateFeedbackPolicy::u_ff)
      .def_prop_ro("K", &ct::StateFeedbackPolicy::K);

  nb::enum_<ct::FiniteDiffLinearizer::Scheme>(
      m, "FiniteDiffScheme",
      "Finite-difference stencil for fallback dynamics linearization.")
      .value("Central", ct::FiniteDiffLinearizer::Scheme::kCentral)
      .value("Forward", ct::FiniteDiffLinearizer::Scheme::kForward);

  nb::class_<ct::DiscreteDynamics>(
      m, "DiscreteDynamics", nb::dynamic_attr(),
      "Discrete-time dynamics x_{k+1} = f(t, x_k, u_k) and its linearization.")
      .def_static(
          "from_callable",
          [](int nx, int nu, nb::callable step_fn, nb::object linearize_fn,
             double fd_eps, ct::FiniteDiffLinearizer::Scheme fd_scheme) {
            nb::object out = nb::cast(ct::DiscreteDynamics(
                nx, nu,
                [](double, const ct::ConstVectorRef&, const ct::ConstVectorRef&,
                   ct::VectorRef) {}));
            auto step_slot = AttachPyCallable(out, nb::object(step_fn));
            ct::LinearizeFn lin_cpp;
            if (!linearize_fn.is_none()) {
              auto lin_slot = AttachPyCallable(out, linearize_fn);
              lin_cpp = WrapLinearizeSlot(nx, nu, std::move(lin_slot));
            }
            nb::cast<ct::DiscreteDynamics&>(out).Configure(
                nx, nu, WrapStepSlot(nx, std::move(step_slot)),
                std::move(lin_cpp), fd_eps, fd_scheme);
            return out;
          },
          "nx"_a, "nu"_a, "step_fn"_a, "linearize_fn"_a = nb::none(),
          "fd_eps"_a = 1e-6,
          "fd_scheme"_a = ct::FiniteDiffLinearizer::Scheme::kForward,
          "Construct DiscreteDynamics from Python step (and optional "
          "linearize) callables.")
      .def_static("from_c_library", &ct::DiscreteDynamics::FromCLibrary, "nx"_a,
                  "nu"_a, "library_path"_a, "step_symbol"_a = "ct_step",
                  "lin_symbol"_a = "", "fd_eps"_a = 1e-6,
                  "fd_scheme"_a = ct::FiniteDiffLinearizer::Scheme::kForward,
                  "Load native C-ABI discrete step (and optional column-major "
                  "Jacobian) from a shared library.")
      .def_prop_ro("nx", &ct::DiscreteDynamics::nx)
      .def_prop_ro("nu", &ct::DiscreteDynamics::nu)
      .def_prop_ro("has_analytic_jacobian",
                   &ct::DiscreteDynamics::has_analytic_jacobian)
      .def(
          "evaluate",
          [](const ct::DiscreteDynamics& self, double t, const ct::Vector& x,
             const ct::Vector& u) {
            ct::Vector xn(self.nx());
            self.Evaluate(t, x, u, xn);
            return xn;
          },
          "t"_a, "x"_a, "u"_a, "Evaluate discrete state transition f(t, x, u).")
      .def(
          "linearize",
          [](const ct::DiscreteDynamics& self, double t, const ct::Vector& x,
             const ct::Vector& u) {
            ct::Matrix A(self.nx(), self.nx());
            ct::Matrix B(self.nx(), self.nu());
            self.Linearize(t, x, u, A, B);
            return std::make_pair(A, B);
          },
          "t"_a, "x"_a, "u"_a,
          "Compute discrete Jacobians (A, B) at (t, x, u).");

  nb::class_<ct::RK4Integrator>(
      m, "RK4Integrator", nb::dynamic_attr(),
      "Fixed-step 4th-order Runge-Kutta integrator for x_dot = f(t, x, u).")
      .def_static(
          "from_continuous",
          [](int nx, int nu, nb::callable ode_fn, nb::object jacobian_fn) {
            nb::object out = nb::cast(ct::RK4Integrator(
                nx, nu,
                [](double, const ct::ConstVectorRef&, const ct::ConstVectorRef&,
                   ct::VectorRef) {}));
            auto slot = AttachPyCallable(out, nb::object(ode_fn));
            ct::LinearizeFn jac_cpp;
            if (!jacobian_fn.is_none()) {
              auto jac_slot = AttachPyCallable(out, jacobian_fn);
              jac_cpp = WrapLinearizeSlot(nx, nu, std::move(jac_slot));
            }
            nb::cast<ct::RK4Integrator&>(out).Configure(
                nx, nu, WrapOdeSlot(nx, std::move(slot)), std::move(jac_cpp));
            return out;
          },
          "nx"_a, "nu"_a, "ode_fn"_a, "jacobian_fn"_a = nb::none(),
          "Construct RK4Integrator from Python ODE callback ode_fn(t, x, u) "
          "and optional continuous Jacobian jacobian_fn(t, x, u) -> (Ac, Bc).")
      .def_static("from_c_library", &ct::RK4Integrator::FromCLibrary, "nx"_a,
                  "nu"_a, "library_path"_a, "ode_symbol"_a = "ct_ode",
                  "lin_symbol"_a = "",
                  "Load native C-ABI ODE and optional continuous Jacobian "
                  "(Ac, Bc) with zero Python callbacks.")
      .def_prop_ro("nx", &ct::RK4Integrator::nx)
      .def_prop_ro("nu", &ct::RK4Integrator::nu)
      .def_prop_ro("has_analytic_jacobian",
                   &ct::RK4Integrator::has_analytic_jacobian)
      .def(
          "step",
          [](const ct::RK4Integrator& self, double t, double dt,
             const ct::Vector& x, const ct::Vector& u, int substeps) {
            ct::Vector xn(self.nx());
            self.Step(t, dt, x, u, xn, substeps);
            return xn;
          },
          "t"_a, "dt"_a, "x"_a, "u"_a, "substeps"_a = 1,
          "Integrate continuous dynamics over interval dt with substeps RK4 "
          "steps.")
      .def(
          "as_discrete_dynamics",
          [](nb::handle_t<ct::RK4Integrator> self, double dt, int substeps,
             double fd_eps, ct::FiniteDiffLinearizer::Scheme fd_scheme) {
            nb::object out = nb::cast(
                nb::cast<const ct::RK4Integrator&>(self).AsDiscreteDynamics(
                    dt, substeps, fd_eps, fd_scheme));
            InheritKeepalive(out, self);
            return nb::typed<nb::object, ct::DiscreteDynamics>(out);
          },
          "dt"_a, "substeps"_a = 1, "fd_eps"_a = 1e-6,
          "fd_scheme"_a = ct::FiniteDiffLinearizer::Scheme::kForward,
          "Wrap this integrator with fixed (dt, substeps) as a "
          "DiscreteDynamics.");

  nb::class_<ct::SemiImplicitEulerIntegrator>(
      m, "SemiImplicitEulerIntegrator", nb::dynamic_attr(),
      "Semi-implicit (symplectic) Euler integrator for partitioned states "
      "x = [q; v].")
      .def_static(
          "from_continuous",
          [](int nq, int nv, int nu, nb::callable ode_fn,
             nb::object jacobian_fn, bool velocity_is_qdot) {
            const int nx = nq + nv;
            nb::object out = nb::cast(ct::SemiImplicitEulerIntegrator(
                nq, nv, nu,
                [](double, const ct::ConstVectorRef&, const ct::ConstVectorRef&,
                   ct::VectorRef) {},
                nullptr, velocity_is_qdot));
            auto slot = AttachPyCallable(out, nb::object(ode_fn));
            ct::LinearizeFn jac_cpp;
            if (!jacobian_fn.is_none()) {
              auto jac_slot = AttachPyCallable(out, jacobian_fn);
              jac_cpp = WrapLinearizeSlot(nx, nu, std::move(jac_slot));
            }
            nb::cast<ct::SemiImplicitEulerIntegrator&>(out).Configure(
                nq, nv, nu, WrapOdeSlot(nx, std::move(slot)),
                std::move(jac_cpp), velocity_is_qdot);
            return out;
          },
          "nq"_a, "nv"_a, "nu"_a, "ode_fn"_a, "jacobian_fn"_a = nb::none(),
          "velocity_is_qdot"_a = false,
          "Construct SemiImplicitEulerIntegrator from continuous ODE (and "
          "optional Jacobian).")
      .def_static("from_c_library",
                  &ct::SemiImplicitEulerIntegrator::FromCLibrary, "nq"_a,
                  "nv"_a, "nu"_a, "library_path"_a, "ode_symbol"_a = "ct_ode",
                  "lin_symbol"_a = "", "velocity_is_qdot"_a = false,
                  "Load native C-ABI ODE (and optional Jacobian) into "
                  "SemiImplicitEulerIntegrator.")
      .def_prop_ro("nq", &ct::SemiImplicitEulerIntegrator::nq)
      .def_prop_ro("nv", &ct::SemiImplicitEulerIntegrator::nv)
      .def_prop_ro("nx", &ct::SemiImplicitEulerIntegrator::nx)
      .def_prop_ro("nu", &ct::SemiImplicitEulerIntegrator::nu)
      .def_prop_ro("has_analytic_jacobian",
                   &ct::SemiImplicitEulerIntegrator::has_analytic_jacobian)
      .def(
          "step",
          [](const ct::SemiImplicitEulerIntegrator& self, double t, double dt,
             const ct::Vector& x, const ct::Vector& u, int substeps) {
            ct::Vector xn(self.nx());
            self.Step(t, dt, x, u, xn, substeps);
            return xn;
          },
          "t"_a, "dt"_a, "x"_a, "u"_a, "substeps"_a = 1)
      .def(
          "as_discrete_dynamics",
          [](nb::handle_t<ct::SemiImplicitEulerIntegrator> self, double dt,
             int substeps, double fd_eps,
             ct::FiniteDiffLinearizer::Scheme fd_scheme) {
            nb::object out = nb::cast(
                nb::cast<const ct::SemiImplicitEulerIntegrator&>(self)
                    .AsDiscreteDynamics(dt, substeps, fd_eps, fd_scheme));
            InheritKeepalive(out, self);
            return nb::typed<nb::object, ct::DiscreteDynamics>(out);
          },
          "dt"_a, "substeps"_a = 1, "fd_eps"_a = 1e-6,
          "fd_scheme"_a = ct::FiniteDiffLinearizer::Scheme::kForward);

  nb::class_<ct::ImplicitEulerIntegrator::Options>(
      m, "ImplicitEulerOptions",
      "Newton and line-search options for ImplicitEulerIntegrator.")
      .def(nb::init<>())
      .def_rw("max_newton_iters",
              &ct::ImplicitEulerIntegrator::Options::max_newton_iters)
      .def_rw("newton_tol", &ct::ImplicitEulerIntegrator::Options::newton_tol)
      .def_rw("use_line_search",
              &ct::ImplicitEulerIntegrator::Options::use_line_search)
      .def_rw("fd_eps", &ct::ImplicitEulerIntegrator::Options::fd_eps);

  nb::class_<ct::ImplicitEulerIntegrator>(
      m, "ImplicitEulerIntegrator", nb::dynamic_attr(),
      "Implicit Backward-Euler integrator with Newton solver and IFT "
      "sensitivities.")
      .def_static(
          "from_continuous",
          [](int nx, int nu, nb::callable ode_fn, nb::object jacobian_fn) {
            nb::object out = nb::cast(ct::ImplicitEulerIntegrator(
                nx, nu,
                [](double, const ct::ConstVectorRef&, const ct::ConstVectorRef&,
                   ct::VectorRef) {}));
            auto slot = AttachPyCallable(out, nb::object(ode_fn));
            ct::LinearizeFn jac_cpp;
            if (!jacobian_fn.is_none()) {
              auto jac_slot = AttachPyCallable(out, jacobian_fn);
              jac_cpp = WrapLinearizeSlot(nx, nu, std::move(jac_slot));
            }
            nb::cast<ct::ImplicitEulerIntegrator&>(out).Configure(
                nx, nu, WrapOdeSlot(nx, std::move(slot)), std::move(jac_cpp));
            return out;
          },
          "nx"_a, "nu"_a, "ode_fn"_a, "jacobian_fn"_a = nb::none())
      .def_static("from_c_library", &ct::ImplicitEulerIntegrator::FromCLibrary,
                  "nx"_a, "nu"_a, "library_path"_a, "ode_symbol"_a = "ct_ode",
                  "lin_symbol"_a = "")
      .def("set_options", &ct::ImplicitEulerIntegrator::SetOptions, "opts"_a)
      .def_prop_ro("options", &ct::ImplicitEulerIntegrator::options)
      .def_prop_ro("nx", &ct::ImplicitEulerIntegrator::nx)
      .def_prop_ro("nu", &ct::ImplicitEulerIntegrator::nu)
      .def_prop_ro("has_analytic_jacobian",
                   &ct::ImplicitEulerIntegrator::has_analytic_jacobian)
      .def(
          "step",
          [](const ct::ImplicitEulerIntegrator& self, double t, double dt,
             const ct::Vector& x, const ct::Vector& u, int substeps) {
            ct::Vector xn(self.nx());
            self.Step(t, dt, x, u, xn, substeps);
            return xn;
          },
          "t"_a, "dt"_a, "x"_a, "u"_a, "substeps"_a = 1)
      .def(
          "as_discrete_dynamics",
          [](nb::handle_t<ct::ImplicitEulerIntegrator> self, double dt,
             int substeps, double fd_eps) {
            nb::object out =
                nb::cast(nb::cast<const ct::ImplicitEulerIntegrator&>(self)
                             .AsDiscreteDynamics(dt, substeps, fd_eps));
            InheritKeepalive(out, self);
            return nb::typed<nb::object, ct::DiscreteDynamics>(out);
          },
          "dt"_a, "substeps"_a = 1, "fd_eps"_a = 1e-6);

  nb::class_<ct::LqrResult>(
      m, "LqrResult", "Result of infinite-horizon CARE/DARE LQR synthesis.")
      .def_ro("converged", &ct::LqrResult::converged)
      .def_ro("K", &ct::LqrResult::K)
      .def_ro("P", &ct::LqrResult::P);

  m.def(
      "lqr",
      [](const ct::Matrix& A, const ct::Matrix& B, const ct::Matrix& Q,
         const ct::Matrix& R) { return ct::Lqr(A, B, Q, R); },
      "A"_a, "B"_a, "Q"_a, "R"_a,
      "Solve continuous-time LQR problem and return LqrResult(converged, K, "
      "P).");
  m.def(
      "lqr",
      [](const ct::Matrix& A, const ct::Matrix& B, const ct::Matrix& Q,
         const ct::Matrix& R,
         const ct::Matrix& N) { return ct::Lqr(A, B, Q, R, N); },
      "A"_a, "B"_a, "Q"_a, "R"_a, "N"_a,
      "Solve continuous-time LQR with state-input cross weight N.");

  m.def(
      "dlqr",
      [](const ct::Matrix& A, const ct::Matrix& B, const ct::Matrix& Q,
         const ct::Matrix& R) { return ct::Dlqr(A, B, Q, R); },
      "A"_a, "B"_a, "Q"_a, "R"_a,
      "Solve discrete-time LQR problem and return LqrResult(converged, K, P).");
  m.def(
      "dlqr",
      [](const ct::Matrix& A, const ct::Matrix& B, const ct::Matrix& Q,
         const ct::Matrix& R,
         const ct::Matrix& N) { return ct::Dlqr(A, B, Q, R, N); },
      "A"_a, "B"_a, "Q"_a, "R"_a, "N"_a,
      "Solve discrete-time LQR with state-input cross weight N.");

  nb::class_<ct::LQOCProblem::Solution>(
      m, "LQOCSolution",
      "Solution trajectories and feedback gains from LQOCSolver.")
      .def(nb::init<>())
      .def_ro("dx", &ct::LQOCProblem::Solution::dx)
      .def_ro("du", &ct::LQOCProblem::Solution::du)
      .def_ro("L", &ct::LQOCProblem::Solution::L)
      .def_ro("lv", &ct::LQOCProblem::Solution::lv)
      .def_ro("cost", &ct::LQOCProblem::Solution::cost);

  nb::class_<ct::LQOCProblem>(m, "LQOCProblem",
                              "Stage-wise linear-quadratic optimal control "
                              "problem matrices and bounds.")
      .def(nb::init<>())
      .def("resize", &ct::LQOCProblem::Resize, "nx"_a, "nu"_a, "horizon"_a,
           "max_ng"_a = 0)
      .def("clear_constraints", &ct::LQOCProblem::ClearConstraints)
      .def_rw("Q", &ct::LQOCProblem::Q)
      .def_rw("R", &ct::LQOCProblem::R)
      .def_rw("P", &ct::LQOCProblem::P)
      .def_rw("q", &ct::LQOCProblem::q)
      .def_rw("r", &ct::LQOCProblem::r)
      .def_rw("A", &ct::LQOCProblem::A)
      .def_rw("B", &ct::LQOCProblem::B)
      .def_rw("b", &ct::LQOCProblem::b)
      .def_rw("has_u_bounds", &ct::LQOCProblem::has_u_bounds)
      .def_rw("du_lb", &ct::LQOCProblem::du_lb)
      .def_rw("du_ub", &ct::LQOCProblem::du_ub)
      .def_rw("has_x_bounds", &ct::LQOCProblem::has_x_bounds)
      .def_rw("dx_lb", &ct::LQOCProblem::dx_lb)
      .def_rw("dx_ub", &ct::LQOCProblem::dx_ub);

  nb::enum_<ct::LQOCSolver::Backend>(m, "LQOCBackend",
                                     "QP backend used by LQOCSolver and ILQR.")
      .value("Auto", ct::LQOCSolver::Backend::kAuto)
      .value("Riccati", ct::LQOCSolver::Backend::kRiccati)
      .value("HPIPM", ct::LQOCSolver::Backend::kHpipm);

  nb::class_<ct::LQOCSolver::Options>(m, "LQOCOptions",
                                      "Configuration options for LQOCSolver.")
      .def(nb::init<>())
      .def_rw("backend", &ct::LQOCSolver::Options::backend)
      .def_rw("regularization", &ct::LQOCSolver::Options::regularization)
      .def_rw("hpipm_max_iter", &ct::LQOCSolver::Options::hpipm_max_iter)
      .def_rw("hpipm_tol", &ct::LQOCSolver::Options::hpipm_tol)
      .def_rw("freeze_allocations",
              &ct::LQOCSolver::Options::freeze_allocations);

  nb::class_<ct::LQOCSolver>(
      m, "LQOCSolver",
      "Fast stage-wise LQ optimal control solver (Riccati and optional HPIPM).")
      .def(nb::init<>())
      .def("resize", &ct::LQOCSolver::Resize, "nx"_a, "nu"_a, "horizon"_a,
           "max_ng"_a = 0)
      .def("set_options", &ct::LQOCSolver::SetOptions, "options"_a)
      .def_static("has_hpipm_support", &ct::LQOCSolver::HasHpipmSupport)
      .def(
          "solve",
          [](ct::LQOCSolver& self, const ct::LQOCProblem& prob) {
            ct::LQOCProblem::Solution sol;
            bool ok = self.Solve(prob, sol);
            return std::make_pair(ok, sol);
          },
          "prob"_a, "Solve prob and return (converged, LQOCSolution).");

  nb::class_<ct::CostModel>(m, "CostModel", nb::dynamic_attr(),
                            "Stage and terminal cost specification for ILQR "
                            "and MPC (quadratic or custom).")
      .def_static(
          "quadratic",
          [](const ct::Matrix& Q, const ct::Matrix& R, const ct::Matrix& Qf,
             const ct::Vector& x_ref, const ct::Vector& u_ref,
             const ct::Matrix& P) {
            return ct::CostModel::Quadratic(Q, R, Qf, x_ref, u_ref, P);
          },
          "Q"_a, "R"_a, "Qf"_a, "x_ref"_a = ct::Vector{},
          "u_ref"_a = ct::Vector{}, "P"_a = ct::Matrix{},
          "Create native C++ quadratic tracking cost 0.5*(dx^T Q dx + du^T R "
          "du + 2 du^T P dx).")
      .def_static(
          "custom",
          [](int nx, int nu, nb::callable stage_fn, nb::callable term_fn,
             nb::object stage_quad_fn, nb::object terminal_quad_fn,
             double fd_eps) {
            nb::object out = nb::cast(ct::CostModel{});
            auto stage_slot = AttachPyCallable(out, nb::object(stage_fn));
            auto term_slot = AttachPyCallable(out, nb::object(term_fn));

            ct::CostModel::StageQuadFn stage_q_cpp;
            if (!stage_quad_fn.is_none()) {
              auto sq_slot = AttachPyCallable(out, stage_quad_fn);
              stage_q_cpp = [nx, nu, sq_slot = std::move(sq_slot)](
                                double t, const ct::ConstVectorRef& x,
                                const ct::ConstVectorRef& u, ct::MatrixRef Q,
                                ct::MatrixRef R, ct::MatrixRef P,
                                ct::VectorRef q, ct::VectorRef r) {
                nb::gil_scoped_acquire gil;
                nb::object res = BorrowCallable(sq_slot, "stage_quad_fn")(
                    t, ct::Vector(x), ct::Vector(u));
                auto [Q_o, R_o, P_o, q_o, r_o] =
                    nb::cast<PyStageQuadTuple>(res);
                ct::detail::CheckShape(Q_o, nx, nx, "stage_quad_fn Q");
                ct::detail::CheckShape(R_o, nu, nu, "stage_quad_fn R");
                ct::detail::CheckShape(P_o, nu, nx, "stage_quad_fn P");
                ct::detail::CheckSize(q_o, nx, "stage_quad_fn q");
                ct::detail::CheckSize(r_o, nu, "stage_quad_fn r");
                Q = Q_o;
                R = R_o;
                P = P_o;
                q = q_o;
                r = r_o;
              };
            }

            ct::CostModel::TerminalQuadFn term_q_cpp;
            if (!terminal_quad_fn.is_none()) {
              auto tq_slot = AttachPyCallable(out, terminal_quad_fn);
              term_q_cpp = [nx, tq_slot = std::move(tq_slot)](
                               double t, const ct::ConstVectorRef& x,
                               ct::MatrixRef Qf, ct::VectorRef qf) {
                nb::gil_scoped_acquire gil;
                nb::object res = BorrowCallable(tq_slot, "terminal_quad_fn")(
                    t, ct::Vector(x));
                auto [Qf_o, qf_o] = nb::cast<PyTerminalQuadTuple>(res);
                ct::detail::CheckShape(Qf_o, nx, nx, "terminal_quad_fn Qf");
                ct::detail::CheckSize(qf_o, nx, "terminal_quad_fn qf");
                Qf = Qf_o;
                qf = qf_o;
              };
            }

            nb::cast<ct::CostModel&>(out) = ct::CostModel::Custom(
                nx, nu,
                [stage_slot = std::move(stage_slot)](
                    double t, const ct::ConstVectorRef& x,
                    const ct::ConstVectorRef& u) {
                  nb::gil_scoped_acquire gil;
                  return nb::cast<double>(BorrowCallable(
                      stage_slot, "stage_fn")(t, ct::Vector(x), ct::Vector(u)));
                },
                [term_slot = std::move(term_slot)](
                    double t, const ct::ConstVectorRef& x) {
                  nb::gil_scoped_acquire gil;
                  return nb::cast<double>(BorrowCallable(
                      term_slot, "terminal_fn")(t, ct::Vector(x)));
                },
                std::move(stage_q_cpp), std::move(term_q_cpp), fd_eps);
            return out;
          },
          "nx"_a, "nu"_a, "stage_fn"_a, "terminal_fn"_a,
          "stage_quad_fn"_a = nb::none(), "terminal_quad_fn"_a = nb::none(),
          "fd_eps"_a = 1e-6,
          "Create custom nonlinear cost model (supply "
          "stage_quad_fn/terminal_quad_fn to avoid Python FD).")
      .def_prop_ro("nx", &ct::CostModel::nx)
      .def_prop_ro("nu", &ct::CostModel::nu)
      .def(
          "set_reference",
          [](ct::CostModel& self, const ct::Vector& x_ref,
             const ct::Vector& u_ref) { self.SetReference(x_ref, u_ref); },
          "x_ref"_a, "u_ref"_a,
          "Set constant stage and terminal references for a quadratic cost.")
      .def(
          "set_terminal_reference",
          [](ct::CostModel& self, const ct::Vector& x_ref_terminal) {
            self.SetTerminalReference(x_ref_terminal);
          },
          "x_ref_terminal"_a, "Override terminal reference state.")
      .def("set_trajectory_reference", &ct::CostModel::SetTrajectoryReference,
           "x_ref"_a, "u_ref"_a,
           "Set time-varying state (horizon+1) and input (horizon) references.")
      .def(
          "evaluate_stage",
          [](const ct::CostModel& self, int stage, double t,
             const ct::Vector& x, const ct::Vector& u) {
            return self.EvaluateStage(stage, t, x, u);
          },
          "stage"_a, "t"_a, "x"_a, "u"_a)
      .def(
          "evaluate_terminal",
          [](const ct::CostModel& self, double t, const ct::Vector& x) {
            return self.EvaluateTerminal(t, x);
          },
          "t"_a, "x"_a);

  nb::class_<ct::ILQR::Options>(
      m, "ILQROptions", "Configuration options for ILQR and MPC solvers.")
      .def(nb::init<>())
      .def_rw("max_iterations", &ct::ILQR::Options::max_iterations)
      .def_rw("cost_tolerance", &ct::ILQR::Options::cost_tolerance)
      .def_rw("step_tolerance", &ct::ILQR::Options::step_tolerance)
      .def_rw("line_search_min_alpha",
              &ct::ILQR::Options::line_search_min_alpha)
      .def_rw("line_search_decay", &ct::ILQR::Options::line_search_decay)
      .def_rw("lm_init", &ct::ILQR::Options::lm_init)
      .def_rw("lm_factor", &ct::ILQR::Options::lm_factor)
      .def_rw("lm_max", &ct::ILQR::Options::lm_max)
      .def_rw("qp_backend", &ct::ILQR::Options::qp_backend)
      .def_rw("hpipm_max_iter", &ct::ILQR::Options::hpipm_max_iter)
      .def_rw("hpipm_tol", &ct::ILQR::Options::hpipm_tol);

  nb::class_<ct::ILQR::Result>(
      m, "ILQRResult", "Convergence telemetry returned by ILQR and MPC.")
      .def_ro("converged", &ct::ILQR::Result::converged)
      .def_ro("iterations", &ct::ILQR::Result::iterations)
      .def_ro("initial_cost", &ct::ILQR::Result::initial_cost)
      .def_ro("final_cost", &ct::ILQR::Result::final_cost)
      .def_ro("final_step_norm", &ct::ILQR::Result::final_step_norm);

  nb::class_<ct::ILQR>(m, "ILQR", nb::dynamic_attr(),
                       "Iterative Linear-Quadratic Regulator with Riccati or "
                       "HPIPM box constraints.")
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt) {
             nb::object out = nb::cast(
                 ct::ILQR(nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                          nb::cast<const ct::CostModel&>(cost_h), horizon, dt));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a)
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt, const ct::ILQR::Options& opts) {
             nb::object out = nb::cast(ct::ILQR(
                 nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                 nb::cast<const ct::CostModel&>(cost_h), horizon, dt, opts));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a, "options"_a)
      .def("set_options", &ct::ILQR::SetOptions, "options"_a)
      .def_prop_ro("options", &ct::ILQR::options)
      .def_prop_ro("nx", &ct::ILQR::nx)
      .def_prop_ro("nu", &ct::ILQR::nu)
      .def_prop_ro("horizon", &ct::ILQR::horizon)
      .def_prop_ro("dt", &ct::ILQR::dt)
      .def_prop_ro("cost_model", nb::overload_cast<>(&ct::ILQR::cost_model),
                   nb::rv_policy::reference_internal,
                   "Mutable reference to the internal CostModel for updating "
                   "references between solves.")
      .def(
          "set_input_bounds",
          [](ct::ILQR& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.SetInputBounds(lb, ub);
          },
          "lb"_a, "ub"_a, "Set box constraints lb <= u <= ub (uses HPIPM).")
      .def(
          "set_state_bounds",
          [](ct::ILQR& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.SetStateBounds(lb, ub);
          },
          "lb"_a, "ub"_a, "Set box constraints lb <= x <= ub (uses HPIPM).")
      .def("clear_bounds", &ct::ILQR::ClearBounds)
      .def("set_initial_guess", &ct::ILQR::SetInitialGuess, "u_init"_a)
      .def(
          "set_constant_initial_guess",
          [](ct::ILQR& self, const ct::Vector& u_init) {
            self.SetConstantInitialGuess(u_init);
          },
          "u_init"_a)
      .def("shift_warm_start", &ct::ILQR::ShiftWarmStart, "shift_steps"_a = 1)
      .def(
          "solve",
          [](ct::ILQR& self, const ct::Vector& x0, double t0) {
            ct::StateFeedbackPolicy policy;
            auto res = self.Solve(x0, policy, t0);
            return std::make_pair(res, policy);
          },
          "x0"_a, "t0"_a = 0.0,
          "Solve finite-horizon trajectory optimization from x0 starting at "
          "t0.")
      .def_prop_ro("x_trajectory", &ct::ILQR::x_trajectory)
      .def_prop_ro("u_trajectory", &ct::ILQR::u_trajectory)
      .def_prop_ro("feedback_gains", &ct::ILQR::feedback_gains);

  nb::class_<ct::MPC>(
      m, "MPC", nb::dynamic_attr(),
      "Real-time warm-started Model Predictive Controller wrapping ILQR.")
      .def_static("default_options", &ct::MPC::DefaultOptions,
                  "Return default MPC ILQROptions (15 max iterations).")
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt) {
             nb::object out = nb::cast(
                 ct::MPC(nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                         nb::cast<const ct::CostModel&>(cost_h), horizon, dt));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a)
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt, const ct::ILQR::Options& opts) {
             nb::object out = nb::cast(ct::MPC(
                 nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                 nb::cast<const ct::CostModel&>(cost_h), horizon, dt, opts));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a, "options"_a)
      .def(
          "set_input_bounds",
          [](ct::MPC& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.solver().SetInputBounds(lb, ub);
          },
          "lb"_a, "ub"_a, "Set box constraints lb <= u <= ub on internal ILQR.")
      .def(
          "set_state_bounds",
          [](ct::MPC& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.solver().SetStateBounds(lb, ub);
          },
          "lb"_a, "ub"_a, "Set box constraints lb <= x <= ub on internal ILQR.")
      .def("clear_bounds", [](ct::MPC& self) { self.solver().ClearBounds(); })
      .def(
          "reset",
          [](ct::MPC& self, const ct::Vector& u_init) { self.Reset(u_init); },
          "u_init"_a = ct::Vector{})
      .def(
          "step",
          [](ct::MPC& self, double t_now, const ct::Vector& x_now) {
            ct::Vector u0(self.solver().nu());
            auto res = self.Step(t_now, x_now, u0);
            return std::make_pair(u0, res);
          },
          "t_now"_a, "x_now"_a,
          "Solve receding-horizon MPC at time t_now and state x_now; returns "
          "(u0, ILQRResult).")
      .def_prop_ro("solver", nb::overload_cast<>(&ct::MPC::solver),
                   nb::rv_policy::reference_internal)
      .def_prop_ro("policy", &ct::MPC::policy,
                   nb::rv_policy::reference_internal);

  nb::class_<ct::ExtendedKalmanFilter>(
      m, "ExtendedKalmanFilter", nb::dynamic_attr(),
      "Discrete-time Extended Kalman Filter (EKF).")
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h, int ny,
                       nb::callable h_fn, const ct::Matrix& Q,
                       const ct::Matrix& R, const ct::Vector& x0,
                       const ct::Matrix& P0) {
             nb::object out = nb::cast(ct::ExtendedKalmanFilter{});
             auto h_slot = AttachPyCallable(out, nb::object(h_fn));
             InheritKeepalive(out, dyn_h);
             nb::cast<ct::ExtendedKalmanFilter&>(out) =
                 ct::ExtendedKalmanFilter(
                     nb::cast<const ct::DiscreteDynamics&>(dyn_h), ny,
                     WrapMeasSlot(ny, std::move(h_slot)), Q, R, x0, P0);
             return out;
           }),
           "dynamics"_a, "ny"_a, "h_fn"_a, "Q"_a, "R"_a, "x0"_a, "P0"_a)
      .def(
          "predict",
          [](ct::ExtendedKalmanFilter& self, double t, const ct::Vector& u) {
            return self.Predict(t, u);
          },
          "t"_a, "u"_a)
      .def("try_update", &ct::ExtendedKalmanFilter::TryUpdate, "t"_a, "y"_a)
      .def(
          "update",
          [](ct::ExtendedKalmanFilter& self, double t, const ct::Vector& y) {
            return self.Update(t, y);
          },
          "t"_a, "y"_a)
      .def_prop_ro("state", &ct::ExtendedKalmanFilter::state)
      .def_prop_ro("covariance", &ct::ExtendedKalmanFilter::covariance);

  nb::class_<ct::UnscentedKalmanFilter>(
      m, "UnscentedKalmanFilter", nb::dynamic_attr(),
      "Discrete-time Unscented Kalman Filter (UKF).")
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h, int ny,
                       nb::callable h_fn, const ct::Matrix& Q,
                       const ct::Matrix& R, const ct::Vector& x0,
                       const ct::Matrix& P0) {
             nb::object out = nb::cast(ct::UnscentedKalmanFilter{});
             auto h_slot = AttachPyCallable(out, nb::object(h_fn));
             InheritKeepalive(out, dyn_h);
             nb::cast<ct::UnscentedKalmanFilter&>(out) =
                 ct::UnscentedKalmanFilter(
                     nb::cast<const ct::DiscreteDynamics&>(dyn_h), ny,
                     WrapMeasSlot(ny, std::move(h_slot)), Q, R, x0, P0);
             return out;
           }),
           "dynamics"_a, "ny"_a, "h_fn"_a, "Q"_a, "R"_a, "x0"_a, "P0"_a)
      .def(
          "predict",
          [](ct::UnscentedKalmanFilter& self, double t, const ct::Vector& u) {
            return self.Predict(t, u);
          },
          "t"_a, "u"_a)
      .def("try_update", &ct::UnscentedKalmanFilter::TryUpdate, "t"_a, "y"_a)
      .def(
          "update",
          [](ct::UnscentedKalmanFilter& self, double t, const ct::Vector& y) {
            return self.Update(t, y);
          },
          "t"_a, "y"_a)
      .def_prop_ro("state", &ct::UnscentedKalmanFilter::state)
      .def_prop_ro("covariance", &ct::UnscentedKalmanFilter::covariance);

  nb::class_<ct::SteadyStateKalmanFilter>(
      m, "SteadyStateKalmanFilter",
      "Steady-state Linear Kalman Filter backed by DARE.")
      .def(nb::init<const ct::Matrix&, const ct::Matrix&, const ct::Matrix&,
                    const ct::Matrix&, const ct::Matrix&, const ct::Vector&>(),
           "A"_a, "B"_a, "C"_a, "Q"_a, "R"_a, "x0"_a)
      .def(
          "predict",
          [](ct::SteadyStateKalmanFilter& self, const ct::Vector& u) {
            return self.Predict(u);
          },
          "u"_a)
      .def(
          "update",
          [](ct::SteadyStateKalmanFilter& self, const ct::Vector& y) {
            return self.Update(y);
          },
          "y"_a)
      .def_prop_ro("state", &ct::SteadyStateKalmanFilter::state)
      .def_prop_ro("covariance", &ct::SteadyStateKalmanFilter::covariance)
      .def_prop_ro("gain", &ct::SteadyStateKalmanFilter::gain);

#ifdef CT_USE_MUJOCO
  m.attr("HAS_MUJOCO") = true;
  nb::class_<ct::MuJoCoDynamics>(m, "MuJoCoDynamics",
                                 "Native C++ MuJoCo dynamics wrapper with "
                                 "in-process mjd_transitionFD linearization.")
      .def_static("from_xml_string", &ct::MuJoCoDynamics::FromXmlString,
                  "xml"_a)
      .def_static("from_xml_path", &ct::MuJoCoDynamics::FromXmlPath, "path"_a)
      .def_prop_ro("nx", &ct::MuJoCoDynamics::nx)
      .def_prop_ro("nu", &ct::MuJoCoDynamics::nu)
      .def_prop_ro("nq", &ct::MuJoCoDynamics::nq)
      .def_prop_ro("nv", &ct::MuJoCoDynamics::nv)
      .def_prop_ro("na", &ct::MuJoCoDynamics::na)
      .def_prop_ro("timestep", &ct::MuJoCoDynamics::timestep)
      .def(
          "step",
          [](ct::MuJoCoDynamics& self, double t, const ct::Vector& x,
             const ct::Vector& u, int substeps) {
            ct::Vector xn(self.nx());
            self.Step(t, x, u, xn, substeps);
            return xn;
          },
          "t"_a, "x"_a, "u"_a, "substeps"_a = 1)
      .def(
          "linearize",
          [](ct::MuJoCoDynamics& self, double t, const ct::Vector& x,
             const ct::Vector& u, double eps, bool centered, int substeps) {
            ct::Matrix A(self.nx(), self.nx());
            ct::Matrix B(self.nx(), self.nu());
            self.Linearize(t, x, u, A, B, eps, centered, substeps);
            return std::make_pair(A, B);
          },
          "t"_a, "x"_a, "u"_a, "eps"_a = 1e-6, "centered"_a = true,
          "substeps"_a = 1)
      .def("as_discrete_dynamics", &ct::MuJoCoDynamics::AsDiscreteDynamics,
           "substeps"_a = 1, "eps"_a = 1e-6);
#else
  m.attr("HAS_MUJOCO") = false;
#endif
}
