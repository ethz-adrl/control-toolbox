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
#include "ct/dms.hpp"
#ifdef CT_USE_MUJOCO
#include "ct/mujoco.hpp"
#endif
#ifdef CT_USE_PINOCCHIO
#include "ct/pinocchio.hpp"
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

bool EvalPyBool(nb::handle obj) {
  const int r = PyObject_IsTrue(obj.ptr());
  if (r < 0) {
    throw nb::python_error();
  }
  return r == 1;
}

nb::list EnsureKeepaliveList(nb::handle owner) {
  if (!nb::hasattr(owner, kKeepaliveAttr)) {
    nb::list items;
    nb::setattr(owner, kKeepaliveAttr, items);
    return items;
  }
  return nb::cast<nb::list>(nb::getattr(owner, kKeepaliveAttr));
}

void ClearKeepaliveTag(nb::handle owner, const char* tag) {
  if (!owner || owner.is_none() || !nb::hasattr(owner, kKeepaliveAttr)) {
    return;
  }
  nb::list items = nb::cast<nb::list>(nb::getattr(owner, kKeepaliveAttr));
  nb::list kept;
  const std::string tag_str(tag);
  for (nb::handle item : items) {
    nb::tuple entry = nb::cast<nb::tuple>(item);
    if (nb::cast<std::string>(entry[0]) != tag_str) {
      kept.append(item);
    }
  }
  items.clear();
  for (nb::handle item : kept) {
    items.append(item);
  }
}

std::shared_ptr<PyCallbackSlot> AttachPyCallable(nb::handle owner,
                                                 nb::object fn,
                                                 const char* tag = "other") {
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
  nb::tuple payload = nb::make_tuple(std::move(fn), std::move(guard));
  items.append(nb::make_tuple(nb::str(tag), std::move(payload)));
  return slot;
}

void InheritKeepalive(nb::handle dst, nb::handle src,
                      const char* override_tag = nullptr) {
  if (!src || src.is_none() || !nb::hasattr(src, kKeepaliveAttr)) {
    return;
  }
  nb::list src_items = nb::cast<nb::list>(nb::getattr(src, kKeepaliveAttr));
  if (nb::len(src_items) == 0) {
    return;
  }
  nb::list dst_items = EnsureKeepaliveList(dst);
  for (nb::handle item : src_items) {
    if (override_tag != nullptr) {
      nb::tuple entry = nb::cast<nb::tuple>(item);
      dst_items.append(nb::make_tuple(nb::str(override_tag), entry[1]));
    } else {
      dst_items.append(item);
    }
  }
}

template <typename Parent, typename Child, Child& (Parent::*Getter)()>
nb::object GetRefWithSharedKeepalive(nb::handle self_h) {
  nb::list shared = EnsureKeepaliveList(self_h);
  Child& child_ref = (nb::cast<Parent&>(self_h).*Getter)();
  nb::object child =
      nb::cast(child_ref, nb::rv_policy::reference_internal, self_h);
  nb::setattr(child, kKeepaliveAttr, shared);
  return child;
}

nb::handle BorrowCallable(const std::shared_ptr<PyCallbackSlot>& slot,
                          const char* name) {
  if (!slot || slot->fn == nullptr) {
    throw std::runtime_error(std::string(name) +
                             " Python callback is no longer alive");
  }
  return nb::handle(slot->fn);
}

ct::CostTerm::TaskPosJacFn WrapPyTaskPosFn(int nx, nb::handle owner,
                                           nb::object fn) {
  auto slot = AttachPyCallable(owner, std::move(fn));
  return [nx, slot = std::move(slot)](const ct::ConstVectorRef& x,
                                      ct::VectorRef p, ct::MatrixRef J_pos) {
    nb::gil_scoped_acquire gil;
    auto res = nb::cast<std::pair<ct::Vector, ct::Matrix>>(
        BorrowCallable(slot, "pos_fn")(ct::Vector(x)));
    ct::detail::CheckSize(res.first, 3, "pos_fn p");
    ct::detail::CheckShape(res.second, 3, nx, "pos_fn J_pos");
    p = res.first;
    J_pos = res.second;
  };
}

ct::CostTerm::TaskPoseJacFn WrapPyTaskPoseFn(int nx, nb::handle owner,
                                             nb::object fn) {
  auto slot = AttachPyCallable(owner, std::move(fn));
  return [nx, slot = std::move(slot)](
             const ct::ConstVectorRef& x, ct::VectorRef p, ct::MatrixRef R,
             ct::MatrixRef J_pos, ct::MatrixRef J_rot) {
    nb::gil_scoped_acquire gil;
    auto res =
        nb::cast<std::tuple<ct::Vector, ct::Matrix, ct::Matrix, ct::Matrix>>(
            BorrowCallable(slot, "pose_fn")(ct::Vector(x)));
    ct::detail::CheckSize(std::get<0>(res), 3, "pose_fn p");
    ct::detail::CheckShape(std::get<1>(res), 3, 3, "pose_fn R");
    ct::detail::CheckShape(std::get<2>(res), 3, nx, "pose_fn J_pos");
    ct::detail::CheckShape(std::get<3>(res), 3, nx, "pose_fn J_rot");
    p = std::get<0>(res);
    R = std::get<1>(res);
    J_pos = std::get<2>(res);
    J_rot = std::get<3>(res);
  };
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

template <typename Solver>
void BindNonlinearConstraints(nb::handle_t<Solver> self_h, int ng,
                              nb::callable eval_fn, const ct::Vector& lb,
                              const ct::Vector& ub, nb::object jac_fn,
                              double fd_eps) {
  auto& self = nb::cast<Solver&>(self_h);
  const int nx = self.nx();
  const int nu = self.nu();
  auto e_slot = AttachPyCallable(self_h, nb::object(eval_fn), "constraint");
  ct::StageConstraintFn e_cpp = [ng, e_slot = std::move(e_slot)](
                                    double t, const ct::ConstVectorRef& x,
                                    const ct::ConstVectorRef& u,
                                    ct::VectorRef g) {
    nb::gil_scoped_acquire gil;
    nb::object res = BorrowCallable(e_slot, "path_constraint_eval")(
        t, ct::Vector(x), ct::Vector(u));
    auto out = nb::cast<ct::Vector>(res);
    ct::detail::CheckSize(out, ng, "path constraint output");
    g = out;
  };
  ct::StageConstraintJacFn j_cpp;
  if (!jac_fn.is_none()) {
    auto j_slot = AttachPyCallable(self_h, jac_fn, "constraint");
    j_cpp = [nx, nu, ng, j_slot = std::move(j_slot)](
                double t, const ct::ConstVectorRef& x,
                const ct::ConstVectorRef& u, ct::MatrixRef C, ct::MatrixRef D) {
      nb::gil_scoped_acquire gil;
      nb::object res = BorrowCallable(j_slot, "path_constraint_jac")(
          t, ct::Vector(x), ct::Vector(u));
      auto [C_o, D_o] = nb::cast<std::pair<ct::Matrix, ct::Matrix>>(res);
      ct::detail::CheckShape(C_o, ng, nx, "path constraint C");
      ct::detail::CheckShape(D_o, ng, nu, "path constraint D");
      C = C_o;
      D = D_o;
    };
  }
  self.AddPathConstraint(ng, std::move(e_cpp), lb, ub, std::move(j_cpp),
                         fd_eps);
}

template <typename Solver>
void BindTerminalConstraints(nb::handle_t<Solver> self_h, int ng,
                             nb::callable eval_fn, const ct::Vector& lb,
                             const ct::Vector& ub, nb::object jac_fn,
                             double fd_eps) {
  auto& self = nb::cast<Solver&>(self_h);
  const int nx = self.nx();
  auto e_slot = AttachPyCallable(self_h, nb::object(eval_fn), "constraint");
  ct::TerminalConstraintFn e_cpp = [ng, e_slot = std::move(e_slot)](
                                       double t, const ct::ConstVectorRef& x,
                                       ct::VectorRef g) {
    nb::gil_scoped_acquire gil;
    nb::object res =
        BorrowCallable(e_slot, "terminal_constraint_eval")(t, ct::Vector(x));
    auto out = nb::cast<ct::Vector>(res);
    ct::detail::CheckSize(out, ng, "terminal constraint output");
    g = out;
  };
  ct::TerminalConstraintJacFn j_cpp;
  if (!jac_fn.is_none()) {
    auto j_slot = AttachPyCallable(self_h, jac_fn, "constraint");
    j_cpp = [nx, ng, j_slot = std::move(j_slot)](
                double t, const ct::ConstVectorRef& x, ct::MatrixRef C) {
      nb::gil_scoped_acquire gil;
      nb::object res =
          BorrowCallable(j_slot, "terminal_constraint_jac")(t, ct::Vector(x));
      auto C_o = nb::cast<ct::Matrix>(res);
      ct::detail::CheckShape(C_o, ng, nx, "terminal constraint C");
      C = C_o;
    };
  }
  self.AddTerminalConstraint(ng, std::move(e_cpp), lb, ub, std::move(j_cpp),
                             fd_eps);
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
      .def("reset", nb::overload_cast<>(&ct::PID::Reset),
           "Reset integrator and finite-difference state.")
      .def("reset", nb::overload_cast<double, double>(&ct::PID::Reset),
           "initial_state"_a, "initial_integral"_a = 0.0,
           "Reset integrator and finite-difference state with initial values.")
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

  nb::class_<ct::LtiDiscretization>(
      m, "LtiDiscretization",
      "Exact zero-order-hold discretized matrices (A_d, B_d).")
      .def_rw("A_d", &ct::LtiDiscretization::A_d)
      .def_rw("B_d", &ct::LtiDiscretization::B_d);

  m.def("exact_discretize", &ct::ExactDiscretize, "A_c"_a, "B_c"_a, "dt"_a,
        "Exact Van Loan matrix-exponential ZOH discretization of (A_c, B_c).");

  nb::class_<ct::ModeSwitch>(m, "ModeSwitch",
                             "Scheduled mode switch (time, mode).")
      .def(nb::init<>())
      .def_rw("time", &ct::ModeSwitch::time)
      .def_rw("mode", &ct::ModeSwitch::mode);

  nb::class_<ct::PhaseSequence>(
      m, "PhaseSequence",
      "Time-indexed mode schedule for switched / hybrid dynamics.")
      .def(nb::init<>())
      .def(nb::init<int>(), "initial_mode"_a)
      .def("reset", &ct::PhaseSequence::Reset, "initial_mode"_a)
      .def("add_switch", &ct::PhaseSequence::AddSwitch, "time"_a, "mode"_a)
      .def("mode_at", &ct::PhaseSequence::ModeAt, "t"_a)
      .def_prop_ro("switches", &ct::PhaseSequence::switches);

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
      .def_static("from_lti", &ct::DiscreteDynamics::FromLTI, "A_d"_a, "B_d"_a,
                  "Construct discrete linear time-invariant dynamics.")
      .def_static("from_continuous_lti",
                  &ct::DiscreteDynamics::FromContinuousLTI, "A_c"_a, "B_c"_a,
                  "dt"_a,
                  "Construct exact ZOH discretization of continuous LTI "
                  "dynamics.")
      .def_static("from_second_order", &ct::DiscreteDynamics::FromSecondOrder,
                  "nq"_a, "wn"_a, "zeta"_a, "dt"_a, "nu"_a = -1,
                  "Construct exact ZOH damped multi-DOF second-order LTI "
                  "system.")
      .def_static(
          "from_switched",
          [](int nx, int nu, nb::list py_modes,
             const ct::PhaseSequence& schedule) {
            std::vector<ct::DiscreteDynamics> modes;
            modes.reserve(nb::len(py_modes));
            for (nb::handle item : py_modes) {
              modes.push_back(nb::cast<const ct::DiscreteDynamics&>(item));
            }
            nb::object out = nb::cast(ct::DiscreteDynamics::FromSwitched(
                nx, nu, std::move(modes), schedule));
            for (nb::handle item : py_modes) {
              InheritKeepalive(out, item);
            }
            return nb::typed<nb::object, ct::DiscreteDynamics>(out);
          },
          "nx"_a, "nu"_a, "modes"_a, "schedule"_a,
          "Construct switched discrete dynamics dispatching across modes by "
          "PhaseSequence.")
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
          "step_with_observer",
          [](const ct::RK4Integrator& self, double t, double dt,
             const ct::Vector& x, const ct::Vector& u, int substeps,
             nb::callable observer) {
            ct::Vector xn(self.nx());
            ct::StepObserverFn obs_cpp =
                [observer](double ts, const ct::ConstVectorRef& xs) {
                  nb::gil_scoped_acquire gil;
                  return EvalPyBool(observer(ts, ct::Vector(xs)));
                };
            bool ok = self.StepWithObserver(t, dt, x, u, xn, substeps, obs_cpp);
            return std::make_pair(xn, ok);
          },
          "t"_a, "dt"_a, "x"_a, "u"_a, "substeps"_a, "observer"_a,
          "Integrate with observer(t, x) -> bool stopping hook.")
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
          "step_with_observer",
          [](const ct::SemiImplicitEulerIntegrator& self, double t, double dt,
             const ct::Vector& x, const ct::Vector& u, int substeps,
             nb::callable observer) {
            ct::Vector xn(self.nx());
            ct::StepObserverFn obs_cpp =
                [observer](double ts, const ct::ConstVectorRef& xs) {
                  nb::gil_scoped_acquire gil;
                  return EvalPyBool(observer(ts, ct::Vector(xs)));
                };
            bool ok = self.StepWithObserver(t, dt, x, u, xn, substeps, obs_cpp);
            return std::make_pair(xn, ok);
          },
          "t"_a, "dt"_a, "x"_a, "u"_a, "substeps"_a, "observer"_a)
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
      .def_prop_ro("options", &ct::ImplicitEulerIntegrator::options,
                   nb::rv_policy::copy)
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
          "step_with_observer",
          [](const ct::ImplicitEulerIntegrator& self, double t, double dt,
             const ct::Vector& x, const ct::Vector& u, int substeps,
             nb::callable observer) {
            ct::Vector xn(self.nx());
            ct::StepObserverFn obs_cpp =
                [observer](double ts, const ct::ConstVectorRef& xs) {
                  nb::gil_scoped_acquire gil;
                  return EvalPyBool(observer(ts, ct::Vector(xs)));
                };
            bool ok = self.StepWithObserver(t, dt, x, u, xn, substeps, obs_cpp);
            return std::make_pair(xn, ok);
          },
          "t"_a, "dt"_a, "x"_a, "u"_a, "substeps"_a, "observer"_a)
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

  nb::class_<ct::FHDTLQR::Result>(
      m, "FHDTLQRResult",
      "Result of finite-horizon continuous-time Differential Riccati LQR.")
      .def_ro("converged", &ct::FHDTLQR::Result::converged)
      .def_ro("time", &ct::FHDTLQR::Result::time)
      .def_ro("P", &ct::FHDTLQR::Result::P)
      .def_ro("K", &ct::FHDTLQR::Result::K)
      .def_ro("policy", &ct::FHDTLQR::Result::policy);

  nb::class_<ct::FHDTLQR>(
      m, "FHDTLQR",
      "Finite-horizon continuous-time Differential Riccati LQR solver.")
      .def(nb::init<>())
      .def(nb::init<int, int>(), "nx"_a, "nu"_a)
      .def("resize", &ct::FHDTLQR::Resize, "nx"_a, "nu"_a)
      .def_prop_ro("nx", &ct::FHDTLQR::nx)
      .def_prop_ro("nu", &ct::FHDTLQR::nu)
      .def(
          "solve",
          [](const ct::FHDTLQR& self, const ct::Matrix& A, const ct::Matrix& B,
             const ct::Matrix& Q, const ct::Matrix& R, const ct::Matrix& Qf,
             double t0, double tf, int num_steps, const ct::Matrix& N) {
            return self.Solve(A, B, Q, R, Qf, t0, tf, num_steps, N);
          },
          "A"_a, "B"_a, "Q"_a, "R"_a, "Qf"_a, "t0"_a, "tf"_a, "num_steps"_a,
          "N"_a = ct::Matrix{})
      .def(
          "solve_tv",
          [](const ct::FHDTLQR& self, int nx, int nu, nb::callable model_fn,
             const ct::Matrix& Qf, double t0, double tf, int num_steps) {
            ct::FHDTLQR::TimeVaryingModelFn cb =
                [nx, nu, model_fn](double t, ct::MatrixRef A, ct::MatrixRef B,
                                   ct::MatrixRef Q, ct::MatrixRef R,
                                   ct::MatrixRef N) {
                  nb::gil_scoped_acquire gil;
                  auto res =
                      nb::cast<std::tuple<ct::Matrix, ct::Matrix, ct::Matrix,
                                          ct::Matrix, ct::Matrix>>(model_fn(t));
                  ct::detail::CheckShape(std::get<0>(res), nx, nx, "A(t)");
                  ct::detail::CheckShape(std::get<1>(res), nx, nu, "B(t)");
                  ct::detail::CheckShape(std::get<2>(res), nx, nx, "Q(t)");
                  ct::detail::CheckShape(std::get<3>(res), nu, nu, "R(t)");
                  ct::detail::CheckShape(std::get<4>(res), nx, nu, "N(t)");
                  A = std::get<0>(res);
                  B = std::get<1>(res);
                  Q = std::get<2>(res);
                  R = std::get<3>(res);
                  N = std::get<4>(res);
                };
            return self.Solve(nx, nu, cb, Qf, t0, tf, num_steps);
          },
          "nx"_a, "nu"_a, "model_fn"_a, "Qf"_a, "t0"_a, "tf"_a, "num_steps"_a);

  nb::class_<ct::LQOCProblem::Solution>(
      m, "LQOCSolution",
      "Solution trajectories and feedback gains from LQOCSolver.")
      .def(nb::init<>())
      .def_ro("dx", &ct::LQOCProblem::Solution::dx)
      .def_ro("du", &ct::LQOCProblem::Solution::du)
      .def_ro("L", &ct::LQOCProblem::Solution::L)
      .def_ro("lv", &ct::LQOCProblem::Solution::lv)
      .def_ro("lam", &ct::LQOCProblem::Solution::lam)
      .def_ro("cost", &ct::LQOCProblem::Solution::cost);

  nb::class_<ct::LQOCProblem>(m, "LQOCProblem",
                              "Stage-wise linear-quadratic optimal control "
                              "problem matrices and bounds.")
      .def(nb::init<>())
      .def("resize", &ct::LQOCProblem::Resize, "nx"_a, "nu"_a, "horizon"_a,
           "max_ng"_a = 0)
      .def("clear_constraints", &ct::LQOCProblem::ClearConstraints)
      .def_ro("nx", &ct::LQOCProblem::nx)
      .def_ro("nu", &ct::LQOCProblem::nu)
      .def_ro("horizon", &ct::LQOCProblem::horizon)
      .def_ro("ng", &ct::LQOCProblem::ng)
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
      .def_rw("dx_ub", &ct::LQOCProblem::dx_ub)
      .def_rw("has_general_constraints",
              &ct::LQOCProblem::has_general_constraints)
      .def_rw("C", &ct::LQOCProblem::C)
      .def_rw("D", &ct::LQOCProblem::D)
      .def_rw("d_lb", &ct::LQOCProblem::d_lb)
      .def_rw("d_ub", &ct::LQOCProblem::d_ub)
      .def(
          "set_Q",
          [](ct::LQOCProblem& p, int k, const ct::Matrix& M) {
            p.Q.at(static_cast<std::size_t>(k)) = M;
          },
          "k"_a, "M"_a)
      .def(
          "set_R",
          [](ct::LQOCProblem& p, int k, const ct::Matrix& M) {
            p.R.at(static_cast<std::size_t>(k)) = M;
          },
          "k"_a, "M"_a)
      .def(
          "set_P",
          [](ct::LQOCProblem& p, int k, const ct::Matrix& M) {
            p.P.at(static_cast<std::size_t>(k)) = M;
          },
          "k"_a, "M"_a)
      .def(
          "set_q",
          [](ct::LQOCProblem& p, int k, const ct::Vector& v) {
            p.q.at(static_cast<std::size_t>(k)) = v;
          },
          "k"_a, "v"_a)
      .def(
          "set_r",
          [](ct::LQOCProblem& p, int k, const ct::Vector& v) {
            p.r.at(static_cast<std::size_t>(k)) = v;
          },
          "k"_a, "v"_a)
      .def(
          "set_A",
          [](ct::LQOCProblem& p, int k, const ct::Matrix& M) {
            p.A.at(static_cast<std::size_t>(k)) = M;
          },
          "k"_a, "M"_a)
      .def(
          "set_B",
          [](ct::LQOCProblem& p, int k, const ct::Matrix& M) {
            p.B.at(static_cast<std::size_t>(k)) = M;
          },
          "k"_a, "M"_a)
      .def(
          "set_b",
          [](ct::LQOCProblem& p, int k, const ct::Vector& v) {
            p.b.at(static_cast<std::size_t>(k)) = v;
          },
          "k"_a, "v"_a)
      .def(
          "set_du_bounds",
          [](ct::LQOCProblem& p, int k, const ct::Vector& lb,
             const ct::Vector& ub) {
            p.has_u_bounds = true;
            p.du_lb.at(static_cast<std::size_t>(k)) = lb;
            p.du_ub.at(static_cast<std::size_t>(k)) = ub;
          },
          "k"_a, "lb"_a, "ub"_a)
      .def(
          "set_dx_bounds",
          [](ct::LQOCProblem& p, int k, const ct::Vector& lb,
             const ct::Vector& ub) {
            p.has_x_bounds = true;
            p.dx_lb.at(static_cast<std::size_t>(k)) = lb;
            p.dx_ub.at(static_cast<std::size_t>(k)) = ub;
          },
          "k"_a, "lb"_a, "ub"_a)
      .def(
          "set_general_constraint",
          [](ct::LQOCProblem& p, int k, const ct::Matrix& C,
             const ct::Matrix& D, const ct::Vector& lb, const ct::Vector& ub) {
            p.has_general_constraints = true;
            p.C.at(static_cast<std::size_t>(k)) = C;
            p.D.at(static_cast<std::size_t>(k)) = D;
            p.d_lb.at(static_cast<std::size_t>(k)) = lb;
            p.d_ub.at(static_cast<std::size_t>(k)) = ub;
          },
          "k"_a, "C"_a, "D"_a, "lb"_a, "ub"_a);

  nb::enum_<ct::LQOCSolver::Backend>(
      m, "LQOCBackend", "QP backend used by LQOCSolver, ILQR, and GNMS.")
      .value("Auto", ct::LQOCSolver::Backend::kAuto)
      .value("Riccati", ct::LQOCSolver::Backend::kRiccati)
      .value("BoxRiccati", ct::LQOCSolver::Backend::kBoxRiccati)
      .value("HPIPM", ct::LQOCSolver::Backend::kHpipm);

  nb::class_<ct::LQOCSolver::Options>(m, "LQOCOptions",
                                      "Configuration options for LQOCSolver.")
      .def(nb::init<>())
      .def_rw("backend", &ct::LQOCSolver::Options::backend)
      .def_rw("regularization", &ct::LQOCSolver::Options::regularization)
      .def_rw("lm_regularization_step",
              &ct::LQOCSolver::Options::lm_regularization_step)
      .def_rw("max_iterations", &ct::LQOCSolver::Options::max_iterations)
      .def_rw("tolerance", &ct::LQOCSolver::Options::tolerance)
      .def_rw("inf_bound_threshold",
              &ct::LQOCSolver::Options::inf_bound_threshold)
      .def_rw("freeze_allocations",
              &ct::LQOCSolver::Options::freeze_allocations)
      .def_rw("warm_start", &ct::LQOCSolver::Options::warm_start)
      .def_rw("soft_x_bounds", &ct::LQOCSolver::Options::soft_x_bounds)
      .def_rw("x_slack_l1", &ct::LQOCSolver::Options::x_slack_l1)
      .def_rw("x_slack_l2", &ct::LQOCSolver::Options::x_slack_l2)
      .def_rw("fixed_budget", &ct::LQOCSolver::Options::fixed_budget);

  nb::class_<ct::LQOCSolver>(
      m, "LQOCSolver",
      "Fast stage-wise LQ optimal control solver (Riccati and optional HPIPM).")
      .def(nb::init<>())
      .def("resize", &ct::LQOCSolver::Resize, "nx"_a, "nu"_a, "horizon"_a,
           "max_ng"_a = 0)
      .def("set_options", &ct::LQOCSolver::SetOptions, "options"_a)
      .def_static("has_hpipm_support", &ct::LQOCSolver::HasHpipmSupport)
      .def("reset_warm_start", &ct::LQOCSolver::ResetWarmStart)
      .def("shift_warm_start", &ct::LQOCSolver::ShiftWarmStart, "shift_steps"_a)
      .def("last_hpipm_iters", &ct::LQOCSolver::last_hpipm_iters)
      .def("last_hpipm_status", &ct::LQOCSolver::last_hpipm_status)
      .def(
          "solve",
          [](ct::LQOCSolver& self, const ct::LQOCProblem& prob) {
            ct::LQOCProblem::Solution sol;
            bool ok = self.Solve(prob, sol);
            return std::make_pair(ok, sol);
          },
          "prob"_a, "Solve prob and return (converged, LQOCSolution).");

  nb::class_<ct::ODE45Integrator::Options>(
      m, "ODE45Options",
      "Adaptive tolerance and step-size options for ODE45Integrator.")
      .def(nb::init<>())
      .def_rw("abs_tol", &ct::ODE45Integrator::Options::abs_tol)
      .def_rw("rel_tol", &ct::ODE45Integrator::Options::rel_tol)
      .def_rw("dt_init", &ct::ODE45Integrator::Options::dt_init)
      .def_rw("min_dt", &ct::ODE45Integrator::Options::min_dt)
      .def_rw("max_steps", &ct::ODE45Integrator::Options::max_steps);

  nb::class_<ct::ODE45Integrator>(
      m, "ODE45Integrator", nb::dynamic_attr(),
      "Adaptive 5(4) Dormand-Prince ODE integrator with observer hook.")
      .def_static(
          "from_continuous",
          [](int nx, int nu, nb::callable ode_fn, nb::object jacobian_fn) {
            nb::object out = nb::cast(ct::ODE45Integrator(
                nx, nu,
                [](double, const ct::ConstVectorRef&, const ct::ConstVectorRef&,
                   ct::VectorRef) {}));
            auto slot = AttachPyCallable(out, nb::object(ode_fn));
            ct::LinearizeFn jac_cpp;
            if (!jacobian_fn.is_none()) {
              auto jac_slot = AttachPyCallable(out, jacobian_fn);
              jac_cpp = WrapLinearizeSlot(nx, nu, std::move(jac_slot));
            }
            nb::cast<ct::ODE45Integrator&>(out).Configure(
                nx, nu, WrapOdeSlot(nx, std::move(slot)), std::move(jac_cpp));
            return out;
          },
          "nx"_a, "nu"_a, "ode_fn"_a, "jacobian_fn"_a = nb::none())
      .def_static("from_c_library", &ct::ODE45Integrator::FromCLibrary, "nx"_a,
                  "nu"_a, "library_path"_a, "ode_symbol"_a = "ct_ode",
                  "lin_symbol"_a = "")
      .def("set_options", &ct::ODE45Integrator::SetOptions, "opts"_a)
      .def_prop_ro("options", &ct::ODE45Integrator::options,
                   nb::rv_policy::copy)
      .def_prop_ro("nx", &ct::ODE45Integrator::nx)
      .def_prop_ro("nu", &ct::ODE45Integrator::nu)
      .def_prop_ro("has_analytic_jacobian",
                   &ct::ODE45Integrator::has_analytic_jacobian)
      .def(
          "integrate",
          [](const ct::ODE45Integrator& self, double t0, double t1,
             const ct::Vector& x, const ct::Vector& u, nb::object observer) {
            ct::Vector x_out(self.nx());
            ct::StepObserverFn obs_cpp;
            if (!observer.is_none()) {
              nb::callable obs_cb = nb::cast<nb::callable>(observer);
              obs_cpp = [obs_cb](double ts, const ct::ConstVectorRef& xs) {
                nb::gil_scoped_acquire gil;
                return EvalPyBool(obs_cb(ts, ct::Vector(xs)));
              };
            }
            bool ok = false;
            {
              nb::gil_scoped_release release;
              ok = self.Integrate(t0, t1, x, u, x_out, obs_cpp);
            }
            return std::make_pair(x_out, ok);
          },
          "t0"_a, "t1"_a, "x"_a, "u"_a, "observer"_a = nb::none(),
          "Adaptively integrate over [t0, t1] with optional observer(t, x) -> "
          "bool; returns (x_out, completed).")
      .def(
          "step",
          [](const ct::ODE45Integrator& self, double t, double dt,
             const ct::Vector& x, const ct::Vector& u) {
            ct::Vector xn(self.nx());
            self.Step(t, dt, x, u, xn);
            return xn;
          },
          "t"_a, "dt"_a, "x"_a, "u"_a)
      .def(
          "as_discrete_dynamics",
          [](nb::handle_t<ct::ODE45Integrator> self, double dt, double fd_eps,
             ct::FiniteDiffLinearizer::Scheme fd_scheme) {
            nb::object out = nb::cast(
                nb::cast<const ct::ODE45Integrator&>(self).AsDiscreteDynamics(
                    dt, fd_eps, fd_scheme));
            InheritKeepalive(out, self);
            return nb::typed<nb::object, ct::DiscreteDynamics>(out);
          },
          "dt"_a, "fd_eps"_a = 1e-6,
          "fd_scheme"_a = ct::FiniteDiffLinearizer::Scheme::kForward);

  nb::class_<ct::TimeActivation>(
      m, "TimeActivation", nb::dynamic_attr(),
      "Scalar time-modulation schedule w(t) for time-varying costs.")
      .def_static("constant", &ct::TimeActivation::Constant, "weight"_a = 1.0)
      .def_static("single", &ct::TimeActivation::Single, "t_start"_a, "t_end"_a,
                  "weight"_a = 1.0)
      .def_static("barrier", &ct::TimeActivation::Barrier, "t_start"_a,
                  "t_end"_a, "steepness"_a = 50.0, "weight"_a = 1.0)
      .def_static("linear", &ct::TimeActivation::Linear, "t_start"_a, "t_end"_a,
                  "v_start"_a = 0.0, "v_end"_a = 1.0, "clamp"_a = true)
      .def_static("periodic", &ct::TimeActivation::Periodic, "period"_a,
                  "duty"_a = 0.5, "phase"_a = 0.0, "active_weight"_a = 1.0,
                  "inactive_weight"_a = 0.0)
      .def_static(
          "rbf_gauss",
          [](std::vector<double> centers, double width, double amplitude,
             std::vector<double> weights) {
            return ct::TimeActivation::RBFGauss(std::move(centers), width,
                                                amplitude, std::move(weights));
          },
          "centers"_a, "width"_a, "amplitude"_a = 1.0,
          "weights"_a = std::vector<double>{})
      .def_static(
          "custom",
          [](nb::callable fn) {
            nb::object out = nb::cast(ct::TimeActivation::Constant());
            auto slot = AttachPyCallable(out, nb::object(fn));
            nb::cast<ct::TimeActivation&>(out) =
                ct::TimeActivation::Custom([slot = std::move(slot)](double t) {
                  nb::gil_scoped_acquire gil;
                  return nb::cast<double>(
                      BorrowCallable(slot, "activation_fn")(t));
                });
            return out;
          },
          "fn"_a)
      .def("eval", &ct::TimeActivation::Eval, "t"_a);

  nb::class_<ct::CostTerm>(
      m, "CostTerm", nb::dynamic_attr(),
      "Composable cost term with analytic quadraticization.")
      .def_static(
          "quadratic",
          [](const ct::Matrix& Q, const ct::Matrix& R, const ct::Vector& x_ref,
             const ct::Vector& u_ref, const ct::Matrix& P,
             const ct::Matrix& Qf) {
            return ct::CostTerm::Quadratic(Q, R, x_ref, u_ref, P, Qf);
          },
          "Q"_a, "R"_a, "x_ref"_a = ct::Vector{}, "u_ref"_a = ct::Vector{},
          "P"_a = ct::Matrix{}, "Qf"_a = ct::Matrix{})
      .def_static(
          "quadratic_time_varying",
          [](const ct::Matrix& Q, const ct::Matrix& R, nb::callable ref_fn,
             const ct::Matrix& Qf, const ct::Matrix& P) {
            const int nx = static_cast<int>(Q.rows());
            const int nu = static_cast<int>(R.rows());
            nb::object out = nb::cast(ct::CostTerm{});
            auto slot = AttachPyCallable(out, nb::object(ref_fn));
            ct::CostTerm::TimeRefFn cpp_ref = [nx, nu, slot = std::move(slot)](
                                                  double t, ct::VectorRef xr,
                                                  ct::VectorRef ur) {
              nb::gil_scoped_acquire gil;
              nb::object res = BorrowCallable(slot, "ref_fn")(t);
              auto [x_o, u_o] =
                  nb::cast<std::pair<ct::Vector, ct::Vector>>(res);
              ct::detail::CheckSize(x_o, nx, "ref_fn x_ref");
              ct::detail::CheckSize(u_o, nu, "ref_fn u_ref");
              xr = x_o;
              ur = u_o;
            };
            nb::cast<ct::CostTerm&>(out) = ct::CostTerm::QuadraticTimeVarying(
                Q, R, std::move(cpp_ref), Qf, P);
            return out;
          },
          "Q"_a, "R"_a, "ref_fn"_a, "Qf"_a = ct::Matrix{}, "P"_a = ct::Matrix{})
      .def_static(
          "smooth_abs",
          [](const ct::Vector& weights_x, const ct::Vector& weights_u,
             const ct::Vector& x_ref, const ct::Vector& u_ref, double alpha) {
            return ct::CostTerm::SmoothAbs(weights_x, weights_u, x_ref, u_ref,
                                           alpha);
          },
          "weights_x"_a, "weights_u"_a = ct::Vector{}, "x_ref"_a = ct::Vector{},
          "u_ref"_a = ct::Vector{}, "alpha"_a = 1e-2)
      .def_static(
          "state_barrier",
          [](const ct::Vector& lb, const ct::Vector& ub, double weight,
             double margin, double softness) {
            return ct::CostTerm::StateBarrier(lb, ub, weight, margin, softness);
          },
          "lb"_a, "ub"_a, "weight"_a = 1.0, "margin"_a = 0.05,
          "softness"_a = 0.02)
      .def_static(
          "control_barrier",
          [](const ct::Vector& lb, const ct::Vector& ub, double weight,
             double margin, double softness) {
            return ct::CostTerm::ControlBarrier(lb, ub, weight, margin,
                                                softness);
          },
          "lb"_a, "ub"_a, "weight"_a = 1.0, "margin"_a = 0.05,
          "softness"_a = 0.02)
      .def_static(
          "mixed",
          [](const ct::Matrix& M_xu, const ct::Vector& x_ref,
             const ct::Vector& u_ref) {
            return ct::CostTerm::Mixed(M_xu, x_ref, u_ref);
          },
          "M_xu"_a, "x_ref"_a = ct::Vector{}, "u_ref"_a = ct::Vector{})
      .def_static(
          "linear",
          [](const ct::Vector& c_x, const ct::Vector& c_u) {
            return ct::CostTerm::Linear(c_x, c_u);
          },
          "c_x"_a, "c_u"_a = ct::Vector{})
      .def_static(
          "task_space_position",
          [](int nx, int nu, nb::callable pos_fn, const ct::Matrix& Q_pos,
             const ct::Vector& p_ref, const ct::Matrix& Qf_pos) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto cpp_pos = WrapPyTaskPosFn(nx, out, nb::object(pos_fn));
            nb::cast<ct::CostTerm&>(out) = ct::CostTerm::TaskSpacePosition(
                nx, nu, std::move(cpp_pos), Q_pos, p_ref, Qf_pos);
            return out;
          },
          "nx"_a, "nu"_a, "pos_fn"_a, "Q_pos"_a, "p_ref"_a = ct::Vector{},
          "Qf_pos"_a = ct::Matrix{})
      .def_static(
          "task_space_position_time_varying",
          [](int nx, int nu, nb::callable pos_fn, const ct::Matrix& Q_pos,
             nb::callable ref_fn, const ct::Matrix& Qf_pos) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto cpp_pos = WrapPyTaskPosFn(nx, out, nb::object(pos_fn));
            auto ref_slot = AttachPyCallable(out, nb::object(ref_fn));
            ct::CostTerm::TaskPosRefFn cpp_ref =
                [ref_slot = std::move(ref_slot)](double t, ct::VectorRef pr) {
                  nb::gil_scoped_acquire gil;
                  auto p_o = nb::cast<ct::Vector>(
                      BorrowCallable(ref_slot, "ref_fn")(t));
                  ct::detail::CheckSize(p_o, 3, "ref_fn p_ref");
                  pr = p_o;
                };
            nb::cast<ct::CostTerm&>(out) =
                ct::CostTerm::TaskSpacePositionTimeVarying(
                    nx, nu, std::move(cpp_pos), Q_pos, std::move(cpp_ref),
                    Qf_pos);
            return out;
          },
          "nx"_a, "nu"_a, "pos_fn"_a, "Q_pos"_a, "ref_fn"_a,
          "Qf_pos"_a = ct::Matrix{})
      .def_static(
          "task_space_pose",
          [](int nx, int nu, nb::callable pose_fn, const ct::Matrix& Q_pos,
             const ct::Matrix& Q_rot, const ct::Vector& p_ref,
             const ct::Matrix& R_ref, const ct::Matrix& Qf_pos,
             const ct::Matrix& Qf_rot) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto cpp_pose = WrapPyTaskPoseFn(nx, out, nb::object(pose_fn));
            nb::cast<ct::CostTerm&>(out) = ct::CostTerm::TaskSpacePose(
                nx, nu, std::move(cpp_pose), Q_pos, Q_rot, p_ref, R_ref, Qf_pos,
                Qf_rot);
            return out;
          },
          "nx"_a, "nu"_a, "pose_fn"_a, "Q_pos"_a, "Q_rot"_a,
          "p_ref"_a = ct::Vector{}, "R_ref"_a = ct::Matrix{},
          "Qf_pos"_a = ct::Matrix{}, "Qf_rot"_a = ct::Matrix{})
      .def_static(
          "task_space_pose_time_varying",
          [](int nx, int nu, nb::callable pose_fn, const ct::Matrix& Q_pos,
             const ct::Matrix& Q_rot, nb::callable ref_fn,
             const ct::Matrix& Qf_pos, const ct::Matrix& Qf_rot) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto cpp_pose = WrapPyTaskPoseFn(nx, out, nb::object(pose_fn));
            auto ref_slot = AttachPyCallable(out, nb::object(ref_fn));
            ct::CostTerm::TaskPoseRefFn cpp_ref =
                [ref_slot = std::move(ref_slot)](double t, ct::VectorRef pr,
                                                 ct::MatrixRef Rr) {
                  nb::gil_scoped_acquire gil;
                  auto res = nb::cast<std::pair<ct::Vector, ct::Matrix>>(
                      BorrowCallable(ref_slot, "ref_fn")(t));
                  ct::detail::CheckSize(res.first, 3, "ref_fn p_ref");
                  ct::detail::CheckShape(res.second, 3, 3, "ref_fn R_ref");
                  pr = res.first;
                  Rr = res.second;
                };
            nb::cast<ct::CostTerm&>(out) =
                ct::CostTerm::TaskSpacePoseTimeVarying(
                    nx, nu, std::move(cpp_pose), Q_pos, Q_rot,
                    std::move(cpp_ref), Qf_pos, Qf_rot);
            return out;
          },
          "nx"_a, "nu"_a, "pose_fn"_a, "Q_pos"_a, "Q_rot"_a, "ref_fn"_a,
          "Qf_pos"_a = ct::Matrix{}, "Qf_rot"_a = ct::Matrix{})
      .def_static(
          "feedforward_control",
          [](int nx, int nu, const ct::Matrix& R, nb::callable u_ff_fn,
             bool use_state_jacobian) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto slot = AttachPyCallable(out, nb::object(u_ff_fn));
            ct::CostTerm::FeedforwardCtrlFn cpp_fn =
                [nx, nu, use_state_jacobian, slot = std::move(slot)](
                    double t, const ct::ConstVectorRef& x, ct::VectorRef u_ff,
                    ct::MatrixRef J_uff_x) {
                  nb::gil_scoped_acquire gil;
                  nb::object res =
                      BorrowCallable(slot, "u_ff_fn")(t, ct::Vector(x));
                  if (use_state_jacobian) {
                    auto [u_o, J_o] =
                        nb::cast<std::pair<ct::Vector, ct::Matrix>>(res);
                    ct::detail::CheckSize(u_o, nu, "u_ff_fn u_ff");
                    ct::detail::CheckShape(J_o, nu, nx, "u_ff_fn J_uff_x");
                    u_ff = u_o;
                    J_uff_x = J_o;
                  } else {
                    auto u_o = nb::cast<ct::Vector>(res);
                    ct::detail::CheckSize(u_o, nu, "u_ff_fn u_ff");
                    u_ff = u_o;
                  }
                };
            nb::cast<ct::CostTerm&>(out) = ct::CostTerm::FeedforwardControl(
                nx, nu, R, std::move(cpp_fn), use_state_jacobian);
            return out;
          },
          "nx"_a, "nu"_a, "R"_a, "u_ff_fn"_a, "use_state_jacobian"_a = true)
      .def_prop_ro("nx", &ct::CostTerm::nx)
      .def_prop_ro("nu", &ct::CostTerm::nu)
      .def(
          "evaluate_stage",
          [](const ct::CostTerm& self, double t, const ct::Vector& x,
             const ct::Vector& u) { return self.EvaluateStage(t, x, u); },
          "t"_a, "x"_a, "u"_a)
      .def(
          "evaluate_terminal",
          [](const ct::CostTerm& self, double t, const ct::Vector& x) {
            return self.EvaluateTerminal(t, x);
          },
          "t"_a, "x"_a);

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
      .def_static("composite", &ct::CostModel::Composite, "nx"_a, "nu"_a,
                  "Create an empty composite time-varying CostModel.")
      .def(
          "add_stage_term",
          [](nb::handle_t<ct::CostModel> self, nb::handle_t<ct::CostTerm> term,
             nb::object activation) {
            ct::TimeActivation act_cpp =
                activation.is_none()
                    ? ct::TimeActivation::Constant()
                    : nb::cast<const ct::TimeActivation&>(activation);
            nb::cast<ct::CostModel&>(self).AddStageTerm(
                nb::cast<const ct::CostTerm&>(term), act_cpp);
            InheritKeepalive(self, term, "term");
            if (!activation.is_none()) {
              InheritKeepalive(self, activation, "term");
            }
          },
          "term"_a, "activation"_a = nb::none())
      .def(
          "add_terminal_term",
          [](nb::handle_t<ct::CostModel> self, nb::handle_t<ct::CostTerm> term,
             nb::object activation) {
            ct::TimeActivation act_cpp =
                activation.is_none()
                    ? ct::TimeActivation::Constant()
                    : nb::cast<const ct::TimeActivation&>(activation);
            nb::cast<ct::CostModel&>(self).AddTerminalTerm(
                nb::cast<const ct::CostTerm&>(term), act_cpp);
            InheritKeepalive(self, term, "term");
            if (!activation.is_none()) {
              InheritKeepalive(self, activation, "term");
            }
          },
          "term"_a, "activation"_a = nb::none())
      .def("clear_terms",
           [](nb::handle_t<ct::CostModel> self) {
             nb::cast<ct::CostModel&>(self).ClearTerms();
             ClearKeepaliveTag(self, "term");
           })
      .def_prop_ro("num_stage_terms", &ct::CostModel::num_stage_terms)
      .def_prop_ro("num_terminal_terms", &ct::CostModel::num_terminal_terms)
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

  nb::enum_<ct::GlobalizationMode>(
      m, "GlobalizationMode",
      "Line-search globalization strategy used by GNMS and ILQR.")
      .value("FUNNEL", ct::GlobalizationMode::kFunnel)
      .value("L1_MERIT", ct::GlobalizationMode::kL1Merit)
      .value("NONE", ct::GlobalizationMode::kNone);
  m.attr("GNMSGlobalizationMode") = m.attr("GlobalizationMode");

  nb::class_<ct::SolverOptions>(
      m, "SolverOptions",
      "Unified configuration options shared by ILQR, GNMS, MPC, and GnmsMPC.")
      .def(nb::init<>())
      .def_static("offline", &ct::SolverOptions::Offline,
                  "Preset configured for offline trajectory optimization.")
      .def_static("mpc", &ct::SolverOptions::Mpc,
                  "Preset configured for strict Real-Time Iteration (RTI) MPC.")
      .def_static("mpc_rti", &ct::SolverOptions::Mpc,
                  "Alias for mpc() Real-Time Iteration (RTI) MPC preset.")
      .def_static("mpc_globalized", &ct::SolverOptions::MpcGlobalized,
                  "Derived MPC preset enabling multi-iteration funnel "
                  "globalization.")
      .def_static("mpc_box", &ct::SolverOptions::MpcBox,
                  "Derived MPC preset using sub-ms Box-Riccati input bounds.")
      .def("with_max_iterations", &ct::SolverOptions::WithMaxIterations,
           "iterations"_a)
      .def("with_num_threads", &ct::SolverOptions::WithNumThreads, "threads"_a)
      .def("with_globalization", &ct::SolverOptions::WithGlobalization,
           "mode"_a)
      .def("with_qp_backend", &ct::SolverOptions::WithQpBackend, "backend"_a)
      .def("with_qp_budget", &ct::SolverOptions::WithQpBudget, "fixed"_a,
           "max_iter"_a = 25, "tolerance"_a = 1e-3)
      .def("with_soft_state_bounds", &ct::SolverOptions::WithSoftStateBounds,
           "enabled"_a, "l1"_a = 500.0, "l2"_a = 100.0)
      .def("validate", &ct::SolverOptions::Validate)
      .def("to_lqoc_options", &ct::SolverOptions::ToLqocOptions,
           "regularization"_a = 0.0)
      .def_rw("max_iterations", &ct::SolverOptions::max_iterations)
      .def_rw("num_threads", &ct::SolverOptions::num_threads)
      .def_rw("cost_tolerance", &ct::SolverOptions::cost_tolerance)
      .def_rw("step_tolerance", &ct::SolverOptions::step_tolerance)
      .def_rw("defect_tolerance", &ct::SolverOptions::defect_tolerance)
      .def_rw("constraint_tolerance", &ct::SolverOptions::constraint_tolerance)
      .def_rw("globalization", &ct::SolverOptions::globalization)
      .def_rw("line_search_min_alpha",
              &ct::SolverOptions::line_search_min_alpha)
      .def_rw("line_search_decay", &ct::SolverOptions::line_search_decay)
      .def_rw("line_search_max_evals",
              &ct::SolverOptions::line_search_max_evals)
      .def_rw("max_soc_steps", &ct::SolverOptions::max_soc_steps)
      .def_rw("armijo_eta", &ct::SolverOptions::armijo_eta)
      .def_rw("funnel_theta_max_init",
              &ct::SolverOptions::funnel_theta_max_init)
      .def_rw("funnel_decay", &ct::SolverOptions::funnel_decay)
      .def_rw("dx_trust_radius", &ct::SolverOptions::dx_trust_radius)
      .def_rw("merit_penalty_init", &ct::SolverOptions::merit_penalty_init)
      .def_rw("lm_init", &ct::SolverOptions::lm_init)
      .def_rw("lm_factor", &ct::SolverOptions::lm_factor)
      .def_rw("lm_max", &ct::SolverOptions::lm_max)
      .def_rw("al_rho_init", &ct::SolverOptions::al_rho_init)
      .def_rw("al_rho_factor", &ct::SolverOptions::al_rho_factor)
      .def_rw("al_rho_max", &ct::SolverOptions::al_rho_max)
      .def_rw("al_max_iterations", &ct::SolverOptions::al_max_iterations)
      .def_rw("qp_backend", &ct::SolverOptions::qp_backend)
      .def_rw("qp_max_iterations", &ct::SolverOptions::qp_max_iterations)
      .def_rw("qp_tolerance", &ct::SolverOptions::qp_tolerance)
      .def_rw("qp_warm_start", &ct::SolverOptions::qp_warm_start)
      .def_rw("qp_fixed_budget", &ct::SolverOptions::qp_fixed_budget)
      .def_rw("soft_x_bounds", &ct::SolverOptions::soft_x_bounds)
      .def_rw("x_slack_l1", &ct::SolverOptions::x_slack_l1)
      .def_rw("x_slack_l2", &ct::SolverOptions::x_slack_l2);
  m.attr("ILQROptions") = m.attr("SolverOptions");
  m.attr("GNMSOptions") = m.attr("SolverOptions");

  nb::class_<ct::ILQR::Result>(
      m, "ILQRResult", "Convergence telemetry returned by ILQR and MPC.")
      .def_ro("converged", &ct::ILQR::Result::converged)
      .def_ro("iterations", &ct::ILQR::Result::iterations)
      .def_ro("initial_cost", &ct::ILQR::Result::initial_cost)
      .def_ro("final_cost", &ct::ILQR::Result::final_cost)
      .def_ro("final_step_norm", &ct::ILQR::Result::final_step_norm)
      .def_ro("max_constraint_violation",
              &ct::ILQR::Result::max_constraint_violation);

  nb::class_<ct::ILQR>(m, "ILQR", nb::dynamic_attr(),
                       "Iterative Linear-Quadratic Regulator with Riccati, "
                       "BoxRiccati, or HPIPM constraints.")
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
      .def_prop_ro("options", &ct::ILQR::options, nb::rv_policy::copy)
      .def_prop_ro("nx", &ct::ILQR::nx)
      .def_prop_ro("nu", &ct::ILQR::nu)
      .def_prop_ro("horizon", &ct::ILQR::horizon)
      .def_prop_ro("dt", &ct::ILQR::dt)
      .def_prop_ro("cost_model",
                   &GetRefWithSharedKeepalive<ct::ILQR, ct::CostModel,
                                              &ct::ILQR::cost_model>,
                   "Mutable reference to the internal CostModel for updating "
                   "references between solves.")
      .def(
          "set_input_bounds",
          [](ct::ILQR& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.SetInputBounds(lb, ub);
          },
          "lb"_a, "ub"_a,
          "Set box constraints lb <= u <= ub (uses BoxRiccati or HPIPM).")
      .def(
          "set_state_bounds",
          [](ct::ILQR& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.SetStateBounds(lb, ub);
          },
          "lb"_a, "ub"_a, "Set box constraints lb <= x <= ub (uses HPIPM).")
      .def("clear_bounds", &ct::ILQR::ClearBounds)
      .def("add_path_constraint", &BindNonlinearConstraints<ct::ILQR>, "ng"_a,
           "eval_fn"_a, "lb"_a, "ub"_a, "jac_fn"_a = nb::none(),
           "fd_eps"_a = 1e-6)
      .def("add_terminal_constraint", &BindTerminalConstraints<ct::ILQR>,
           "ng"_a, "eval_fn"_a, "lb"_a, "ub"_a, "jac_fn"_a = nb::none(),
           "fd_eps"_a = 1e-6)
      .def("clear_constraints",
           [](nb::handle_t<ct::ILQR> self) {
             nb::cast<ct::ILQR&>(self).ClearConstraints();
             ClearKeepaliveTag(self, "constraint");
           })
      .def_prop_ro("num_path_constraints", &ct::ILQR::num_path_constraints)
      .def_prop_ro("num_terminal_constraints",
                   &ct::ILQR::num_terminal_constraints)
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
            ct::ILQR::Result res;
            {
              nb::gil_scoped_release release;
              res = self.Solve(x0, policy, t0);
            }
            return std::make_pair(res, policy);
          },
          "x0"_a, "t0"_a = 0.0,
          "Solve finite-horizon trajectory optimization from x0 starting at "
          "t0.")
      .def_prop_ro("x_trajectory", &ct::ILQR::x_trajectory)
      .def_prop_ro("u_trajectory", &ct::ILQR::u_trajectory)
      .def_prop_ro("feedback_gains", &ct::ILQR::feedback_gains);

  nb::class_<ct::GNMS::Result>(m, "GNMSResult",
                               "Convergence telemetry returned by GNMS.")
      .def_ro("converged", &ct::GNMS::Result::converged)
      .def_ro("iterations", &ct::GNMS::Result::iterations)
      .def_ro("initial_cost", &ct::GNMS::Result::initial_cost)
      .def_ro("final_cost", &ct::GNMS::Result::final_cost)
      .def_ro("initial_defect_l1", &ct::GNMS::Result::initial_defect_l1)
      .def_ro("final_defect_l1", &ct::GNMS::Result::final_defect_l1)
      .def_ro("max_constraint_violation",
              &ct::GNMS::Result::max_constraint_violation)
      .def_ro("final_step_norm", &ct::GNMS::Result::final_step_norm);

  nb::class_<ct::GNMS>(m, "GNMS", nb::dynamic_attr(),
                       "Multi-threaded Gauss-Newton Multiple Shooting solver.")
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt) {
             nb::object out = nb::cast(
                 ct::GNMS(nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                          nb::cast<const ct::CostModel&>(cost_h), horizon, dt));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a)
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt, const ct::GNMS::Options& opts) {
             nb::object out = nb::cast(ct::GNMS(
                 nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                 nb::cast<const ct::CostModel&>(cost_h), horizon, dt, opts));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a, "options"_a)
      .def("set_options", &ct::GNMS::SetOptions, "options"_a)
      .def_prop_ro("options", &ct::GNMS::options, nb::rv_policy::copy)
      .def_prop_ro("nx", &ct::GNMS::nx)
      .def_prop_ro("nu", &ct::GNMS::nu)
      .def_prop_ro("horizon", &ct::GNMS::horizon)
      .def_prop_ro("dt", &ct::GNMS::dt)
      .def_prop_ro("cost_model",
                   &GetRefWithSharedKeepalive<ct::GNMS, ct::CostModel,
                                              &ct::GNMS::cost_model>)
      .def(
          "set_input_bounds",
          [](ct::GNMS& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.SetInputBounds(lb, ub);
          },
          "lb"_a, "ub"_a)
      .def(
          "set_state_bounds",
          [](ct::GNMS& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.SetStateBounds(lb, ub);
          },
          "lb"_a, "ub"_a)
      .def("clear_bounds", &ct::GNMS::ClearBounds)
      .def("add_path_constraint", &BindNonlinearConstraints<ct::GNMS>, "ng"_a,
           "eval_fn"_a, "lb"_a, "ub"_a, "jac_fn"_a = nb::none(),
           "fd_eps"_a = 1e-6)
      .def("add_terminal_constraint", &BindTerminalConstraints<ct::GNMS>,
           "ng"_a, "eval_fn"_a, "lb"_a, "ub"_a, "jac_fn"_a = nb::none(),
           "fd_eps"_a = 1e-6)
      .def("clear_constraints",
           [](nb::handle_t<ct::GNMS> self) {
             nb::cast<ct::GNMS&>(self).ClearConstraints();
             ClearKeepaliveTag(self, "constraint");
           })
      .def("set_initial_guess", &ct::GNMS::SetInitialGuess, "x_init"_a,
           "u_init"_a)
      .def(
          "set_control_initial_guess",
          [](ct::GNMS& self, const ct::Vector& x0,
             const std::vector<ct::Vector>& u_init,
             double t0) { self.SetControlInitialGuess(x0, u_init, t0); },
          "x0"_a, "u_init"_a, "t0"_a = 0.0)
      .def("shift_warm_start", &ct::GNMS::ShiftWarmStart, "shift_steps"_a = 1)
      .def(
          "solve",
          [](ct::GNMS& self, const ct::Vector& x0, double t0) {
            ct::StateFeedbackPolicy policy;
            ct::GNMS::Result res;
            {
              nb::gil_scoped_release release;
              res = self.Solve(x0, policy, t0);
            }
            return std::make_pair(res, policy);
          },
          "x0"_a, "t0"_a = 0.0)
      .def_prop_ro("x_trajectory", &ct::GNMS::x_trajectory)
      .def_prop_ro("u_trajectory", &ct::GNMS::u_trajectory)
      .def_prop_ro("defects", &ct::GNMS::defects)
      .def_prop_ro("feedback_gains", &ct::GNMS::feedback_gains);

#ifdef CT_USE_IPOPT
  m.attr("HAS_IPOPT") = true;
#else
  m.attr("HAS_IPOPT") = false;
#endif

  nb::enum_<ct::DmsSolver::HessianMode>(
      m, "DmsHessianMode", "Hessian approximation mode for DmsSolver.")
      .value("ExactGaussNewton", ct::DmsSolver::HessianMode::kExactGaussNewton)
      .value("LBFGS", ct::DmsSolver::HessianMode::kLBFGS);

  nb::class_<ct::DmsSolver::Options>(
      m, "DmsOptions", "Configuration options for IPOPT-backed DmsSolver.")
      .def(nb::init<>())
      .def_rw("max_iterations", &ct::DmsSolver::Options::max_iterations)
      .def_rw("tol", &ct::DmsSolver::Options::tol)
      .def_rw("constr_viol_tol", &ct::DmsSolver::Options::constr_viol_tol)
      .def_rw("acceptable_tol", &ct::DmsSolver::Options::acceptable_tol)
      .def_rw("hessian_mode", &ct::DmsSolver::Options::hessian_mode)
      .def_rw("hessian_regularization",
              &ct::DmsSolver::Options::hessian_regularization)
      .def_rw("print_level", &ct::DmsSolver::Options::print_level);

  nb::class_<ct::DmsSolver::Result>(
      m, "DmsResult", "Convergence telemetry returned by DmsSolver.")
      .def_ro("converged", &ct::DmsSolver::Result::converged)
      .def_ro("status", &ct::DmsSolver::Result::status)
      .def_ro("iterations", &ct::DmsSolver::Result::iterations)
      .def_ro("initial_cost", &ct::DmsSolver::Result::initial_cost)
      .def_ro("final_cost", &ct::DmsSolver::Result::final_cost)
      .def_ro("max_defect_norm", &ct::DmsSolver::Result::max_defect_norm)
      .def_ro("max_constraint_violation",
              &ct::DmsSolver::Result::max_constraint_violation);

  nb::class_<ct::DmsSolver>(
      m, "DmsSolver", nb::dynamic_attr(),
      "Sparse IPOPT Direct Multiple Shooting solver with exact sparse "
      "Jacobians and stagewise Gauss-Newton Hessians.")
      .def_static("has_ipopt_support", &ct::DmsSolver::HasIpoptSupport)
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt) {
             nb::object out = nb::cast(ct::DmsSolver(
                 nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                 nb::cast<const ct::CostModel&>(cost_h), horizon, dt));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a)
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt, const ct::DmsSolver::Options& opts) {
             nb::object out = nb::cast(ct::DmsSolver(
                 nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                 nb::cast<const ct::CostModel&>(cost_h), horizon, dt, opts));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a, "options"_a)
      .def("set_options", &ct::DmsSolver::SetOptions, "options"_a)
      .def_prop_ro("options", &ct::DmsSolver::options, nb::rv_policy::copy)
      .def_prop_ro("nx", &ct::DmsSolver::nx)
      .def_prop_ro("nu", &ct::DmsSolver::nu)
      .def_prop_ro("horizon", &ct::DmsSolver::horizon)
      .def_prop_ro("dt", &ct::DmsSolver::dt)
      .def_prop_ro("cost_model",
                   &GetRefWithSharedKeepalive<ct::DmsSolver, ct::CostModel,
                                              &ct::DmsSolver::cost_model>)
      .def(
          "set_input_bounds",
          [](ct::DmsSolver& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.SetInputBounds(lb, ub);
          },
          "lb"_a, "ub"_a)
      .def(
          "set_state_bounds",
          [](ct::DmsSolver& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.SetStateBounds(lb, ub);
          },
          "lb"_a, "ub"_a)
      .def("clear_bounds", &ct::DmsSolver::ClearBounds)
      .def("add_path_constraint", &BindNonlinearConstraints<ct::DmsSolver>,
           "ng"_a, "eval_fn"_a, "lb"_a, "ub"_a, "jac_fn"_a = nb::none(),
           "fd_eps"_a = 1e-6)
      .def("add_terminal_constraint", &BindTerminalConstraints<ct::DmsSolver>,
           "ng"_a, "eval_fn"_a, "lb"_a, "ub"_a, "jac_fn"_a = nb::none(),
           "fd_eps"_a = 1e-6)
      .def("clear_constraints",
           [](nb::handle_t<ct::DmsSolver> self) {
             nb::cast<ct::DmsSolver&>(self).ClearConstraints();
             ClearKeepaliveTag(self, "constraint");
           })
      .def("set_initial_guess", &ct::DmsSolver::SetInitialGuess, "x_init"_a,
           "u_init"_a)
      .def(
          "set_control_initial_guess",
          [](ct::DmsSolver& self, const ct::Vector& x0,
             const std::vector<ct::Vector>& u_init,
             double t0) { self.SetControlInitialGuess(x0, u_init, t0); },
          "x0"_a, "u_init"_a, "t0"_a = 0.0)
      .def(
          "solve",
          [](ct::DmsSolver& self, const ct::Vector& x0, double t0) {
            ct::StateFeedbackPolicy policy;
            ct::DmsSolver::Result res;
            {
              nb::gil_scoped_release release;
              res = self.Solve(x0, policy, t0);
            }
            return std::make_pair(res, policy);
          },
          "x0"_a, "t0"_a = 0.0)
      .def_prop_ro("x_trajectory", &ct::DmsSolver::x_trajectory)
      .def_prop_ro("u_trajectory", &ct::DmsSolver::u_trajectory);

  nb::class_<ct::MPC>(
      m, "MPC", nb::dynamic_attr(),
      "Real-time warm-started Model Predictive Controller wrapping ILQR.")
      .def_static("default_options", &ct::MPC::DefaultOptions,
                  "Return default Real-Time Iteration SolverOptions for MPC.")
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
            ct::ILQR::Result res;
            {
              nb::gil_scoped_release release;
              res = self.Step(t_now, x_now, u0);
            }
            return std::make_pair(u0, res);
          },
          "t_now"_a, "x_now"_a,
          "Solve receding-horizon MPC at time t_now and state x_now; returns "
          "(u0, ILQRResult).")
      .def_prop_ro(
          "solver",
          &GetRefWithSharedKeepalive<ct::MPC, ct::ILQR, &ct::MPC::solver>)
      .def_prop_ro("policy", &ct::MPC::policy,
                   nb::rv_policy::reference_internal);

  nb::class_<ct::GnmsMPC>(
      m, "GnmsMPC", nb::dynamic_attr(),
      "Real-time warm-started Model Predictive Controller wrapping GNMS.")
      .def_static("default_options", &ct::GnmsMPC::DefaultOptions)
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt) {
             nb::object out = nb::cast(ct::GnmsMPC(
                 nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                 nb::cast<const ct::CostModel&>(cost_h), horizon, dt));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a)
      .def(nb::new_([](nb::handle_t<ct::DiscreteDynamics> dyn_h,
                       nb::handle_t<ct::CostModel> cost_h, int horizon,
                       double dt, const ct::GNMS::Options& opts) {
             nb::object out = nb::cast(ct::GnmsMPC(
                 nb::cast<const ct::DiscreteDynamics&>(dyn_h),
                 nb::cast<const ct::CostModel&>(cost_h), horizon, dt, opts));
             InheritKeepalive(out, dyn_h);
             InheritKeepalive(out, cost_h);
             return out;
           }),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a, "options"_a)
      .def(
          "set_input_bounds",
          [](ct::GnmsMPC& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.solver().SetInputBounds(lb, ub);
          },
          "lb"_a, "ub"_a)
      .def(
          "set_state_bounds",
          [](ct::GnmsMPC& self, const ct::Vector& lb, const ct::Vector& ub) {
            self.solver().SetStateBounds(lb, ub);
          },
          "lb"_a, "ub"_a)
      .def("clear_bounds",
           [](ct::GnmsMPC& self) { self.solver().ClearBounds(); })
      .def(
          "reset",
          [](ct::GnmsMPC& self, const ct::Vector& u_init) {
            self.Reset(u_init);
          },
          "u_init"_a = ct::Vector{})
      .def(
          "reset_trajectory",
          [](ct::GnmsMPC& self, const ct::Vector& x0,
             const std::vector<ct::Vector>& u_init,
             double t0) { self.Reset(x0, u_init, t0); },
          "x0"_a, "u_init"_a, "t0"_a = 0.0)
      .def(
          "reset_shooting_guess",
          [](ct::GnmsMPC& self, const std::vector<ct::Vector>& x_init,
             const std::vector<ct::Vector>& u_init) {
            self.Reset(x_init, u_init);
          },
          "x_init"_a, "u_init"_a)
      .def(
          "step",
          [](ct::GnmsMPC& self, double t_now, const ct::Vector& x_now) {
            ct::Vector u0(self.solver().nu());
            ct::GNMS::Result res;
            {
              nb::gil_scoped_release release;
              res = self.Step(t_now, x_now, u0);
            }
            return std::make_pair(u0, res);
          },
          "t_now"_a, "x_now"_a)
      .def(
          "prepare",
          [](ct::GnmsMPC& self, double t_now) {
            ct::GNMS::Result res;
            {
              nb::gil_scoped_release release;
              res = self.Prepare(t_now);
            }
            return res;
          },
          "t_now"_a)
      .def(
          "feedback",
          [](const ct::GnmsMPC& self, const ct::Vector& x_now) {
            ct::Vector u0(self.solver().nu());
            self.Feedback(x_now, u0);
            return u0;
          },
          "x_now"_a)
      .def_prop_ro("solver", &GetRefWithSharedKeepalive<ct::GnmsMPC, ct::GNMS,
                                                        &ct::GnmsMPC::solver>)
      .def_prop_ro("policy", &ct::GnmsMPC::policy,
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
      .def_prop_ro("state", &ct::ExtendedKalmanFilter::state,
                   nb::rv_policy::copy)
      .def_prop_ro("covariance", &ct::ExtendedKalmanFilter::covariance,
                   nb::rv_policy::copy);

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
      .def_prop_ro("state", &ct::UnscentedKalmanFilter::state,
                   nb::rv_policy::copy)
      .def_prop_ro("covariance", &ct::UnscentedKalmanFilter::covariance,
                   nb::rv_policy::copy);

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
      .def_prop_ro("state", &ct::SteadyStateKalmanFilter::state,
                   nb::rv_policy::copy)
      .def_prop_ro("covariance", &ct::SteadyStateKalmanFilter::covariance,
                   nb::rv_policy::copy)
      .def_prop_ro("gain", &ct::SteadyStateKalmanFilter::gain,
                   nb::rv_policy::copy);

  nb::enum_<ct::DisturbanceObserver::Mode>(
      m, "DisturbanceMode",
      "Disturbance injection model for DisturbanceObserver.")
      .value("StateDisturbance",
             ct::DisturbanceObserver::Mode::kStateDisturbance)
      .value("InputDisturbance",
             ct::DisturbanceObserver::Mode::kInputDisturbance)
      .value("AffineDisturbance",
             ct::DisturbanceObserver::Mode::kAffineDisturbance);

  nb::class_<ct::DisturbanceObserver>(
      m, "DisturbanceObserver", nb::dynamic_attr(),
      "Augmented-state EKF disturbance observer.")
      .def(nb::init<>())
      .def(
          "configure",
          [](nb::handle_t<ct::DisturbanceObserver> self,
             nb::handle_t<ct::DiscreteDynamics> dyn_h, int ny,
             nb::callable h_fn, const ct::Matrix& Q_x, const ct::Matrix& Q_d,
             const ct::Matrix& R, const ct::Vector& x0, const ct::Vector& d0,
             const ct::Matrix& P0, ct::DisturbanceObserver::Mode mode,
             const ct::Matrix& Bd, nb::object dh_dx_fn,
             double forgetting_factor, double fd_eps) {
            ClearKeepaliveTag(self, "dob");
            auto h_slot = AttachPyCallable(self, nb::object(h_fn), "dob");
            ct::MeasurementJacobianFn dh_cpp;
            if (!dh_dx_fn.is_none()) {
              const int nx = nb::cast<const ct::DiscreteDynamics&>(dyn_h).nx();
              auto dh_slot = AttachPyCallable(self, dh_dx_fn, "dob");
              dh_cpp = [nx, ny, dh_slot = std::move(dh_slot)](
                           double t, const ct::ConstVectorRef& x,
                           ct::MatrixRef H) {
                nb::gil_scoped_acquire gil;
                nb::object res =
                    BorrowCallable(dh_slot, "dh_dx_fn")(t, ct::Vector(x));
                auto H_o = nb::cast<ct::Matrix>(res);
                ct::detail::CheckShape(H_o, ny, nx, "python dh_dx_fn");
                H = H_o;
              };
            }
            nb::cast<ct::DisturbanceObserver&>(self).Configure(
                nb::cast<const ct::DiscreteDynamics&>(dyn_h), ny,
                WrapMeasSlot(ny, std::move(h_slot)), Q_x, Q_d, R, x0, d0, P0,
                mode, Bd, std::move(dh_cpp), forgetting_factor, fd_eps);
            InheritKeepalive(self, dyn_h, "dob");
          },
          "dynamics"_a, "ny"_a, "h_fn"_a, "Q_x"_a, "Q_d"_a, "R"_a, "x0"_a,
          "d0"_a, "P0"_a,
          "mode"_a = ct::DisturbanceObserver::Mode::kStateDisturbance,
          "Bd"_a = ct::Matrix{}, "dh_dx_fn"_a = nb::none(),
          "forgetting_factor"_a = 1.0, "fd_eps"_a = 1e-6)
      .def(
          "configure_linear",
          [](ct::DisturbanceObserver& self, const ct::Matrix& A,
             const ct::Matrix& B, const ct::Matrix& C, const ct::Matrix& Q_x,
             const ct::Matrix& Q_d, const ct::Matrix& R, const ct::Vector& x0,
             const ct::Vector& d0, const ct::Matrix& P0,
             ct::DisturbanceObserver::Mode mode, const ct::Matrix& Bd,
             double forgetting_factor) {
            self.ConfigureLinear(A, B, C, Q_x, Q_d, R, x0, d0, P0, mode, Bd,
                                 forgetting_factor);
          },
          "A"_a, "B"_a, "C"_a, "Q_x"_a, "Q_d"_a, "R"_a, "x0"_a, "d0"_a, "P0"_a,
          "mode"_a = ct::DisturbanceObserver::Mode::kInputDisturbance,
          "Bd"_a = ct::Matrix{}, "forgetting_factor"_a = 1.0)
      .def(
          "reset",
          [](ct::DisturbanceObserver& self, const ct::Vector& x0,
             const ct::Vector& d0,
             const ct::Matrix& P0) { self.Reset(x0, d0, P0); },
          "x0"_a, "d0"_a, "P0"_a)
      .def(
          "predict",
          [](ct::DisturbanceObserver& self, double t, const ct::Vector& u) {
            return self.Predict(t, u);
          },
          "t"_a, "u"_a)
      .def(
          "update",
          [](ct::DisturbanceObserver& self, double t, const ct::Vector& y) {
            return self.Update(t, y);
          },
          "t"_a, "y"_a)
      .def_prop_ro("state", &ct::DisturbanceObserver::state,
                   nb::rv_policy::copy)
      .def_prop_ro("disturbance", &ct::DisturbanceObserver::disturbance,
                   nb::rv_policy::copy)
      .def_prop_ro("augmented_state", &ct::DisturbanceObserver::augmented_state,
                   nb::rv_policy::copy)
      .def_prop_ro("covariance", &ct::DisturbanceObserver::covariance,
                   nb::rv_policy::copy);

  nb::enum_<ct::QuantizationNoise::Method>(m, "QuantizationMethod",
                                           "Quantization rounding mode.")
      .value("Floor", ct::QuantizationNoise::Method::kFloor)
      .value("Round", ct::QuantizationNoise::Method::kRound);

  nb::class_<ct::QuantizationNoise>(
      m, "QuantizationNoise",
      "Sensor quantization simulator with remainder carry-over.")
      .def(nb::init<double, double, ct::QuantizationNoise::Method,
                    std::size_t>(),
           "interval"_a = 1.0, "bias"_a = 0.0,
           "method"_a = ct::QuantizationNoise::Method::kFloor,
           "num_channels"_a = 1)
      .def("reserve_channels", &ct::QuantizationNoise::ReserveChannels,
           "num_channels"_a)
      .def("reset", &ct::QuantizationNoise::Reset)
      .def("apply", &ct::QuantizationNoise::Apply, "value"_a, "channel"_a = 0)
      .def(
          "apply_vector",
          [](ct::QuantizationNoise& self, const ct::Vector& values) {
            ct::Vector out = values;
            self.ApplyInPlace(out);
            return out;
          },
          "values"_a)
      .def_prop_ro("interval", &ct::QuantizationNoise::interval)
      .def_prop_ro("bias", &ct::QuantizationNoise::bias)
      .def_prop_ro("method", &ct::QuantizationNoise::method);

  nb::class_<ct::Plane>(m, "Plane", "Normalized 3D plane n^T p = d.")
      .def(nb::init<>())
      .def(nb::init<const ct::Vector&, double>(), "normal"_a, "offset"_a)
      .def_static("from_point_and_normal", &ct::Plane::FromPointAndNormal,
                  "point"_a, "normal"_a)
      .def_static("from_coefficients", &ct::Plane::FromCoefficients, "a"_a,
                  "b"_a, "c"_a, "d"_a)
      .def("signed_distance", &ct::Plane::SignedDistance, "point"_a)
      .def("distance", &ct::Plane::Distance, "point"_a)
      .def("project", &ct::Plane::Project, "point"_a)
      .def("solve_x", &ct::Plane::SolveX, "y"_a, "z"_a)
      .def("solve_y", &ct::Plane::SolveY, "x"_a, "z"_a)
      .def("solve_z", &ct::Plane::SolveZ, "x"_a, "y"_a)
      .def_prop_ro("normal", &ct::Plane::normal)
      .def_prop_ro("offset", &ct::Plane::offset)
      .def_prop_ro("coefficients", &ct::Plane::coefficients);

  nb::class_<ct::PlaneEstimator>(
      m, "PlaneEstimator", "Orthogonal TLS 3D plane fitter from >= 3 points.")
      .def_static(
          "estimate",
          [](const ct::Matrix& points_nx3) {
            double rms = 0.0;
            ct::Plane p = ct::PlaneEstimator::Estimate(points_nx3, &rms);
            return std::make_pair(p, rms);
          },
          "points_nx3"_a,
          "Fit Plane minimizing orthogonal distance; returns (Plane, "
          "rms_error).");

  nb::class_<ct::Ellipsoid>(
      m, "Ellipsoid", "Oriented 3D ellipsoid obstacle (p-c)^T Q_e (p-c) - 1.")
      .def(nb::init<>())
      .def_static("from_radii", &ct::Ellipsoid::FromRadii, "center"_a,
                  "radii"_a, "rotation"_a = ct::Matrix{})
      .def_static("sphere", &ct::Ellipsoid::Sphere, "center"_a, "radius"_a)
      .def_static("from_precision", &ct::Ellipsoid::FromPrecision, "center"_a,
                  "Q_e"_a)
      .def("signed_level_set", &ct::Ellipsoid::SignedLevelSet, "p"_a)
      .def("gradient", &ct::Ellipsoid::Gradient, "p"_a)
      .def("is_inside", &ct::Ellipsoid::IsInside, "p"_a)
      .def_prop_ro("center", &ct::Ellipsoid::center)
      .def_prop_ro("precision", &ct::Ellipsoid::precision);

  nb::class_<ct::io::TrajectoryRecord>(
      m, "TrajectoryRecord",
      "Container for trajectory timestamps, states, and controls.")
      .def(nb::init<>())
      .def_rw("time", &ct::io::TrajectoryRecord::time)
      .def_rw("x", &ct::io::TrajectoryRecord::x)
      .def_rw("u", &ct::io::TrajectoryRecord::u);

  nb::class_<ct::io::DiagnosticsRecord>(
      m, "DiagnosticsRecord", "Solver telemetry metadata for JSON export.")
      .def(nb::init<>())
      .def_rw("solver", &ct::io::DiagnosticsRecord::solver)
      .def_rw("converged", &ct::io::DiagnosticsRecord::converged)
      .def_rw("iterations", &ct::io::DiagnosticsRecord::iterations)
      .def_rw("initial_cost", &ct::io::DiagnosticsRecord::initial_cost)
      .def_rw("final_cost", &ct::io::DiagnosticsRecord::final_cost)
      .def_rw("solve_ms", &ct::io::DiagnosticsRecord::solve_ms)
      .def_rw("max_defect_norm", &ct::io::DiagnosticsRecord::max_defect_norm)
      .def_rw("max_constraint_violation",
              &ct::io::DiagnosticsRecord::max_constraint_violation);

  m.def("trajectory_to_csv", &ct::io::TrajectoryToCsv, "traj"_a);
  m.def("write_trajectory_csv", &ct::io::WriteTrajectoryCsv, "path"_a,
        "traj"_a);
  m.def("trajectory_to_json", &ct::io::TrajectoryToJson, "traj"_a,
        "diagnostics"_a = nullptr);
  m.def("write_trajectory_json", &ct::io::WriteTrajectoryJson, "path"_a,
        "traj"_a, "diagnostics"_a = nullptr);

#ifdef CT_USE_MUJOCO
  m.attr("HAS_MUJOCO") = true;
  nb::class_<ct::MuJoCoContactInfo>(m, "MuJoCoContactInfo")
      .def_ro("geom1", &ct::MuJoCoContactInfo::geom1)
      .def_ro("geom2", &ct::MuJoCoContactInfo::geom2)
      .def_ro("body1", &ct::MuJoCoContactInfo::body1)
      .def_ro("body2", &ct::MuJoCoContactInfo::body2)
      .def_ro("dist", &ct::MuJoCoContactInfo::dist)
      .def_prop_ro("pos",
                   [](const ct::MuJoCoContactInfo& c) {
                     ct::Vector p(3);
                     p << c.pos[0], c.pos[1], c.pos[2];
                     return p;
                   })
      .def_prop_ro("force_world", [](const ct::MuJoCoContactInfo& c) {
        ct::Vector f(3);
        f << c.force_world[0], c.force_world[1], c.force_world[2];
        return f;
      });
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
           "substeps"_a = 1, "eps"_a = 1e-6)
      .def_prop_ro("total_mass", &ct::MuJoCoDynamics::TotalMass)
      .def("body_id", &ct::MuJoCoDynamics::BodyId, "body_name"_a)
      .def("site_id", &ct::MuJoCoDynamics::SiteId, "site_name"_a)
      .def("body_position", &ct::MuJoCoDynamics::BodyPosition, "q"_a,
           "body_id"_a)
      .def(
          "body_pose",
          [](const ct::MuJoCoDynamics& self, const ct::Vector& q, int body_id) {
            ct::Vector p(3);
            ct::Matrix R(3, 3);
            self.BodyPose(q, body_id, ct::VectorRef(p), ct::MatrixRef(R));
            return std::make_pair(p, R);
          },
          "q"_a, "body_id"_a)
      .def("site_position", &ct::MuJoCoDynamics::SitePosition, "q"_a,
           "site_id"_a)
      .def(
          "body_position_and_jacobian",
          [](const ct::MuJoCoDynamics& self, const ct::Vector& x, int body_id) {
            ct::Vector p(3);
            ct::Matrix J(3, self.nx());
            self.BodyPositionAndJacobian(x, body_id, ct::VectorRef(p),
                                         ct::MatrixRef(J));
            return std::make_pair(p, J);
          },
          "x"_a, "body_id"_a)
      .def(
          "body_pose_and_jacobian",
          [](const ct::MuJoCoDynamics& self, const ct::Vector& x, int body_id) {
            ct::Vector p(3);
            ct::Matrix R(3, 3);
            ct::Matrix J_pos(3, self.nx());
            ct::Matrix J_rot(3, self.nx());
            self.BodyPoseAndJacobian(x, body_id, ct::VectorRef(p),
                                     ct::MatrixRef(R), ct::MatrixRef(J_pos),
                                     ct::MatrixRef(J_rot));
            return std::make_tuple(p, R, J_pos, J_rot);
          },
          "x"_a, "body_id"_a)
      .def(
          "site_position_and_jacobian",
          [](const ct::MuJoCoDynamics& self, const ct::Vector& x, int site_id) {
            ct::Vector p(3);
            ct::Matrix J(3, self.nx());
            self.SitePositionAndJacobian(x, site_id, ct::VectorRef(p),
                                         ct::MatrixRef(J));
            return std::make_pair(p, J);
          },
          "x"_a, "site_id"_a)
      .def("create_body_position_cost",
           &ct::MuJoCoDynamics::CreateBodyPositionCost, "body_name"_a,
           "Q_pos"_a, "p_ref"_a, "Qf_pos"_a = ct::Matrix{})
      .def(
          "create_body_position_time_varying_cost",
          [](const ct::MuJoCoDynamics& self, const std::string& body_name,
             const ct::Matrix& Q_pos, nb::callable ref_fn,
             const ct::Matrix& Qf_pos) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto slot = AttachPyCallable(out, nb::object(ref_fn));
            ct::CostTerm::TaskPosRefFn cpp_ref =
                [slot = std::move(slot)](double t, ct::VectorRef pr) {
                  nb::gil_scoped_acquire gil;
                  auto p_o =
                      nb::cast<ct::Vector>(BorrowCallable(slot, "ref_fn")(t));
                  ct::detail::CheckSize(p_o, 3, "ref_fn p_ref");
                  pr = p_o;
                };
            nb::cast<ct::CostTerm&>(out) =
                self.CreateBodyPositionTimeVaryingCost(
                    body_name, Q_pos, std::move(cpp_ref), Qf_pos);
            return out;
          },
          "body_name"_a, "Q_pos"_a, "ref_fn"_a, "Qf_pos"_a = ct::Matrix{})
      .def("create_body_pose_cost", &ct::MuJoCoDynamics::CreateBodyPoseCost,
           "body_name"_a, "Q_pos"_a, "Q_rot"_a, "p_ref"_a = ct::Vector{},
           "R_ref"_a = ct::Matrix{}, "Qf_pos"_a = ct::Matrix{},
           "Qf_rot"_a = ct::Matrix{})
      .def(
          "create_body_pose_time_varying_cost",
          [](const ct::MuJoCoDynamics& self, const std::string& body_name,
             const ct::Matrix& Q_pos, const ct::Matrix& Q_rot,
             nb::callable ref_fn, const ct::Matrix& Qf_pos,
             const ct::Matrix& Qf_rot) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto slot = AttachPyCallable(out, nb::object(ref_fn));
            ct::CostTerm::TaskPoseRefFn cpp_ref =
                [slot = std::move(slot)](double t, ct::VectorRef pr,
                                         ct::MatrixRef Rr) {
                  nb::gil_scoped_acquire gil;
                  auto res = nb::cast<std::pair<ct::Vector, ct::Matrix>>(
                      BorrowCallable(slot, "ref_fn")(t));
                  ct::detail::CheckSize(res.first, 3, "ref_fn p_ref");
                  ct::detail::CheckShape(res.second, 3, 3, "ref_fn R_ref");
                  pr = res.first;
                  Rr = res.second;
                };
            nb::cast<ct::CostTerm&>(out) = self.CreateBodyPoseTimeVaryingCost(
                body_name, Q_pos, Q_rot, std::move(cpp_ref), Qf_pos, Qf_rot);
            return out;
          },
          "body_name"_a, "Q_pos"_a, "Q_rot"_a, "ref_fn"_a,
          "Qf_pos"_a = ct::Matrix{}, "Qf_rot"_a = ct::Matrix{})
      .def("create_site_position_cost",
           &ct::MuJoCoDynamics::CreateSitePositionCost, "site_name"_a,
           "Q_pos"_a, "p_ref"_a, "Qf_pos"_a = ct::Matrix{})
      .def(
          "create_site_position_time_varying_cost",
          [](const ct::MuJoCoDynamics& self, const std::string& site_name,
             const ct::Matrix& Q_pos, nb::callable ref_fn,
             const ct::Matrix& Qf_pos) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto slot = AttachPyCallable(out, nb::object(ref_fn));
            ct::CostTerm::TaskPosRefFn cpp_ref =
                [slot = std::move(slot)](double t, ct::VectorRef pr) {
                  nb::gil_scoped_acquire gil;
                  auto p_o =
                      nb::cast<ct::Vector>(BorrowCallable(slot, "ref_fn")(t));
                  ct::detail::CheckSize(p_o, 3, "ref_fn p_ref");
                  pr = p_o;
                };
            nb::cast<ct::CostTerm&>(out) =
                self.CreateSitePositionTimeVaryingCost(
                    site_name, Q_pos, std::move(cpp_ref), Qf_pos);
            return out;
          },
          "site_name"_a, "Q_pos"_a, "ref_fn"_a, "Qf_pos"_a = ct::Matrix{})
      .def("gravity_bias", &ct::MuJoCoDynamics::GravityBias, "q"_a)
      .def("qpos0", &ct::MuJoCoDynamics::Qpos0)
      .def("actuator_moment_matrix", &ct::MuJoCoDynamics::ActuatorMomentMatrix,
           "q"_a)
      .def("actuator_ctrl_ranges", &ct::MuJoCoDynamics::ActuatorCtrlRanges)
      .def("lower_position_limits", &ct::MuJoCoDynamics::LowerPositionLimits)
      .def("upper_position_limits", &ct::MuJoCoDynamics::UpperPositionLimits)
      .def("body_positions", &ct::MuJoCoDynamics::BodyPositions, "q"_a)
      .def("body_names", &ct::MuJoCoDynamics::BodyNames)
      .def("site_names", &ct::MuJoCoDynamics::SiteNames)
      .def("joint_names", &ct::MuJoCoDynamics::JointNames)
      .def("actuator_names", &ct::MuJoCoDynamics::ActuatorNames)
      .def("contact_count", &ct::MuJoCoDynamics::ContactCount)
      .def("contact_details", &ct::MuJoCoDynamics::ContactDetails)
      .def("has_geom_contact", &ct::MuJoCoDynamics::HasGeomContact, "geom_a"_a,
           "geom_b"_a)
      .def("has_any_geom_contact", &ct::MuJoCoDynamics::HasAnyGeomContact,
           "geom_name"_a);
#else
  m.attr("HAS_MUJOCO") = false;
#endif

#ifdef CT_USE_PINOCCHIO
  m.attr("HAS_PINOCCHIO") = true;

  nb::enum_<ct::TerrainKind>(m, "TerrainKind")
      .value("Flat", ct::TerrainKind::kFlat)
      .value("Canyon", ct::TerrainKind::kCanyon)
      .value("Stairs", ct::TerrainKind::kStairs)
      .value("Custom", ct::TerrainKind::kCustom);

  nb::class_<ct::TerrainSample>(m, "TerrainSample")
      .def(nb::init<>())
      .def_rw("height", &ct::TerrainSample::height)
      .def_rw("slope_x", &ct::TerrainSample::slope_x)
      .def_rw("slope_y", &ct::TerrainSample::slope_y);

  nb::class_<ct::ContactParams>(m, "ContactParams", nb::dynamic_attr())
      .def(nb::init<>())
      .def_rw("k", &ct::ContactParams::k)
      .def_rw("d_xy", &ct::ContactParams::d_xy)
      .def_rw("d_z", &ct::ContactParams::d_z)
      .def_rw("alpha", &ct::ContactParams::alpha)
      .def_rw("alpha_n", &ct::ContactParams::alpha_n)
      .def_rw("z_offset", &ct::ContactParams::z_offset)
      .def_rw("terrain", &ct::ContactParams::terrain)
      .def_rw("canyon_x0", &ct::ContactParams::canyon_x0)
      .def_rw("canyon_x1", &ct::ContactParams::canyon_x1)
      .def_rw("canyon_depth", &ct::ContactParams::canyon_depth)
      .def_rw("canyon_edge_k", &ct::ContactParams::canyon_edge_k)
      .def_rw("stair_count", &ct::ContactParams::stair_count)
      .def_rw("stair_x0", &ct::ContactParams::stair_x0)
      .def_rw("stair_run", &ct::ContactParams::stair_run)
      .def_rw("stair_rise", &ct::ContactParams::stair_rise)
      .def_rw("stair_edge_k", &ct::ContactParams::stair_edge_k)
      .def_prop_rw(
          "custom_terrain",
          [](const ct::ContactParams& self) -> nb::object {
            if (!self.custom_terrain) {
              return nb::none();
            }
            return nb::cpp_function(self.custom_terrain);
          },
          [](ct::ContactParams& self, nb::object fn) {
            if (fn.is_none()) {
              self.custom_terrain = nullptr;
              return;
            }
            if (!PyCallable_Check(fn.ptr())) {
              throw std::invalid_argument(
                  "custom_terrain must be callable(x, y) -> TerrainSample or "
                  "(height, slope_x, slope_y)");
            }
            auto safe_cb = std::shared_ptr<PyObject>(
                fn.release().ptr(), [](PyObject* p) noexcept {
                  if (p && Py_IsInitialized()) {
                    nb::gil_scoped_acquire gil;
                    Py_DECREF(p);
                  }
                });
            self.custom_terrain = [safe_cb](double x,
                                            double y) -> ct::TerrainSample {
              nb::gil_scoped_acquire gil;
              nb::object res = nb::borrow<nb::callable>(safe_cb.get())(x, y);
              if (nb::isinstance<ct::TerrainSample>(res)) {
                return nb::cast<ct::TerrainSample>(res);
              }
              auto tup = nb::cast<std::tuple<double, double, double>>(res);
              return ct::TerrainSample{.height = std::get<0>(tup),
                                       .slope_x = std::get<1>(tup),
                                       .slope_y = std::get<2>(tup)};
            };
          })
      .def("match_equilibrium_height",
           &ct::ContactParams::MatchEquilibriumHeight, "total_mass"_a,
           "num_feet"_a = 4, "z_eq"_a = 0.0)
      .def("sample_terrain", &ct::ContactParams::SampleTerrain, "x"_a,
           "y"_a = 0.0);

  nb::class_<ct::PinocchioDynamics>(
      m, "PinocchioDynamics", nb::dynamic_attr(),
      "Pinocchio rigid-body dynamics with analytical ABA derivatives.")
      .def_static("from_urdf", &ct::PinocchioDynamics::FromUrdf, "urdf_path"_a,
                  "floating_base"_a = false, "contact"_a = ct::ContactParams{},
                  "contact_frames"_a = std::vector<std::string>{})
      .def_static("from_urdf_string", &ct::PinocchioDynamics::FromUrdfString,
                  "urdf_xml"_a, "floating_base"_a = false,
                  "contact"_a = ct::ContactParams{},
                  "contact_frames"_a = std::vector<std::string>{})
      .def_static("from_mjcf", &ct::PinocchioDynamics::FromMjcf, "mjcf_path"_a,
                  "floating_base"_a = false, "contact"_a = ct::ContactParams{},
                  "contact_frames"_a = std::vector<std::string>{})
      .def_prop_ro("nq", &ct::PinocchioDynamics::nq)
      .def_prop_ro("nv", &ct::PinocchioDynamics::nv)
      .def_prop_ro("nx", &ct::PinocchioDynamics::nx)
      .def_prop_ro("nu", &ct::PinocchioDynamics::nu)
      .def_prop_ro("is_floating_base", &ct::PinocchioDynamics::is_floating_base)
      .def_prop_ro("total_mass", &ct::PinocchioDynamics::total_mass)
      .def_prop_ro("joint_names", &ct::PinocchioDynamics::joint_names)
      .def_prop_ro("contact_frames", &ct::PinocchioDynamics::contact_frames)
      .def_prop_rw("contact_params", &ct::PinocchioDynamics::contact_params,
                   &ct::PinocchioDynamics::set_contact_params)
      .def_prop_rw("joint_damping", &ct::PinocchioDynamics::joint_damping,
                   &ct::PinocchioDynamics::set_joint_damping)
      .def_prop_rw("quat_stabilization",
                   &ct::PinocchioDynamics::quat_stabilization,
                   &ct::PinocchioDynamics::set_quat_stabilization)
      .def("neutral_configuration",
           &ct::PinocchioDynamics::NeutralConfiguration)
      .def("neutral_state", &ct::PinocchioDynamics::NeutralState)
      .def("lower_position_limits", &ct::PinocchioDynamics::LowerPositionLimits)
      .def("upper_position_limits", &ct::PinocchioDynamics::UpperPositionLimits)
      .def("velocity_limits", &ct::PinocchioDynamics::VelocityLimits)
      .def("effort_limits", &ct::PinocchioDynamics::EffortLimits)
      .def("gravity_torque", &ct::PinocchioDynamics::GravityTorque, "q"_a)
      .def("frame_id", &ct::PinocchioDynamics::FrameId, "frame_name"_a)
      .def(
          "frame_pose",
          [](const ct::PinocchioDynamics& self, const ct::Vector& q,
             int frame_id) {
            ct::Vector p(3);
            ct::Matrix R(3, 3);
            self.FramePose(q, frame_id, ct::VectorRef(p), ct::MatrixRef(R));
            return std::make_pair(p, R);
          },
          "q"_a, "frame_id"_a)
      .def(
          "evaluate",
          [](const ct::PinocchioDynamics& self, double t, const ct::Vector& x,
             const ct::Vector& u) {
            ct::Vector xd(self.nx());
            self.Evaluate(t, x, u, ct::VectorRef(xd));
            return xd;
          },
          "t"_a, "x"_a, "u"_a)
      .def(
          "linearize",
          [](const ct::PinocchioDynamics& self, double t, const ct::Vector& x,
             const ct::Vector& u) {
            ct::Matrix A(self.nx(), self.nx());
            ct::Matrix B(self.nx(), self.nu());
            self.Linearize(t, x, u, ct::MatrixRef(A), ct::MatrixRef(B));
            return std::make_pair(A, B);
          },
          "t"_a, "x"_a, "u"_a)
      .def("create_task_space_position_cost",
           &ct::PinocchioDynamics::CreateTaskSpacePositionCost, "frame_name"_a,
           "Q_pos"_a, "p_ref"_a = ct::Vector{}, "Qf_pos"_a = ct::Matrix{})
      .def(
          "create_task_space_position_time_varying_cost",
          [](const ct::PinocchioDynamics& self, const std::string& frame_name,
             const ct::Matrix& Q_pos, nb::callable ref_fn,
             const ct::Matrix& Qf_pos) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto slot = AttachPyCallable(out, nb::object(ref_fn));
            ct::CostTerm::TaskPosRefFn cpp_ref =
                [slot = std::move(slot)](double t, ct::VectorRef pr) {
                  nb::gil_scoped_acquire gil;
                  auto p_o =
                      nb::cast<ct::Vector>(BorrowCallable(slot, "ref_fn")(t));
                  ct::detail::CheckSize(p_o, 3, "ref_fn p_ref");
                  pr = p_o;
                };
            nb::cast<ct::CostTerm&>(out) =
                self.CreateTaskSpacePositionTimeVaryingCost(
                    frame_name, Q_pos, std::move(cpp_ref), Qf_pos);
            return out;
          },
          "frame_name"_a, "Q_pos"_a, "ref_fn"_a, "Qf_pos"_a = ct::Matrix{})
      .def("create_task_space_pose_cost",
           &ct::PinocchioDynamics::CreateTaskSpacePoseCost, "frame_name"_a,
           "Q_pos"_a, "Q_rot"_a, "p_ref"_a = ct::Vector{},
           "R_ref"_a = ct::Matrix{}, "Qf_pos"_a = ct::Matrix{},
           "Qf_rot"_a = ct::Matrix{})
      .def(
          "create_task_space_pose_time_varying_cost",
          [](const ct::PinocchioDynamics& self, const std::string& frame_name,
             const ct::Matrix& Q_pos, const ct::Matrix& Q_rot,
             nb::callable ref_fn, const ct::Matrix& Qf_pos,
             const ct::Matrix& Qf_rot) {
            nb::object out = nb::cast(ct::CostTerm{});
            auto slot = AttachPyCallable(out, nb::object(ref_fn));
            ct::CostTerm::TaskPoseRefFn cpp_ref =
                [slot = std::move(slot)](double t, ct::VectorRef pr,
                                         ct::MatrixRef Rr) {
                  nb::gil_scoped_acquire gil;
                  auto res = nb::cast<std::pair<ct::Vector, ct::Matrix>>(
                      BorrowCallable(slot, "ref_fn")(t));
                  ct::detail::CheckSize(res.first, 3, "ref_fn p_ref");
                  ct::detail::CheckShape(res.second, 3, 3, "ref_fn R_ref");
                  pr = res.first;
                  Rr = res.second;
                };
            nb::cast<ct::CostTerm&>(out) =
                self.CreateTaskSpacePoseTimeVaryingCost(
                    frame_name, Q_pos, Q_rot, std::move(cpp_ref), Qf_pos,
                    Qf_rot);
            return out;
          },
          "frame_name"_a, "Q_pos"_a, "Q_rot"_a, "ref_fn"_a,
          "Qf_pos"_a = ct::Matrix{}, "Qf_rot"_a = ct::Matrix{})
      .def("create_gravity_comp_cost",
           &ct::PinocchioDynamics::CreateGravityCompCost, "R"_a,
           "include_jacobian"_a = true)
      .def("as_discrete_dynamics", &ct::PinocchioDynamics::AsDiscreteDynamics,
           "dt"_a, "substeps"_a = 1, "use_semi_implicit"_a = false);
#else
  m.attr("HAS_PINOCCHIO") = false;
#endif
}
