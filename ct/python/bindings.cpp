#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/function.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include "ct/ct.hpp"
#ifdef CT_USE_MUJOCO
#include "ct/mujoco.hpp"
#endif

namespace nb = nanobind;
using namespace nb::literals;

namespace {

using PyDiscreteStepFn =
    std::function<ct::Vector(double, const ct::Vector&, const ct::Vector&)>;
using PyContinuousOdeFn =
    std::function<ct::Vector(double, const ct::Vector&, const ct::Vector&)>;
using PyLinearizeFn = std::function<std::pair<ct::Matrix, ct::Matrix>(
    double, const ct::Vector&, const ct::Vector&)>;
using PyMeasFn = std::function<ct::Vector(double, const ct::Vector&)>;
using PyStageCostFn =
    std::function<double(double, const ct::Vector&, const ct::Vector&)>;
using PyTerminalCostFn = std::function<double(double, const ct::Vector&)>;

ct::DiscreteDynamics MakeDiscreteFromPy(int nx, int nu, PyDiscreteStepFn step,
                                        PyLinearizeFn lin, double fd_eps) {
  ct::LinearizeFn lin_fn;
  if (lin) {
    lin_fn = [lin = std::move(lin), nx, nu](double t,
                                            const ct::ConstVectorRef& x,
                                            const ct::ConstVectorRef& u,
                                            ct::MatrixRef A, ct::MatrixRef B) {
      auto [A_out, B_out] = lin(t, ct::Vector(x), ct::Vector(u));
      ct::detail::CheckShape(A_out, nx, nx, "python linearize A");
      ct::detail::CheckShape(B_out, nx, nu, "python linearize B");
      A = A_out;
      B = B_out;
    };
  }
  return ct::DiscreteDynamics(
      nx, nu,
      [step = std::move(step), nx](double t, const ct::ConstVectorRef& x,
                                   const ct::ConstVectorRef& u,
                                   ct::VectorRef x_next) {
        ct::Vector out = step(t, ct::Vector(x), ct::Vector(u));
        ct::detail::CheckSize(out, nx, "python step_fn output");
        x_next = out;
      },
      std::move(lin_fn), fd_eps);
}

ct::RK4Integrator MakeRk4FromPy(int nx, int nu, PyContinuousOdeFn ode) {
  return ct::RK4Integrator(
      nx, nu,
      [ode = std::move(ode), nx](double t, const ct::ConstVectorRef& x,
                                 const ct::ConstVectorRef& u,
                                 ct::VectorRef x_dot) {
        ct::Vector out = ode(t, ct::Vector(x), ct::Vector(u));
        ct::detail::CheckSize(out, nx, "python ode_fn output");
        x_dot = out;
      });
}

}  // namespace

NB_MODULE(_ct, m) {
  m.doc() = "Modern C++20 Control Toolbox dynamic bindings";

  nb::class_<ct::PID::Parameters>(m, "PIDParameters")
      .def(nb::init<>())
      .def_rw("kp", &ct::PID::Parameters::kp)
      .def_rw("ki", &ct::PID::Parameters::ki)
      .def_rw("kd", &ct::PID::Parameters::kd)
      .def_rw("dt", &ct::PID::Parameters::dt)
      .def_rw("u_min", &ct::PID::Parameters::u_min)
      .def_rw("u_max", &ct::PID::Parameters::u_max)
      .def_rw("i_max", &ct::PID::Parameters::i_max)
      .def_rw("anti_windup", &ct::PID::Parameters::anti_windup);

  nb::class_<ct::PID>(m, "PID")
      .def(nb::init<>())
      .def(nb::init<const ct::PID::Parameters&>(), "params"_a)
      .def("set_parameters", &ct::PID::SetParameters)
      .def("set_setpoint", &ct::PID::SetSetpoint, "state"_a,
           "derivative"_a = 0.0)
      .def("reset", &ct::PID::Reset, "initial_state"_a = 0.0,
           "initial_integral"_a = 0.0)
      .def("compute", &ct::PID::Compute, "state"_a, "derivative"_a,
           "dt"_a = -1.0)
      .def("compute_from_state", &ct::PID::ComputeFromState, "state"_a,
           "dt"_a = -1.0)
      .def_prop_ro("integral_error", &ct::PID::integral_error);

  nb::enum_<ct::InterpolationType>(m, "InterpolationType")
      .value("ZeroOrderHold", ct::InterpolationType::kZeroOrderHold)
      .value("Linear", ct::InterpolationType::kLinear);

  nb::class_<ct::StateFeedbackPolicy>(m, "StateFeedbackPolicy")
      .def(nb::init<>())
      .def(nb::init<int, int, int, ct::InterpolationType>(), "nx"_a, "nu"_a,
           "num_steps"_a, "interp"_a = ct::InterpolationType::kZeroOrderHold)
      .def("resize", &ct::StateFeedbackPolicy::Resize)
      .def(
          "set_trajectory",
          [](ct::StateFeedbackPolicy& self, std::vector<double> t,
             std::vector<ct::Vector> x_ref, std::vector<ct::Vector> u_ff,
             std::vector<ct::Matrix> K, ct::InterpolationType interp) {
            self.SetTrajectory(std::move(t), std::move(x_ref), std::move(u_ff),
                               std::move(K), interp);
          },
          "t"_a, "x_ref"_a, "u_ff"_a, "K"_a,
          "interp"_a = ct::InterpolationType::kZeroOrderHold)
      .def(
          "evaluate",
          [](const ct::StateFeedbackPolicy& self, double t,
             const ct::Vector& x) {
            ct::Vector u(self.nu());
            self.Evaluate(t, x, u);
            return u;
          },
          "t"_a, "x"_a)
      .def_prop_ro("nx", &ct::StateFeedbackPolicy::nx)
      .def_prop_ro("nu", &ct::StateFeedbackPolicy::nu)
      .def_prop_ro("num_steps", &ct::StateFeedbackPolicy::num_steps)
      .def_prop_ro("time", &ct::StateFeedbackPolicy::time)
      .def_prop_ro("x_ref", &ct::StateFeedbackPolicy::x_ref)
      .def_prop_ro("u_ff", &ct::StateFeedbackPolicy::u_ff)
      .def_prop_ro("K", &ct::StateFeedbackPolicy::K);

  nb::class_<ct::DiscreteDynamics>(m, "DiscreteDynamics")
      .def_static("from_callable", &MakeDiscreteFromPy, "nx"_a, "nu"_a,
                  "step_fn"_a, "linearize_fn"_a = PyLinearizeFn{},
                  "fd_eps"_a = 1e-6)
      .def_prop_ro("nx", &ct::DiscreteDynamics::nx)
      .def_prop_ro("nu", &ct::DiscreteDynamics::nu)
      .def(
          "evaluate",
          [](const ct::DiscreteDynamics& self, double t, const ct::Vector& x,
             const ct::Vector& u) {
            ct::Vector xn(self.nx());
            self.Evaluate(t, x, u, xn);
            return xn;
          },
          "t"_a, "x"_a, "u"_a)
      .def(
          "linearize",
          [](const ct::DiscreteDynamics& self, double t, const ct::Vector& x,
             const ct::Vector& u) {
            ct::Matrix A(self.nx(), self.nx());
            ct::Matrix B(self.nx(), self.nu());
            self.Linearize(t, x, u, A, B);
            return std::make_pair(A, B);
          },
          "t"_a, "x"_a, "u"_a);

  nb::class_<ct::RK4Integrator>(m, "RK4Integrator")
      .def_static("from_continuous", &MakeRk4FromPy, "nx"_a, "nu"_a, "ode_fn"_a)
      .def(
          "step",
          [](const ct::RK4Integrator& self, double t, double dt,
             const ct::Vector& x, const ct::Vector& u, int substeps) {
            ct::Vector xn(self.nx());
            self.Step(t, dt, x, u, xn, substeps);
            return xn;
          },
          "t"_a, "dt"_a, "x"_a, "u"_a, "substeps"_a = 1)
      .def("as_discrete_dynamics", &ct::RK4Integrator::AsDiscreteDynamics,
           "dt"_a, "substeps"_a = 1, "fd_eps"_a = 1e-6);

  nb::class_<ct::LqrResult>(m, "LqrResult")
      .def_ro("converged", &ct::LqrResult::converged)
      .def_ro("K", &ct::LqrResult::K)
      .def_ro("P", &ct::LqrResult::P);

  m.def(
      "lqr",
      [](const ct::Matrix& A, const ct::Matrix& B, const ct::Matrix& Q,
         const ct::Matrix& R) { return ct::Lqr(A, B, Q, R); },
      "A"_a, "B"_a, "Q"_a, "R"_a);
  m.def(
      "lqr",
      [](const ct::Matrix& A, const ct::Matrix& B, const ct::Matrix& Q,
         const ct::Matrix& R,
         const ct::Matrix& N) { return ct::Lqr(A, B, Q, R, N); },
      "A"_a, "B"_a, "Q"_a, "R"_a, "N"_a);

  m.def(
      "dlqr",
      [](const ct::Matrix& A, const ct::Matrix& B, const ct::Matrix& Q,
         const ct::Matrix& R) { return ct::Dlqr(A, B, Q, R); },
      "A"_a, "B"_a, "Q"_a, "R"_a);
  m.def(
      "dlqr",
      [](const ct::Matrix& A, const ct::Matrix& B, const ct::Matrix& Q,
         const ct::Matrix& R,
         const ct::Matrix& N) { return ct::Dlqr(A, B, Q, R, N); },
      "A"_a, "B"_a, "Q"_a, "R"_a, "N"_a);

  nb::class_<ct::LQOCProblem::Solution>(m, "LQOCSolution")
      .def(nb::init<>())
      .def_ro("dx", &ct::LQOCProblem::Solution::dx)
      .def_ro("du", &ct::LQOCProblem::Solution::du)
      .def_ro("L", &ct::LQOCProblem::Solution::L)
      .def_ro("lv", &ct::LQOCProblem::Solution::lv)
      .def_ro("cost", &ct::LQOCProblem::Solution::cost);

  nb::class_<ct::LQOCProblem>(m, "LQOCProblem")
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

  nb::enum_<ct::LQOCSolver::Backend>(m, "LQOCBackend")
      .value("Auto", ct::LQOCSolver::Backend::kAuto)
      .value("Riccati", ct::LQOCSolver::Backend::kRiccati)
      .value("HPIPM", ct::LQOCSolver::Backend::kHpipm);

  nb::class_<ct::LQOCSolver::Options>(m, "LQOCOptions")
      .def(nb::init<>())
      .def_rw("backend", &ct::LQOCSolver::Options::backend)
      .def_rw("regularization", &ct::LQOCSolver::Options::regularization)
      .def_rw("hpipm_max_iter", &ct::LQOCSolver::Options::hpipm_max_iter)
      .def_rw("hpipm_tol", &ct::LQOCSolver::Options::hpipm_tol);

  nb::class_<ct::LQOCSolver>(m, "LQOCSolver")
      .def(nb::init<>())
      .def("resize", &ct::LQOCSolver::Resize, "nx"_a, "nu"_a, "horizon"_a,
           "max_ng"_a = 0)
      .def("set_options", &ct::LQOCSolver::SetOptions)
      .def_static("has_hpipm_support", &ct::LQOCSolver::HasHpipmSupport)
      .def("solve", [](ct::LQOCSolver& self, const ct::LQOCProblem& prob) {
        ct::LQOCProblem::Solution sol;
        bool ok = self.Solve(prob, sol);
        return std::make_pair(ok, sol);
      });

  nb::class_<ct::CostModel>(m, "CostModel")
      .def_static(
          "quadratic",
          [](const ct::Matrix& Q, const ct::Matrix& R, const ct::Matrix& Qf,
             const ct::Vector& x_ref, const ct::Vector& u_ref) {
            return ct::CostModel::Quadratic(Q, R, Qf, x_ref, u_ref);
          },
          "Q"_a, "R"_a, "Qf"_a, "x_ref"_a = ct::Vector{},
          "u_ref"_a = ct::Vector{})
      .def_static(
          "custom",
          [](int nx, int nu, PyStageCostFn stage_fn, PyTerminalCostFn term_fn,
             double fd_eps) {
            return ct::CostModel::Custom(
                nx, nu,
                [stage_fn = std::move(stage_fn)](double t,
                                                 const ct::ConstVectorRef& x,
                                                 const ct::ConstVectorRef& u) {
                  return stage_fn(t, ct::Vector(x), ct::Vector(u));
                },
                [term_fn = std::move(term_fn)](double t,
                                               const ct::ConstVectorRef& x) {
                  return term_fn(t, ct::Vector(x));
                },
                nullptr, nullptr, fd_eps);
          },
          "nx"_a, "nu"_a, "stage_fn"_a, "terminal_fn"_a, "fd_eps"_a = 1e-6)
      .def("set_reference",
           [](ct::CostModel& self, const ct::Vector& xr, const ct::Vector& ur) {
             self.SetReference(xr, ur);
           })
      .def("set_terminal_reference",
           [](ct::CostModel& self, const ct::Vector& xr) {
             self.SetTerminalReference(xr);
           });

  nb::class_<ct::ILQR::Options>(m, "ILQROptions")
      .def(nb::init<>())
      .def_rw("max_iterations", &ct::ILQR::Options::max_iterations)
      .def_rw("cost_tolerance", &ct::ILQR::Options::cost_tolerance)
      .def_rw("step_tolerance", &ct::ILQR::Options::step_tolerance)
      .def_rw("qp_backend", &ct::ILQR::Options::qp_backend);

  nb::class_<ct::ILQR::Result>(m, "ILQRResult")
      .def_ro("converged", &ct::ILQR::Result::converged)
      .def_ro("iterations", &ct::ILQR::Result::iterations)
      .def_ro("initial_cost", &ct::ILQR::Result::initial_cost)
      .def_ro("final_cost", &ct::ILQR::Result::final_cost)
      .def_ro("final_step_norm", &ct::ILQR::Result::final_step_norm);

  nb::class_<ct::ILQR>(m, "ILQR")
      .def(nb::init<ct::DiscreteDynamics, ct::CostModel, int, double>(),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a)
      .def(nb::init<ct::DiscreteDynamics, ct::CostModel, int, double,
                    const ct::ILQR::Options&>(),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a, "options"_a)
      .def("set_input_bounds",
           [](ct::ILQR& self, const ct::Vector& lb, const ct::Vector& ub) {
             self.SetInputBounds(lb, ub);
           })
      .def("set_state_bounds",
           [](ct::ILQR& self, const ct::Vector& lb, const ct::Vector& ub) {
             self.SetStateBounds(lb, ub);
           })
      .def("clear_bounds", &ct::ILQR::ClearBounds)
      .def("set_initial_guess", &ct::ILQR::SetInitialGuess)
      .def("set_constant_initial_guess",
           [](ct::ILQR& self, const ct::Vector& u) {
             self.SetConstantInitialGuess(u);
           })
      .def(
          "solve",
          [](ct::ILQR& self, const ct::Vector& x0, double t0) {
            ct::StateFeedbackPolicy policy;
            auto res = self.Solve(x0, policy, t0);
            return std::make_pair(res, policy);
          },
          "x0"_a, "t0"_a = 0.0)
      .def_prop_ro("x_trajectory", &ct::ILQR::x_trajectory)
      .def_prop_ro("u_trajectory", &ct::ILQR::u_trajectory);

  nb::class_<ct::MPC>(m, "MPC")
      .def(nb::init<ct::DiscreteDynamics, ct::CostModel, int, double>(),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a)
      .def(nb::init<ct::DiscreteDynamics, ct::CostModel, int, double,
                    const ct::ILQR::Options&>(),
           "dynamics"_a, "cost"_a, "horizon"_a, "dt"_a, "options"_a)
      .def(
          "reset",
          [](ct::MPC& self, const ct::Vector& u_init) { self.Reset(u_init); },
          "u_init"_a = ct::Vector{})
      .def("step",
           [](ct::MPC& self, double t_now, const ct::Vector& x_now) {
             ct::Vector u0(self.solver().nu());
             auto res = self.Step(t_now, x_now, u0);
             return std::make_pair(u0, res);
           })
      .def_prop_ro("solver", nb::overload_cast<>(&ct::MPC::solver),
                   nb::rv_policy::reference_internal)
      .def_prop_ro("policy", &ct::MPC::policy,
                   nb::rv_policy::reference_internal);

  nb::class_<ct::ExtendedKalmanFilter>(m, "ExtendedKalmanFilter")
      .def(
          "__init__",
          [](ct::ExtendedKalmanFilter* self, ct::DiscreteDynamics dyn, int ny,
             PyMeasFn h_fn, const ct::Matrix& Q, const ct::Matrix& R,
             const ct::Vector& x0, const ct::Matrix& P0) {
            new (self) ct::ExtendedKalmanFilter(
                std::move(dyn), ny,
                [h_fn = std::move(h_fn), ny](
                    double t, const ct::ConstVectorRef& x, ct::VectorRef y) {
                  ct::Vector out = h_fn(t, ct::Vector(x));
                  ct::detail::CheckSize(out, ny, "python h_fn output");
                  y = out;
                },
                Q, R, x0, P0);
          },
          "dynamics"_a, "ny"_a, "h_fn"_a, "Q"_a, "R"_a, "x0"_a, "P0"_a)
      .def("predict", [](ct::ExtendedKalmanFilter& self, double t,
                         const ct::Vector& u) { return self.Predict(t, u); })
      .def("try_update", &ct::ExtendedKalmanFilter::TryUpdate)
      .def("update", [](ct::ExtendedKalmanFilter& self, double t,
                        const ct::Vector& y) { return self.Update(t, y); })
      .def_prop_ro("state", &ct::ExtendedKalmanFilter::state)
      .def_prop_ro("covariance", &ct::ExtendedKalmanFilter::covariance);

  nb::class_<ct::UnscentedKalmanFilter>(m, "UnscentedKalmanFilter")
      .def(
          "__init__",
          [](ct::UnscentedKalmanFilter* self, ct::DiscreteDynamics dyn, int ny,
             PyMeasFn h_fn, const ct::Matrix& Q, const ct::Matrix& R,
             const ct::Vector& x0, const ct::Matrix& P0) {
            new (self) ct::UnscentedKalmanFilter(
                std::move(dyn), ny,
                [h_fn = std::move(h_fn), ny](
                    double t, const ct::ConstVectorRef& x, ct::VectorRef y) {
                  ct::Vector out = h_fn(t, ct::Vector(x));
                  ct::detail::CheckSize(out, ny, "python h_fn output");
                  y = out;
                },
                Q, R, x0, P0);
          },
          "dynamics"_a, "ny"_a, "h_fn"_a, "Q"_a, "R"_a, "x0"_a, "P0"_a)
      .def("predict", [](ct::UnscentedKalmanFilter& self, double t,
                         const ct::Vector& u) { return self.Predict(t, u); })
      .def("try_update", &ct::UnscentedKalmanFilter::TryUpdate)
      .def("update", [](ct::UnscentedKalmanFilter& self, double t,
                        const ct::Vector& y) { return self.Update(t, y); })
      .def_prop_ro("state", &ct::UnscentedKalmanFilter::state)
      .def_prop_ro("covariance", &ct::UnscentedKalmanFilter::covariance);

  nb::class_<ct::SteadyStateKalmanFilter>(m, "SteadyStateKalmanFilter")
      .def(nb::init<const ct::Matrix&, const ct::Matrix&, const ct::Matrix&,
                    const ct::Matrix&, const ct::Matrix&, const ct::Vector&>(),
           "A"_a, "B"_a, "C"_a, "Q"_a, "R"_a, "x0"_a)
      .def("predict", [](ct::SteadyStateKalmanFilter& self,
                         const ct::Vector& u) { return self.Predict(u); })
      .def("update", [](ct::SteadyStateKalmanFilter& self,
                        const ct::Vector& y) { return self.Update(y); })
      .def_prop_ro("state", &ct::SteadyStateKalmanFilter::state)
      .def_prop_ro("covariance", &ct::SteadyStateKalmanFilter::covariance)
      .def_prop_ro("gain", &ct::SteadyStateKalmanFilter::gain);

#ifdef CT_USE_MUJOCO
  m.attr("HAS_MUJOCO") = true;
  nb::class_<ct::MuJoCoDynamics>(m, "MuJoCoDynamics")
      .def_static("from_xml_string", &ct::MuJoCoDynamics::FromXmlString)
      .def_static("from_xml_path", &ct::MuJoCoDynamics::FromXmlPath)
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
