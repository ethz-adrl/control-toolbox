#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "ct/ct.hpp"

namespace {

using Clock = std::chrono::steady_clock;

// Stiff nonlinear damped Duffing oscillator / compliant joint:
//   q_dot = v
//   v_dot = -k * q - beta * q^3 - d * v + u
// With k = 5000 (omega_n ~ 70.7 rad/s), explicit RK4 at dt = 0.05 s (h*omega
// ~ 2.83) crosses its linear stability limit for substeps=1, whereas
// Semi-Implicit Euler requires more damping/smaller steps and Implicit Backward
// Euler stays A-stable.
constexpr double kStiffK = 5000.0;
constexpr double kDuffingBeta = 200.0;
constexpr double kDamping = 4.0;

void StiffOscillatorOde(double /*t*/, const ct::ConstVectorRef& x,
                        const ct::ConstVectorRef& u, ct::VectorRef dx) {
  const double q = x(0);
  const double v = x(1);
  dx(0) = v;
  dx(1) = -kStiffK * q - kDuffingBeta * q * q * q - kDamping * v + u(0);
}

void StiffOscillatorJac(double /*t*/, const ct::ConstVectorRef& x,
                        const ct::ConstVectorRef& /*u*/, ct::MatrixRef Ac,
                        ct::MatrixRef Bc) {
  const double q = x(0);
  Ac(0, 0) = 0.0;
  Ac(0, 1) = 1.0;
  Ac(1, 0) = -kStiffK - 3.0 * kDuffingBeta * q * q;
  Ac(1, 1) = -kDamping;
  Bc(0, 0) = 0.0;
  Bc(1, 0) = 1.0;
}

struct ResultRow {
  std::string name;
  bool stable = false;
  bool converged = false;
  int iters = 0;
  double eval_ms = 0.0;
  double lin_ms = 0.0;
  double ilqr_ms = 0.0;
  double final_norm = 0.0;
};

}  // namespace

int main() {
  ct::RK4Integrator rk4_var(2, 1, StiffOscillatorOde, StiffOscillatorJac);
  ct::SemiImplicitEulerIntegrator sym_var(1, 1, 1, StiffOscillatorOde,
                                          StiffOscillatorJac, true);
  ct::ImplicitEulerIntegrator imp_var(2, 1, StiffOscillatorOde,
                                      StiffOscillatorJac);

  auto benchmark_case = [&](const std::string& label,
                            const ct::DiscreteDynamics& dyn, double dt,
                            int horizon) {
    // Rollout stability & timing check (zero input from q = 0.25)
    ct::Vector x = ct::Vector::Zero(2);
    x << 0.25, 0.0;
    const ct::Vector u_zero = ct::Vector::Zero(1);
    ct::Vector xn(2);
    const auto t0 = Clock::now();
    bool stable = true;
    for (int k = 0; k < 200; ++k) {
      dyn.Evaluate(0.0, x, u_zero, xn);
      x = xn;
      if (!x.allFinite() || x.norm() > 1e3) {
        stable = false;
        break;
      }
    }
    const double eval_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - t0).count();

    ct::Matrix A(2, 2);
    ct::Matrix B(2, 1);
    ct::Vector x_lin(2);
    x_lin << 0.2, -0.4;
    const auto tl0 = Clock::now();
    for (int k = 0; k < 200; ++k) {
      dyn.Linearize(0.0, x_lin, u_zero, A, B);
    }
    const double lin_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - tl0).count();

    ct::Matrix Q = ct::Matrix::Zero(2, 2);
    Q.diagonal() << 100.0, 1.0;
    ct::Matrix R = ct::Matrix::Identity(1, 1) * 1e-3;
    const ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Q * 10.0);
    ct::ILQR::Options opts;
    opts.max_iterations = 25;
    opts.cost_tolerance = 1e-6;
    ct::ILQR ilqr(dyn, cost, horizon, dt, opts);
    ct::StateFeedbackPolicy policy;
    ct::Vector x0(2);
    x0 << 0.25, 0.0;
    bool conv = false;
    int iters = 0;
    double final_norm = std::numeric_limits<double>::infinity();
    const auto ti0 = Clock::now();
    if (stable) {
      try {
        const auto res = ilqr.Solve(x0, policy, 0.0);
        conv = res.converged;
        iters = res.iterations;
        final_norm = ilqr.x_trajectory().back().norm();
      } catch (const std::exception&) {
        conv = false;
      }
    }
    const double ilqr_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - ti0).count();

    return ResultRow{.name = label,
                     .stable = stable,
                     .converged = conv,
                     .iters = iters,
                     .eval_ms = eval_ms,
                     .lin_ms = lin_ms,
                     .ilqr_ms = ilqr_ms,
                     .final_norm = final_norm};
  };

  // Moderate step dt = 0.005 s (N = 100, T = 0.5 s): all 3 integrators stable.
  // Stiff step dt = 0.05 s (N = 25, T = 1.0 s): h*omega_n ~ 2.83 exceeds
  // explicit RK4(substeps=1) and Semi-Implicit(substeps=1) stability, while
  // RK4(substeps=4) and ImplicitEuler(substeps=1) remain stable and converge.
  std::vector<ResultRow> rows;
  rows.push_back(benchmark_case("dt=0.005 RK4 (sub=1)",
                                rk4_var.AsDiscreteDynamics(0.005, 1), 0.005,
                                100));
  rows.push_back(benchmark_case("dt=0.005 SemiImplicit (sub=1)",
                                sym_var.AsDiscreteDynamics(0.005, 1), 0.005,
                                100));
  rows.push_back(benchmark_case("dt=0.005 ImplicitEuler (sub=1)",
                                imp_var.AsDiscreteDynamics(0.005, 1), 0.005,
                                100));
  rows.push_back(benchmark_case("dt=0.05  RK4 (sub=1, beyond limit)",
                                rk4_var.AsDiscreteDynamics(0.05, 1), 0.05, 20));
  rows.push_back(benchmark_case("dt=0.05  SemiImplicit (sub=1)",
                                sym_var.AsDiscreteDynamics(0.05, 1), 0.05, 20));
  rows.push_back(benchmark_case("dt=0.05  RK4 (sub=4)",
                                rk4_var.AsDiscreteDynamics(0.05, 4), 0.05, 20));
  rows.push_back(benchmark_case("dt=0.05  ImplicitEuler (sub=1)",
                                imp_var.AsDiscreteDynamics(0.05, 1), 0.05, 20));

  for (const auto& r : rows) {
    std::cout << std::fixed << std::setprecision(3) << "[" << std::left
              << std::setw(32) << r.name << "] stable=" << r.stable
              << " conv=" << r.converged << " iters=" << std::setw(2) << r.iters
              << " eval200_ms=" << std::setw(6) << r.eval_ms
              << " lin200_ms=" << std::setw(6) << r.lin_ms
              << " ilqr_ms=" << std::setw(6) << r.ilqr_ms
              << " |x_N|=" << std::setprecision(5) << r.final_norm << "\n";
  }

  // Verify expected stability & convergence guarantees:
  // rows[0..2] (dt=0.005) and rows[5..6] (dt=0.05 RK4x4 & ImplicitEulerx1)
  const bool ok = rows[0].stable && rows[0].converged && rows[1].stable &&
                  rows[1].converged && rows[2].stable && rows[2].converged &&
                  !rows[3].stable && rows[5].stable && rows[5].converged &&
                  rows[6].stable && rows[6].converged &&
                  rows[6].final_norm < 0.05;
  return ok ? 0 : 1;
}
