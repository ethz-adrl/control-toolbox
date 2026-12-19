#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include "ct/ct.hpp"
#include "quadrotor_model.hpp"

namespace {

struct ModeCfg {
  std::string name;
  ct::GNMS::GlobalizationMode mode;
  int soc_steps;
};

struct BenchResult {
  std::string problem;
  std::string mode;
  bool converged;
  int iters;
  std::int64_t ode_evals;
  double time_ms;
  double final_def;
  double final_cost;
};

}  // namespace

int main() {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const std::vector<ModeCfg> modes = {
      {"L1Merit", ct::GNMS::GlobalizationMode::kL1Merit, 0},
      {"Funnel(noSOC)", ct::GNMS::GlobalizationMode::kFunnel, 0},
      {"Funnel+SOC(1)", ct::GNMS::GlobalizationMode::kFunnel, 1},
  };

  std::vector<BenchResult> results;
  bool all_ok = true;

  auto run_suite = [&](const std::string& name, auto&& setup_fn,
                       bool expect_funnel_conv) {
    for (const auto& mc : modes) {
      std::atomic<std::int64_t> evals{0};
      ct::DiscreteDynamics dyn;
      ct::CostModel cost;
      int horizon = 0;
      double dt = 0.0;
      ct::Vector x0;
      ct::GNMS gnms;
      setup_fn(evals, dyn, cost, horizon, dt, x0, gnms, mc);
      evals.store(0);
      ct::StateFeedbackPolicy pol(dyn.nx(), dyn.nu(), horizon);
      const auto t0 = std::chrono::steady_clock::now();
      const auto res = gnms.Solve(x0, pol);
      const double ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
      results.push_back({name, mc.name, res.converged, res.iterations,
                         evals.load(), ms, res.final_defect_l1,
                         res.final_cost});
      if (expect_funnel_conv &&
          mc.mode == ct::GNMS::GlobalizationMode::kFunnel &&
          mc.soc_steps == 1 && !res.converged) {
        all_ok = false;
      }
    }
  };

  // 1. Cart-Pole Swing-Up
  run_suite(
      "Cart-Pole Swing-Up",
      [kInf](std::atomic<std::int64_t>& cnt, ct::DiscreteDynamics& dyn,
             ct::CostModel& cost, int& N, double& dt, ct::Vector& x0,
             ct::GNMS& gnms, const ModeCfg& mc) {
        N = 60;
        dt = 0.05;
        constexpr double mc_mass = 1.0, mp = 0.3, l = 0.5, g = 9.81;
        ct::RK4Integrator rk4(
            4, 1,
            [&](double, const ct::ConstVectorRef& x,
                const ct::ConstVectorRef& u, ct::VectorRef dx) {
              cnt.fetch_add(1, std::memory_order_relaxed);
              const double th = x(1), xd = x(2), thd = x(3), f = u(0);
              const double s = std::sin(th), c = std::cos(th);
              const double denom = mc_mass + mp * s * s;
              dx(0) = xd;
              dx(1) = thd;
              dx(2) = (f + mp * s * (l * thd * thd + g * c)) / denom;
              dx(3) = (-f * c - mp * l * thd * thd * c * s -
                       (mc_mass + mp) * g * s) /
                      (l * denom);
            });
        dyn = rk4.AsDiscreteDynamics(dt, 2);
        ct::Vector x_goal(4);
        x_goal << 0.0, std::numbers::pi, 0.0, 0.0;
        x0 = ct::Vector::Zero(4);
        ct::Matrix Q = ct::Matrix::Zero(4, 4);
        Q.diagonal() << 1.0, 2.0, 0.1, 0.1;
        ct::Matrix R = ct::Matrix::Identity(1, 1) * 0.05;
        ct::Matrix Qf = ct::Matrix::Zero(4, 4);
        Qf.diagonal() << 80.0, 200.0, 20.0, 20.0;
        cost = ct::CostModel::Composite(4, 1);
        cost.AddStageTerm(ct::CostTerm::Quadratic(
            Q, R, x_goal, ct::Vector::Zero(1), ct::Matrix(), Qf));
        cost.AddTerminalTerm(ct::CostTerm::Quadratic(
            Q, R, x_goal, ct::Vector::Zero(1), ct::Matrix(), Qf));
        ct::Vector x_lb(4), x_ub(4);
        x_lb << -2.0, -kInf, -kInf, -kInf;
        x_ub << 2.0, kInf, kInf, kInf;
        cost.AddStageTerm(
            ct::CostTerm::StateBarrier(x_lb, x_ub, 50.0, 0.1, 0.05));

        const auto n_sz = static_cast<std::size_t>(N);
        std::vector<ct::Vector> xi(n_sz + 1, ct::Vector::Zero(4));
        for (std::size_t k = 0; k <= n_sz; ++k) {
          xi[k](1) = std::numbers::pi * static_cast<double>(k) / N;
        }
        auto opts = ct::GNMS::Options::Offline();
        opts.max_iterations = 80;
        opts.defect_tolerance = 1e-5;
        opts.globalization = mc.mode;
        opts.max_soc_steps = mc.soc_steps;
        opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                              ? ct::LQOCSolver::Backend::kHpipm
                              : ct::LQOCSolver::Backend::kBoxRiccati;
        gnms.Configure(dyn, cost, N, dt, opts);
        gnms.SetInputBounds(ct::Vector::Constant(1, -12.0),
                            ct::Vector::Constant(1, 12.0));
        gnms.SetInitialGuess(
            xi, std::vector<ct::Vector>(n_sz, ct::Vector::Zero(1)));
      },
      true);

  // 2. Acrobot Swing-Up
  run_suite(
      "Acrobot Swing-Up",
      [](std::atomic<std::int64_t>& cnt, ct::DiscreteDynamics& dyn,
         ct::CostModel& cost, int& N, double& dt, ct::Vector& x0,
         ct::GNMS& gnms, const ModeCfg& mc) {
        N = 80;
        dt = 0.04;
        ct::RK4Integrator rk4(
            4, 1,
            [&](double, const ct::ConstVectorRef& x,
                const ct::ConstVectorRef& u, ct::VectorRef dx) {
              cnt.fetch_add(1, std::memory_order_relaxed);
              const double m1 = 1.0, m2 = 1.0, l1 = 1.0, lc1 = 0.5, lc2 = 0.5;
              const double I1 = 0.083, I2 = 0.33, g = 9.81;
              const double q1 = x(0), q2 = x(1), q1d = x(2), q2d = x(3);
              const double c2 = std::cos(q2), s2 = std::sin(q2);
              const double d11 =
                  m1 * lc1 * lc1 +
                  m2 * (l1 * l1 + lc2 * lc2 + 2 * l1 * lc2 * c2) + I1 + I2;
              const double d12 = m2 * (lc2 * lc2 + l1 * lc2 * c2) + I2;
              const double d22 = m2 * lc2 * lc2 + I2;
              const double h1 = -m2 * l1 * lc2 * s2 * q2d * q2d -
                                2 * m2 * l1 * lc2 * s2 * q2d * q1d;
              const double h2 = m2 * l1 * lc2 * s2 * q1d * q1d;
              const double phi2 = m2 * lc2 * g * std::sin(q1 + q2);
              const double phi1 =
                  (m1 * lc1 + m2 * l1) * g * std::sin(q1) + phi2;
              const double det = d11 * d22 - d12 * d12;
              const double rhs1 = -h1 - phi1 - 0.05 * q1d;
              const double rhs2 = u(0) - h2 - phi2 - 0.05 * q2d;
              dx(0) = q1d;
              dx(1) = q2d;
              dx(2) = (d22 * rhs1 - d12 * rhs2) / det;
              dx(3) = (-d12 * rhs1 + d11 * rhs2) / det;
            });
        dyn = rk4.AsDiscreteDynamics(dt, 2);
        ct::Vector x_goal(4);
        x_goal << std::numbers::pi, 0.0, 0.0, 0.0;
        x0 = ct::Vector::Zero(4);
        ct::Matrix Q = ct::Matrix::Zero(4, 4);
        Q.diagonal() << 0.5, 0.5, 0.05, 0.05;
        ct::Matrix R = ct::Matrix::Identity(1, 1) * 0.02;
        ct::Matrix Qf = ct::Matrix::Zero(4, 4);
        Qf.diagonal() << 150.0, 150.0, 30.0, 30.0;
        cost = ct::CostModel::Quadratic(Q, R, Qf, x_goal);

        const auto n_sz = static_cast<std::size_t>(N);
        std::vector<ct::Vector> xi(n_sz + 1, ct::Vector::Zero(4));
        for (std::size_t k = 0; k <= n_sz; ++k) {
          xi[k](0) = std::numbers::pi * static_cast<double>(k) / N;
        }
        auto opts = ct::GNMS::Options::Offline();
        opts.max_iterations = 100;
        opts.defect_tolerance = 1e-5;
        opts.globalization = mc.mode;
        opts.max_soc_steps = mc.soc_steps;
        opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                              ? ct::LQOCSolver::Backend::kHpipm
                              : ct::LQOCSolver::Backend::kBoxRiccati;
        gnms.Configure(dyn, cost, N, dt, opts);
        gnms.SetInputBounds(ct::Vector::Constant(1, -10.0),
                            ct::Vector::Constant(1, 10.0));
        gnms.SetInitialGuess(
            xi, std::vector<ct::Vector>(n_sz, ct::Vector::Zero(1)));
      },
      true);

  // 3. Unicycle Curved Obstacle Avoidance (general path constraints require
  // HPIPM)
  if (ct::LQOCSolver::HasHpipmSupport()) {
    run_suite(
        "Unicycle Obstacle",
        [](std::atomic<std::int64_t>& cnt, ct::DiscreteDynamics& dyn,
           ct::CostModel& cost, int& N, double& dt, ct::Vector& x0,
           ct::GNMS& gnms, const ModeCfg& mc) {
          N = 50;
          dt = 0.08;
          ct::RK4Integrator rk4(
              4, 2,
              [&](double, const ct::ConstVectorRef& x,
                  const ct::ConstVectorRef& u, ct::VectorRef dx) {
                cnt.fetch_add(1, std::memory_order_relaxed);
                dx(0) = x(3) * std::cos(x(2));
                dx(1) = x(3) * std::sin(x(2));
                dx(2) = u(1);
                dx(3) = u(0);
              });
          dyn = rk4.AsDiscreteDynamics(dt, 2);
          x0 = ct::Vector::Zero(4);
          ct::Vector x_goal(4);
          x_goal << 4.0, 0.0, 0.0, 0.0;
          ct::Matrix Q = ct::Matrix::Zero(4, 4);
          Q.diagonal() << 1.0, 1.0, 0.1, 0.1;
          ct::Matrix R = ct::Matrix::Identity(2, 2) * 0.1;
          ct::Matrix Qf = ct::Matrix::Zero(4, 4);
          Qf.diagonal() << 100.0, 100.0, 40.0, 40.0;
          cost = ct::CostModel::Quadratic(Q, R, Qf, x_goal);

          const auto n_sz = static_cast<std::size_t>(N);
          std::vector<ct::Vector> xi(n_sz + 1, ct::Vector::Zero(4));
          for (std::size_t k = 0; k <= n_sz; ++k) {
            const double s = static_cast<double>(k) / N;
            xi[k](0) = 4.0 * s;
            xi[k](1) = 0.9 * std::sin(std::numbers::pi * s);
            xi[k](3) = 1.0;
          }
          auto opts = ct::GNMS::Options::Offline();
          opts.max_iterations = 80;
          opts.defect_tolerance = 1e-5;
          opts.constraint_tolerance = 1e-3;
          opts.globalization = mc.mode;
          opts.max_soc_steps = mc.soc_steps;
          opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                                ? ct::LQOCSolver::Backend::kHpipm
                                : ct::LQOCSolver::Backend::kBoxRiccati;
          gnms.Configure(dyn, cost, N, dt, opts);
          ct::Vector u_lb(2), u_ub(2);
          u_lb << -3.0, -2.5;
          u_ub << 3.0, 2.5;
          gnms.SetInputBounds(u_lb, u_ub);
          gnms.AddPathConstraint(
              1,
              [](double, const ct::ConstVectorRef& x, const ct::ConstVectorRef&,
                 ct::VectorRef g) {
                const double dx = x(0) - 2.0, dy = x(1) - 0.05;
                g(0) = dx * dx + dy * dy;
              },
              ct::Vector::Constant(1, 0.75 * 0.75),
              ct::Vector::Constant(1, 1e6),
              [](double, const ct::ConstVectorRef& x, const ct::ConstVectorRef&,
                 ct::MatrixRef C, ct::MatrixRef D) {
                C.setZero();
                D.setZero();
                C(0, 0) = 2.0 * (x(0) - 2.0);
                C(0, 1) = 2.0 * (x(1) - 0.05);
              });
          gnms.SetInitialGuess(
              xi, std::vector<ct::Vector>(n_sz, ct::Vector::Zero(2)));
        },
        true);
  }

  // 4. 2D Powered Rocket Soft Landing
  run_suite(
      "2D Rocket Landing",
      [kInf](std::atomic<std::int64_t>& cnt, ct::DiscreteDynamics& dyn,
             ct::CostModel& cost, int& N, double& dt, ct::Vector& x0,
             ct::GNMS& gnms, const ModeCfg& mc) {
        N = 50;
        dt = 0.08;
        ct::RK4Integrator rk4(
            6, 2,
            [&](double, const ct::ConstVectorRef& x,
                const ct::ConstVectorRef& u, ct::VectorRef dx) {
              cnt.fetch_add(1, std::memory_order_relaxed);
              const double th = x(4), T = u(0), tau = u(1);
              dx(0) = x(2);
              dx(1) = x(3);
              dx(2) = -T * std::sin(th);
              dx(3) = T * std::cos(th) - 9.81;
              dx(4) = x(5);
              dx(5) = tau / 0.5;
            });
        dyn = rk4.AsDiscreteDynamics(dt, 2);
        x0 = (ct::Vector(6) << -5.0, 8.0, 2.0, -2.5, 0.45, 0.0).finished();
        ct::Vector x_goal = ct::Vector::Zero(6);
        ct::Vector u_hov(2);
        u_hov << 9.81, 0.0;
        ct::Matrix Q = ct::Matrix::Zero(6, 6);
        Q.diagonal() << 0.5, 0.5, 0.2, 0.2, 1.0, 0.2;
        ct::Matrix R = ct::Matrix::Zero(2, 2);
        R.diagonal() << 0.05, 0.1;
        ct::Matrix Qf = ct::Matrix::Zero(6, 6);
        Qf.diagonal() << 100.0, 120.0, 60.0, 60.0, 120.0, 40.0;
        cost = ct::CostModel::Composite(6, 2);
        cost.AddStageTerm(
            ct::CostTerm::Quadratic(Q, R, x_goal, u_hov, ct::Matrix(), Qf));
        cost.AddTerminalTerm(
            ct::CostTerm::Quadratic(Q, R, x_goal, u_hov, ct::Matrix(), Qf));
        ct::Vector x_lb(6), x_ub(6);
        x_lb << -kInf, 0.0, -kInf, -kInf, -1.2, -kInf;
        x_ub << kInf, kInf, kInf, kInf, 1.2, kInf;
        cost.AddStageTerm(
            ct::CostTerm::StateBarrier(x_lb, x_ub, 40.0, 0.1, 0.05));

        const auto n_sz = static_cast<std::size_t>(N);
        std::vector<ct::Vector> xi(n_sz + 1, ct::Vector::Zero(6));
        for (std::size_t k = 0; k <= n_sz; ++k) {
          xi[k] = (1.0 - static_cast<double>(k) / N) * x0;
        }
        auto opts = ct::GNMS::Options::Offline();
        opts.max_iterations = 80;
        opts.defect_tolerance = 1e-5;
        opts.globalization = mc.mode;
        opts.max_soc_steps = mc.soc_steps;
        opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                              ? ct::LQOCSolver::Backend::kHpipm
                              : ct::LQOCSolver::Backend::kBoxRiccati;
        gnms.Configure(dyn, cost, N, dt, opts);
        ct::Vector u_lb(2), u_ub(2);
        u_lb << 1.0, -3.5;
        u_ub << 22.0, 3.5;
        gnms.SetInputBounds(u_lb, u_ub);
        gnms.SetInitialGuess(xi, std::vector<ct::Vector>(n_sz, u_hov));
      },
      true);

  // 5. Quadrotor 180deg Reorient
  run_suite(
      "Quadrotor 180 Flip",
      [](std::atomic<std::int64_t>& cnt, ct::DiscreteDynamics& dyn,
         ct::CostModel& cost, int& N, double& dt, ct::Vector& x0,
         ct::GNMS& gnms, const ModeCfg& mc) {
        N = 60;
        dt = 0.04;
        ct::RK4Integrator rk4(
            12, 4,
            [&](double t, const ct::ConstVectorRef& x,
                const ct::ConstVectorRef& u, ct::VectorRef dx) {
              cnt.fetch_add(1, std::memory_order_relaxed);
              ct_bench::quadrotor::QuadrotorOde(t, x, u, dx);
            },
            ct_bench::quadrotor::QuadrotorJacobian);
        dyn = rk4.AsDiscreteDynamics(dt, 1);
        x0 = ct::Vector::Zero(12);
        ct::Vector x_goal = ct::Vector::Zero(12);
        x_goal(0) = 3.0;
        x_goal(1) = -2.0;
        x_goal(2) = 1.5;
        x_goal(5) = std::numbers::pi;
        ct::Vector u_hov(4);
        u_hov << ct_bench::quadrotor::kFHover, 0.0, 0.0, 0.0;
        ct::Matrix Q = ct::Matrix::Identity(12, 12) * 0.5;
        Q(0, 0) = 2.0;
        Q(1, 1) = 2.0;
        Q(2, 2) = 3.0;
        Q(5, 5) = 1.5;
        ct::Matrix R = ct::Matrix::Identity(4, 4) * 0.2;
        R(0, 0) = 0.05;
        ct::Matrix Qf = ct::Matrix::Identity(12, 12) * 40.0;
        Qf(0, 0) = 80;
        Qf(1, 1) = 80;
        Qf(2, 2) = 100;
        Qf(5, 5) = 60;
        cost = ct::CostModel::Composite(12, 4);
        cost.AddStageTerm(
            ct::CostTerm::Quadratic(Q, R, x_goal, u_hov, ct::Matrix(), Qf));
        cost.AddTerminalTerm(
            ct::CostTerm::Quadratic(Q, R, x_goal, u_hov, ct::Matrix(), Qf));
        ct::Vector u_soft_lb(4), u_soft_ub(4);
        u_soft_lb << 1.5, -0.35, -0.35, -0.15;
        u_soft_ub << 12.0, 0.35, 0.35, 0.15;
        cost.AddStageTerm(ct::CostTerm::ControlBarrier(u_soft_lb, u_soft_ub,
                                                       10.0, 0.05, 0.02));

        const auto n_sz = static_cast<std::size_t>(N);
        std::vector<ct::Vector> xi(n_sz + 1, ct::Vector::Zero(12));
        for (std::size_t k = 0; k <= n_sz; ++k) {
          xi[k] = (static_cast<double>(k) / N) * x_goal;
        }
        auto opts = ct::GNMS::Options::Offline();
        opts.max_iterations = 80;
        opts.defect_tolerance = 1e-5;
        opts.globalization = mc.mode;
        opts.max_soc_steps = mc.soc_steps;
        opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                              ? ct::LQOCSolver::Backend::kHpipm
                              : ct::LQOCSolver::Backend::kBoxRiccati;
        gnms.Configure(dyn, cost, N, dt, opts);
        ct::Vector u_lb(4), u_ub(4);
        u_lb << 0.5, -0.6, -0.6, -0.3;
        u_ub << 15.0, 0.6, 0.6, 0.3;
        gnms.SetInputBounds(u_lb, u_ub);
        gnms.SetInitialGuess(xi, std::vector<ct::Vector>(n_sz, u_hov));
      },
      true);

  std::cout << std::left << std::setw(22) << "Problem" << std::setw(16)
            << "Mode" << std::setw(6) << "Conv" << std::setw(6) << "Iter"
            << std::setw(10) << "ODE_Eval" << std::setw(10) << "Time(ms)"
            << std::setw(12) << "FinalDef" << "Cost\n";
  for (const auto& r : results) {
    std::cout << std::left << std::setw(22) << r.problem << std::setw(16)
              << r.mode << std::setw(6) << (r.converged ? "YES" : "no")
              << std::setw(6) << r.iters << std::setw(10) << r.ode_evals
              << std::setw(10) << std::fixed << std::setprecision(2)
              << r.time_ms << std::setw(12) << std::scientific
              << std::setprecision(2) << r.final_def << std::fixed
              << std::setprecision(3) << r.final_cost << "\n";
  }
  return all_ok ? 0 : 1;
}
