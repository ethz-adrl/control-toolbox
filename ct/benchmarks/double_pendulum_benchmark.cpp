#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>

#include "ct/ct.hpp"

namespace {

using Clock = std::chrono::steady_clock;

// Drake AcrobotParams adapted to upright origin q = [0, 0] with full 2-DOF
// actuation: x = [q1, q2, qd1, qd2]^T, u = [tau1, tau2]^T.
constexpr double kM1 = 1.0;
constexpr double kM2 = 1.0;
constexpr double kL1 = 1.0;
constexpr double kLc1 = 0.5;
constexpr double kLc2 = 1.0;
constexpr double kIc1 = 0.083;
constexpr double kIc2 = 0.33;
constexpr double kG = 9.81;
constexpr double kB1 = 0.1;
constexpr double kB2 = 0.1;

constexpr double kI1 = kIc1 + kM1 * kLc1 * kLc1;
constexpr double kI2 = kIc2 + kM2 * kLc2 * kLc2;
constexpr double kD1 = kI1 + kI2 + kM2 * kL1 * kL1;
constexpr double kD2 = kM2 * kL1 * kLc2;

constexpr double kT = 2.0;
constexpr double kDt = 0.0025;
constexpr int kN = 800;
constexpr int kMpcHorizon = 40;
constexpr double kF0 = 1.0;
constexpr double kF1 = 5.5;
constexpr double kQ0 = 0.1;
constexpr double kAmp = 1.0;

ct::Vector ChirpRef(double t) {
  double phi = 0.0;
  double dphi = 0.0;
  if (t <= 0.0) {
    dphi = 2.0 * std::numbers::pi * kF0;
  } else if (t <= kT) {
    phi = 2.0 * std::numbers::pi * (kF0 * t + 0.5 * (kF1 - kF0) / kT * t * t);
    dphi = 2.0 * std::numbers::pi * (kF0 + (kF1 - kF0) / kT * t);
  } else {
    const double phi_end =
        2.0 * std::numbers::pi * (kF0 * kT + 0.5 * (kF1 - kF0) * kT);
    dphi = 2.0 * std::numbers::pi * kF1;
    phi = phi_end + dphi * (t - kT);
  }
  const double qr = kQ0 + kAmp * std::sin(phi);
  const double qdr = kAmp * std::cos(phi) * dphi;
  ct::Vector r(4);
  r << qr, qr, qdr, qdr;
  return r;
}

void PendulumOde(double /*t*/, const ct::ConstVectorRef& x,
                 const ct::ConstVectorRef& u, ct::VectorRef dx) {
  const double q1 = x(0);
  const double q2 = x(1);
  const double qd1 = x(2);
  const double qd2 = x(3);
  const double c2 = std::cos(q2);
  const double s2 = std::sin(q2);
  const double m11 = kD1 + 2.0 * kD2 * c2;
  const double m12 = kI2 + kD2 * c2;
  const double m22 = kI2;
  const double c1_qd = -2.0 * kD2 * s2 * qd1 * qd2 - kD2 * s2 * qd2 * qd2;
  const double c2_qd = kD2 * s2 * qd1 * qd1;
  const double g1 = -(kM1 * kLc1 + kM2 * kL1) * kG * std::sin(q1) -
                    kM2 * kG * kLc2 * std::sin(q1 + q2);
  const double g2 = -kM2 * kG * kLc2 * std::sin(q1 + q2);
  const double rhs1 = u(0) - c1_qd - g1 - kB1 * qd1;
  const double rhs2 = u(1) - c2_qd - g2 - kB2 * qd2;
  const double det = m11 * m22 - m12 * m12;
  dx(0) = qd1;
  dx(1) = qd2;
  dx(2) = (m22 * rhs1 - m12 * rhs2) / det;
  dx(3) = (-m12 * rhs1 + m11 * rhs2) / det;
}

struct Metrics {
  double rmse_q1 = 0.0;
  double rmse_q2 = 0.0;
  double rmse_q1_steady = 0.0;
  double rmse_q2_steady = 0.0;
  double max_err_steady = 0.0;
  double max_u1 = 0.0;
  double max_u2 = 0.0;
  double cost = 0.0;
};

Metrics EvaluateTrajectory(const std::vector<ct::Vector>& xs,
                           const std::vector<ct::Vector>& us,
                           const ct::Matrix& Q, const ct::Matrix& R,
                           const ct::Matrix& Qf) {
  Metrics m;
  double s1 = 0.0;
  double s2 = 0.0;
  double s1_st = 0.0;
  double s2_st = 0.0;
  int n_st = 0;
  const int idx_steady = static_cast<int>(std::llround(0.1 / kDt));
  for (int k = 0; k <= kN; ++k) {
    const ct::Vector dx = xs[static_cast<std::size_t>(k)] - ChirpRef(k * kDt);
    const double e1 = dx(0);
    const double e2 = dx(1);
    s1 += e1 * e1;
    s2 += e2 * e2;
    if (k >= idx_steady) {
      s1_st += e1 * e1;
      s2_st += e2 * e2;
      m.max_err_steady =
          std::max({m.max_err_steady, std::abs(e1), std::abs(e2)});
      ++n_st;
    }
    if (k < kN) {
      const auto ku = static_cast<std::size_t>(k);
      m.cost += 0.5 * dx.dot(Q * dx) + 0.5 * us[ku].dot(R * us[ku]);
      m.max_u1 = std::max(m.max_u1, std::abs(us[ku](0)));
      m.max_u2 = std::max(m.max_u2, std::abs(us[ku](1)));
    } else {
      m.cost += 0.5 * dx.dot(Qf * dx);
    }
  }
  m.rmse_q1 = std::sqrt(s1 / static_cast<double>(kN + 1));
  m.rmse_q2 = std::sqrt(s2 / static_cast<double>(kN + 1));
  if (n_st > 0) {
    m.rmse_q1_steady = std::sqrt(s1_st / static_cast<double>(n_st));
    m.rmse_q2_steady = std::sqrt(s2_st / static_cast<double>(n_st));
  }
  return m;
}

struct Row {
  std::string name;
  bool bounded = false;
  bool converged = false;
  int iters = 0;
  double setup_ms = 0.0;
  double solve_ms = 0.0;
  Metrics m;
};

}  // namespace

int main(int argc, char** argv) {
  std::string csv_path;
  for (int i = 1; i + 1 < argc; ++i) {
    if (std::string(argv[i]) == "--csv") {
      csv_path = argv[i + 1];
    }
  }

  ct::Matrix Q = ct::Matrix::Zero(4, 4);
  Q.diagonal() << 1e4, 1e4, 50.0, 50.0;
  ct::Matrix R = ct::Matrix::Identity(2, 2) * 1e-8;
  ct::Matrix Qf = Q * 5.0;

  ct::Vector x0(4);
  x0 << kQ0, kQ0, 0.0, 0.0;
  ct::Vector u_lb(2);
  ct::Vector u_ub(2);
  u_lb << -10000.0, -5000.0;
  u_ub << 10000.0, 5000.0;

  std::vector<ct::Vector> x_refs_full(static_cast<std::size_t>(kN + 1));
  std::vector<ct::Vector> u_refs_full(static_cast<std::size_t>(kN),
                                      ct::Vector::Zero(2));
  for (int k = 0; k <= kN; ++k) {
    x_refs_full[static_cast<std::size_t>(k)] = ChirpRef(k * kDt);
  }

  ct::RK4Integrator rk4(4, 2, PendulumOde);
  ct::DiscreteDynamics dyn = rk4.AsDiscreteDynamics(kDt, 1);

  std::vector<Row> rows;

  auto run_ilqr = [&](const std::string& name, ct::LQOCSolver::Backend backend,
                      bool bounded, bool hpipm_warm = true) {
    const auto ts0 = Clock::now();
    ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf);
    cost.SetTrajectoryReference(x_refs_full, u_refs_full);
    ct::ILQR::Options opts;
    opts.max_iterations = 40;
    opts.cost_tolerance = 1e-6;
    opts.qp_backend = backend;
    opts.hpipm_warm_start = hpipm_warm;
    ct::ILQR solver(dyn, cost, kN, kDt, opts);
    if (bounded) {
      solver.SetInputBounds(u_lb, u_ub);
    }
    ct::StateFeedbackPolicy policy;
    const auto ts1 = Clock::now();

    const auto t0 = Clock::now();
    const auto res = solver.Solve(x0, policy, 0.0);
    const auto t1 = Clock::now();

    Row row;
    row.name = name;
    row.bounded = bounded;
    row.converged = res.converged;
    row.iters = res.iterations;
    row.setup_ms = std::chrono::duration<double, std::milli>(ts1 - ts0).count();
    row.solve_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    row.m = EvaluateTrajectory(solver.x_trajectory(), solver.u_trajectory(), Q,
                               R, Qf);
    rows.push_back(row);
  };

  auto run_mpc = [&](const std::string& name, ct::LQOCSolver::Backend backend,
                     bool bounded, bool hpipm_warm = true) {
    const auto ts0 = Clock::now();
    const ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf);
    ct::ILQR::Options opts;
    opts.max_iterations = 15;
    opts.cost_tolerance = 1e-6;
    opts.qp_backend = backend;
    opts.hpipm_warm_start = hpipm_warm;
    ct::MPC mpc(dyn, cost, kMpcHorizon, kDt, opts);
    if (bounded) {
      mpc.solver().SetInputBounds(u_lb, u_ub);
    }
    mpc.Reset(ct::Vector::Zero(2));
    std::vector<ct::Vector> xr(static_cast<std::size_t>(kMpcHorizon + 1));
    std::vector<ct::Vector> ur(static_cast<std::size_t>(kMpcHorizon),
                               ct::Vector::Zero(2));
    const auto ts1 = Clock::now();

    std::vector<ct::Vector> xs_cl{x0};
    std::vector<ct::Vector> us_cl;
    us_cl.reserve(static_cast<std::size_t>(kN));
    ct::Vector x = x0;
    ct::Vector u0(2);
    ct::Vector xn(4);
    int total_iters = 0;
    double solve_ms = 0.0;

    for (int k = 0; k < kN; ++k) {
      for (int j = 0; j <= kMpcHorizon; ++j) {
        xr[static_cast<std::size_t>(j)] = ChirpRef((k + j) * kDt);
      }
      mpc.solver().cost_model().SetTrajectoryReference(xr, ur);
      const auto t0 = Clock::now();
      const auto res = mpc.Step(k * kDt, x, u0);
      const auto t1 = Clock::now();
      solve_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
      total_iters += res.iterations;
      dyn.Evaluate(k * kDt, x, u0, xn);
      x = xn;
      xs_cl.push_back(x);
      us_cl.push_back(u0);
    }

    Row row;
    row.name = name;
    row.bounded = bounded;
    row.converged = true;
    row.iters = total_iters;
    row.setup_ms = std::chrono::duration<double, std::milli>(ts1 - ts0).count();
    row.solve_ms = solve_ms;
    row.m = EvaluateTrajectory(xs_cl, us_cl, Q, R, Qf);
    rows.push_back(row);
  };

  auto run_gnms = [&](const std::string& name, ct::LQOCSolver::Backend backend,
                      bool bounded, bool hpipm_warm = true) {
    const auto ts0 = Clock::now();
    ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf);
    cost.SetTrajectoryReference(x_refs_full, u_refs_full);
    auto opts = ct::GNMS::Options::Offline();
    opts.max_iterations = 40;
    opts.cost_tolerance = 1e-6;
    opts.qp_backend = backend;
    opts.hpipm_warm_start = hpipm_warm;
    ct::GNMS solver(dyn, cost, kN, kDt, opts);
    if (bounded) {
      solver.SetInputBounds(u_lb, u_ub);
    }
    solver.SetInitialGuess(x_refs_full, u_refs_full);
    ct::StateFeedbackPolicy policy;
    const auto ts1 = Clock::now();

    const auto t0 = Clock::now();
    const auto res = solver.Solve(x0, policy, 0.0);
    const auto t1 = Clock::now();

    Row row;
    row.name = name;
    row.bounded = bounded;
    row.converged = res.converged;
    row.iters = res.iterations;
    row.setup_ms = std::chrono::duration<double, std::milli>(ts1 - ts0).count();
    row.solve_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    row.m = EvaluateTrajectory(solver.x_trajectory(), solver.u_trajectory(), Q,
                               R, Qf);
    rows.push_back(row);
  };

  auto run_gnms_mpc = [&](const std::string& name,
                          ct::LQOCSolver::Backend backend, bool bounded,
                          bool hpipm_warm = true) {
    const auto ts0 = Clock::now();
    const ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf);
    auto opts = ct::GNMS::Options::Mpc();
    opts.max_iterations = 15;
    opts.cost_tolerance = 1e-6;
    opts.qp_backend = backend;
    opts.hpipm_warm_start = hpipm_warm;
    ct::GnmsMPC mpc(dyn, cost, kMpcHorizon, kDt, opts);
    if (bounded) {
      mpc.solver().SetInputBounds(u_lb, u_ub);
    }
    mpc.Reset(ct::Vector::Zero(2));
    std::vector<ct::Vector> xr(static_cast<std::size_t>(kMpcHorizon + 1));
    std::vector<ct::Vector> ur(static_cast<std::size_t>(kMpcHorizon),
                               ct::Vector::Zero(2));
    const auto ts1 = Clock::now();

    std::vector<ct::Vector> xs_cl{x0};
    std::vector<ct::Vector> us_cl;
    us_cl.reserve(static_cast<std::size_t>(kN));
    ct::Vector x = x0;
    ct::Vector u0(2);
    ct::Vector xn(4);
    int total_iters = 0;
    double solve_ms = 0.0;

    for (int k = 0; k < kN; ++k) {
      for (int j = 0; j <= kMpcHorizon; ++j) {
        xr[static_cast<std::size_t>(j)] = ChirpRef((k + j) * kDt);
      }
      mpc.solver().cost_model().SetTrajectoryReference(xr, ur);
      const auto t0 = Clock::now();
      const auto res = mpc.Step(k * kDt, x, u0);
      const auto t1 = Clock::now();
      solve_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
      total_iters += res.iterations;
      dyn.Evaluate(k * kDt, x, u0, xn);
      x = xn;
      xs_cl.push_back(x);
      us_cl.push_back(u0);
    }

    Row row;
    row.name = name;
    row.bounded = bounded;
    row.converged = true;
    row.iters = total_iters;
    row.setup_ms = std::chrono::duration<double, std::milli>(ts1 - ts0).count();
    row.solve_ms = solve_ms;
    row.m = EvaluateTrajectory(xs_cl, us_cl, Q, R, Qf);
    rows.push_back(row);
  };

  run_ilqr("iLQR Riccati", ct::LQOCSolver::Backend::kRiccati, false);
  run_ilqr("iLQR BoxRiccati (bounded)", ct::LQOCSolver::Backend::kBoxRiccati,
           true);
  run_gnms("GNMS BoxRiccati (bounded)", ct::LQOCSolver::Backend::kBoxRiccati,
           true);
  if (ct::LQOCSolver::HasHpipmSupport()) {
    run_ilqr("iLQR HPIPM (unconstrained)", ct::LQOCSolver::Backend::kHpipm,
             false, true);
    run_ilqr("iLQR HPIPM (bounded, cold)", ct::LQOCSolver::Backend::kHpipm,
             true, false);
    run_ilqr("iLQR HPIPM (bounded, warm)", ct::LQOCSolver::Backend::kHpipm,
             true, true);
    run_gnms("GNMS HPIPM (bounded, warm)", ct::LQOCSolver::Backend::kHpipm,
             true, true);
  }
  run_mpc("MPC (H=40) Riccati", ct::LQOCSolver::Backend::kRiccati, false);
  run_mpc("MPC (H=40) BoxRiccati (bounded)",
          ct::LQOCSolver::Backend::kBoxRiccati, true);
  run_gnms_mpc("GnmsMPC (H=40) BoxRiccati (bounded)",
               ct::LQOCSolver::Backend::kBoxRiccati, true);
  if (ct::LQOCSolver::HasHpipmSupport()) {
    run_mpc("MPC (H=40) HPIPM (bounded, cold)", ct::LQOCSolver::Backend::kHpipm,
            true, false);
    run_mpc("MPC (H=40) HPIPM (bounded, warm)", ct::LQOCSolver::Backend::kHpipm,
            true, true);
    run_gnms_mpc("GnmsMPC (H=40) HPIPM (bounded, warm)",
                 ct::LQOCSolver::Backend::kHpipm, true, true);
  }

  bool ok = true;
  for (const auto& r : rows) {
    std::cout << std::fixed << std::setprecision(3) << "[" << r.name << "] "
              << "bnd=" << r.bounded << " conv=" << r.converged
              << " iters=" << r.iters << " setup_ms=" << r.setup_ms
              << " solve_ms=" << r.solve_ms << std::setprecision(6)
              << " rmse_st=[" << r.m.rmse_q1_steady << "," << r.m.rmse_q2_steady
              << "] max_u=[" << std::setprecision(1) << r.m.max_u1 << ","
              << r.m.max_u2 << "] cost=" << r.m.cost << "\n";
    if (!r.converged || r.m.rmse_q1_steady > 0.01 ||
        r.m.rmse_q2_steady > 0.01) {
      ok = false;
    }
    if (r.bounded &&
        (r.m.max_u1 > 10000.0 + 1e-3 || r.m.max_u2 > 5000.0 + 1e-3)) {
      ok = false;
    }
  }

  if (!csv_path.empty()) {
    std::ofstream out(csv_path);
    out << "name,bounded,converged,iters,setup_ms,solve_ms,rmse_q1,rmse_q2,"
           "rmse_q1_steady,rmse_q2_steady,max_err_steady,max_u1,max_u2,cost\n";
    for (const auto& r : rows) {
      out << "\"" << r.name << "\"," << r.bounded << "," << r.converged << ","
          << r.iters << "," << r.setup_ms << "," << r.solve_ms << ","
          << r.m.rmse_q1 << "," << r.m.rmse_q2 << "," << r.m.rmse_q1_steady
          << "," << r.m.rmse_q2_steady << "," << r.m.max_err_steady << ","
          << r.m.max_u1 << "," << r.m.max_u2 << "," << r.m.cost << "\n";
    }
  }

  return ok ? 0 : 1;
}
