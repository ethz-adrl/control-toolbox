#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "ct/ct.hpp"
#include "quadrotor_model.hpp"

namespace {

using Clock = std::chrono::steady_clock;
namespace qr = ct_bench::quadrotor;

constexpr double kDt = 0.025;
constexpr int kN = 240;
constexpr int kH = 40;
constexpr double kT1 = 2.7;
constexpr double kT2 = 2.6;

std::pair<double, double> Quintic(double tau) {
  tau = std::clamp(tau, 0.0, 1.0);
  const double t2 = tau * tau;
  const double t3 = t2 * tau;
  const double t4 = t3 * tau;
  const double t5 = t4 * tau;
  return {10.0 * t3 - 15.0 * t4 + 6.0 * t5, 30.0 * t2 - 60.0 * t3 + 30.0 * t4};
}

ct::Vector QuadRef(double t) {
  ct::Vector x = ct::Vector::Zero(qr::kStateDim);
  if (t <= 3.0) {
    const auto [s, ds] = Quintic(t / kT1);
    x(1) = 5.0 * s;
    x(7) = (t < kT1) ? (5.0 * ds / kT1) : 0.0;
  } else {
    const auto [s, ds] = Quintic((t - 3.0) / kT2);
    x(1) = 5.0 - 4.0 * s;
    x(5) = 0.5 * std::numbers::pi * s;
    if (t < 3.0 + kT2) {
      x(7) = -4.0 * ds / kT2;
      x(11) = 0.5 * std::numbers::pi * ds / kT2;
    }
  }
  return x;
}

struct Metrics {
  double leg1_py = 0.0;
  double final_px = 0.0;
  double final_py = 0.0;
  double final_pz = 0.0;
  double final_psi = 0.0;
  double final_vel_norm = 0.0;
  double cost = 0.0;
  double min_fz = 1e9;
  double max_fz = -1e9;
  double max_mx = 0.0;
  double max_my = 0.0;
  double max_mz = 0.0;
};

Metrics EvaluateTrajectory(const std::vector<ct::Vector>& xs,
                           const std::vector<ct::Vector>& us,
                           const ct::Matrix& Q, const ct::Matrix& R,
                           const ct::Matrix& Qf, const ct::Vector& u_hover) {
  Metrics m;
  for (int k = 0; k <= kN; ++k) {
    const auto idx = static_cast<std::size_t>(k);
    const ct::Vector dx = xs[idx] - QuadRef(k * kDt);
    if (k < kN) {
      const ct::Vector du = us[idx] - u_hover;
      m.cost += 0.5 * dx.dot(Q * dx) + 0.5 * du.dot(R * du);
      m.min_fz = std::min(m.min_fz, us[idx](0));
      m.max_fz = std::max(m.max_fz, us[idx](0));
      m.max_mx = std::max(m.max_mx, std::abs(us[idx](1)));
      m.max_my = std::max(m.max_my, std::abs(us[idx](2)));
      m.max_mz = std::max(m.max_mz, std::abs(us[idx](3)));
    } else {
      m.cost += 0.5 * dx.dot(Qf * dx);
    }
  }
  m.leg1_py = xs[120](1);
  const auto& xf = xs[static_cast<std::size_t>(kN)];
  m.final_px = xf(0);
  m.final_py = xf(1);
  m.final_pz = xf(2);
  m.final_psi = xf(5);
  m.final_vel_norm = xf.segment<3>(6).norm();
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

  ct::Matrix Q = ct::Matrix::Zero(qr::kStateDim, qr::kStateDim);
  Q.diagonal() << 50.0, 50.0, 50.0, 2.0, 2.0, 50.0, 8.0, 8.0, 8.0, 0.5, 0.5,
      2.0;
  ct::Matrix R = ct::Matrix::Zero(qr::kControlDim, qr::kControlDim);
  R.diagonal() << 0.05, 5.0, 5.0, 5.0;
  ct::Matrix Qf = ct::Matrix::Zero(qr::kStateDim, qr::kStateDim);
  Qf.diagonal() << 1000.0, 1000.0, 1000.0, 100.0, 100.0, 1000.0, 100.0, 100.0,
      100.0, 10.0, 10.0, 50.0;

  ct::Vector x0 = ct::Vector::Zero(qr::kStateDim);
  ct::Vector u_hover(qr::kControlDim);
  u_hover << qr::kFHover, 0.0, 0.0, 0.0;

  ct::Vector u_lb(qr::kControlDim);
  ct::Vector u_ub(qr::kControlDim);
  u_lb << 4.0 * qr::kFSatMin, -0.08, -0.08, -0.05;
  u_ub << 4.0 * qr::kFSatMax, 0.08, 0.08, 0.05;

  std::vector<ct::Vector> x_refs_full(static_cast<std::size_t>(kN + 1));
  std::vector<ct::Vector> u_refs_full(static_cast<std::size_t>(kN), u_hover);
  for (int k = 0; k <= kN; ++k) {
    x_refs_full[static_cast<std::size_t>(k)] = QuadRef(k * kDt);
  }

  ct::RK4Integrator rk4_fd(qr::kStateDim, qr::kControlDim, qr::QuadrotorOde);
  ct::DiscreteDynamics dyn_fd = rk4_fd.AsDiscreteDynamics(kDt, 1);

  ct::RK4Integrator rk4_var(qr::kStateDim, qr::kControlDim, qr::QuadrotorOde,
                            qr::QuadrotorJacobian);
  ct::DiscreteDynamics dyn_var = rk4_var.AsDiscreteDynamics(kDt, 1);

  std::vector<Row> rows;

  auto run_ilqr = [&](const std::string& name, const ct::DiscreteDynamics& dyn,
                      ct::LQOCSolver::Backend backend, bool bounded,
                      bool hpipm_warm = true) {
    const auto ts0 = Clock::now();
    ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf);
    cost.SetTrajectoryReference(x_refs_full, u_refs_full);
    ct::ILQR::Options opts;
    opts.max_iterations = 40;
    opts.cost_tolerance = 1e-7;
    opts.qp_backend = backend;
    opts.hpipm_warm_start = hpipm_warm;
    ct::ILQR ilqr(dyn, cost, kN, kDt, opts);
    ilqr.SetConstantInitialGuess(u_hover);
    if (bounded) {
      ilqr.SetInputBounds(u_lb, u_ub);
    }
    ct::StateFeedbackPolicy policy;
    const auto ts1 = Clock::now();

    const auto t0 = Clock::now();
    const auto res = ilqr.Solve(x0, policy, 0.0);
    const auto t1 = Clock::now();

    Row row;
    row.name = name;
    row.bounded = bounded;
    row.converged = res.converged;
    row.iters = res.iterations;
    row.setup_ms = std::chrono::duration<double, std::milli>(ts1 - ts0).count();
    row.solve_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    row.m = EvaluateTrajectory(ilqr.x_trajectory(), ilqr.u_trajectory(), Q, R,
                               Qf, u_hover);
    rows.push_back(row);
  };

  auto run_mpc = [&](const std::string& name, const ct::DiscreteDynamics& dyn,
                     ct::LQOCSolver::Backend backend, bool bounded,
                     bool hpipm_warm = true) {
    const auto ts0 = Clock::now();
    const ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf);
    ct::ILQR::Options opts;
    opts.max_iterations = 8;
    opts.cost_tolerance = 1e-6;
    opts.qp_backend = backend;
    opts.hpipm_warm_start = hpipm_warm;
    ct::MPC mpc(dyn, cost, kH, kDt, opts);
    if (bounded) {
      mpc.solver().SetInputBounds(u_lb, u_ub);
    }
    mpc.Reset(u_hover);
    std::vector<ct::Vector> xr(static_cast<std::size_t>(kH + 1));
    std::vector<ct::Vector> ur(static_cast<std::size_t>(kH), u_hover);
    const auto ts1 = Clock::now();

    std::vector<ct::Vector> xs_cl{x0};
    std::vector<ct::Vector> us_cl;
    us_cl.reserve(static_cast<std::size_t>(kN));
    ct::Vector x = x0;
    ct::Vector u0(qr::kControlDim);
    ct::Vector xn(qr::kStateDim);
    int total_iters = 0;
    double solve_ms = 0.0;

    for (int k = 0; k < kN; ++k) {
      for (int j = 0; j <= kH; ++j) {
        xr[static_cast<std::size_t>(j)] = QuadRef((k + j) * kDt);
      }
      mpc.solver().cost_model().SetTrajectoryReference(xr, ur);
      const auto t0 = Clock::now();
      const auto res = mpc.Step(k * kDt, x, u0);
      const auto t1 = Clock::now();
      solve_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
      total_iters += res.iterations;
      rk4_var.Step(k * kDt, kDt, x, u0, xn, 2);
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
    row.m = EvaluateTrajectory(xs_cl, us_cl, Q, R, Qf, u_hover);
    rows.push_back(row);
  };

  auto run_gnms = [&](const std::string& name, const ct::DiscreteDynamics& dyn,
                      ct::LQOCSolver::Backend backend, bool bounded,
                      bool hpipm_warm = true) {
    const auto ts0 = Clock::now();
    ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf);
    cost.SetTrajectoryReference(x_refs_full, u_refs_full);
    auto opts = ct::GNMS::Options::Offline();
    opts.max_iterations = 40;
    opts.cost_tolerance = 1e-7;
    opts.qp_backend = backend;
    opts.hpipm_warm_start = hpipm_warm;
    ct::GNMS gnms(dyn, cost, kN, kDt, opts);
    std::vector<ct::Vector> u_init(static_cast<std::size_t>(kN), u_hover);
    gnms.SetControlInitialGuess(x0, u_init, 0.0);
    if (bounded) {
      gnms.SetInputBounds(u_lb, u_ub);
    }
    ct::StateFeedbackPolicy policy;
    const auto ts1 = Clock::now();

    const auto t0 = Clock::now();
    const auto res = gnms.Solve(x0, policy, 0.0);
    const auto t1 = Clock::now();

    Row row;
    row.name = name;
    row.bounded = bounded;
    row.converged = res.converged;
    row.iters = res.iterations;
    row.setup_ms = std::chrono::duration<double, std::milli>(ts1 - ts0).count();
    row.solve_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    row.m = EvaluateTrajectory(gnms.x_trajectory(), gnms.u_trajectory(), Q, R,
                               Qf, u_hover);
    rows.push_back(row);
  };

  auto run_gnms_mpc = [&](const std::string& name,
                          const ct::DiscreteDynamics& dyn,
                          ct::LQOCSolver::Backend backend, bool bounded,
                          bool hpipm_warm = true) {
    const auto ts0 = Clock::now();
    const ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf);
    auto opts = ct::GNMS::Options::Mpc();
    opts.max_iterations = 8;
    opts.cost_tolerance = 1e-6;
    opts.qp_backend = backend;
    opts.hpipm_warm_start = hpipm_warm;
    ct::GnmsMPC mpc(dyn, cost, kH, kDt, opts);
    if (bounded) {
      mpc.solver().SetInputBounds(u_lb, u_ub);
    }
    mpc.Reset(u_hover);
    std::vector<ct::Vector> xr(static_cast<std::size_t>(kH + 1));
    std::vector<ct::Vector> ur(static_cast<std::size_t>(kH), u_hover);
    const auto ts1 = Clock::now();

    std::vector<ct::Vector> xs_cl{x0};
    std::vector<ct::Vector> us_cl;
    us_cl.reserve(static_cast<std::size_t>(kN));
    ct::Vector x = x0;
    ct::Vector u0(qr::kControlDim);
    ct::Vector xn(qr::kStateDim);
    int total_iters = 0;
    double solve_ms = 0.0;

    for (int k = 0; k < kN; ++k) {
      for (int j = 0; j <= kH; ++j) {
        xr[static_cast<std::size_t>(j)] = QuadRef((k + j) * kDt);
      }
      mpc.solver().cost_model().SetTrajectoryReference(xr, ur);
      const auto t0 = Clock::now();
      const auto res = mpc.Step(k * kDt, x, u0);
      const auto t1 = Clock::now();
      solve_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
      total_iters += res.iterations;
      rk4_var.Step(k * kDt, kDt, x, u0, xn, 2);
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
    row.m = EvaluateTrajectory(xs_cl, us_cl, Q, R, Qf, u_hover);
    rows.push_back(row);
  };

  run_ilqr("iLQR (FD-RK4, Riccati)", dyn_fd, ct::LQOCSolver::Backend::kRiccati,
           false);
  run_ilqr("iLQR (Analytic RK4-Var, Riccati)", dyn_var,
           ct::LQOCSolver::Backend::kRiccati, false);
  run_ilqr("iLQR (Analytic RK4-Var, BoxRiccati bounded)", dyn_var,
           ct::LQOCSolver::Backend::kBoxRiccati, true);
  run_gnms("GNMS (Analytic RK4-Var, BoxRiccati bounded)", dyn_var,
           ct::LQOCSolver::Backend::kBoxRiccati, true);
  if (ct::LQOCSolver::HasHpipmSupport()) {
    run_ilqr("iLQR (FD-RK4, HPIPM bounded)", dyn_fd,
             ct::LQOCSolver::Backend::kHpipm, true, true);
    run_ilqr("iLQR (Analytic RK4-Var, HPIPM bounded cold)", dyn_var,
             ct::LQOCSolver::Backend::kHpipm, true, false);
    run_ilqr("iLQR (Analytic RK4-Var, HPIPM bounded warm)", dyn_var,
             ct::LQOCSolver::Backend::kHpipm, true, true);
    run_gnms("GNMS (Analytic RK4-Var, HPIPM bounded warm)", dyn_var,
             ct::LQOCSolver::Backend::kHpipm, true, true);
  }
  run_mpc("MPC (H=40, Analytic RK4-Var, Riccati)", dyn_var,
          ct::LQOCSolver::Backend::kRiccati, false);
  run_mpc("MPC (H=40, Analytic RK4-Var, BoxRiccati bounded)", dyn_var,
          ct::LQOCSolver::Backend::kBoxRiccati, true);
  run_gnms_mpc("GnmsMPC (H=40, Analytic RK4-Var, BoxRiccati bounded)", dyn_var,
               ct::LQOCSolver::Backend::kBoxRiccati, true);
  if (ct::LQOCSolver::HasHpipmSupport()) {
    run_mpc("MPC (H=40, Analytic RK4-Var, HPIPM bounded cold)", dyn_var,
            ct::LQOCSolver::Backend::kHpipm, true, false);
    run_mpc("MPC (H=40, Analytic RK4-Var, HPIPM bounded warm)", dyn_var,
            ct::LQOCSolver::Backend::kHpipm, true, true);
    run_gnms_mpc("GnmsMPC (H=40, Analytic RK4-Var, HPIPM bounded warm)",
                 dyn_var, ct::LQOCSolver::Backend::kHpipm, true, true);
  }

  bool ok = true;
  for (const auto& r : rows) {
    std::cout << std::fixed << std::setprecision(2) << "[" << r.name
              << "] bnd=" << r.bounded << " conv=" << r.converged
              << " iters=" << r.iters << " setup_ms=" << r.setup_ms
              << " solve_ms=" << r.solve_ms << std::setprecision(4)
              << " leg1_py=" << r.m.leg1_py << " final=(" << r.m.final_px << ","
              << r.m.final_py << "," << r.m.final_pz << ",psi=" << r.m.final_psi
              << ") |v_f|=" << r.m.final_vel_norm
              << " cost=" << std::setprecision(2) << r.m.cost << "\n";
    if (!r.converged || std::abs(r.m.leg1_py - 5.0) > 0.05 ||
        std::abs(r.m.final_py - 1.0) > 0.02 ||
        std::abs(r.m.final_psi - 0.5 * std::numbers::pi) > 0.02) {
      ok = false;
    }
    if (r.bounded && (r.m.max_mx > 0.08 + 1e-4 || r.m.max_my > 0.08 + 1e-4 ||
                      r.m.max_mz > 0.05 + 1e-4)) {
      ok = false;
    }
  }

  if (!csv_path.empty()) {
    std::ofstream out(csv_path);
    out << "name,bounded,converged,iters,setup_ms,solve_ms,leg1_py,final_px,"
           "final_py,final_pz,final_psi,final_vel_norm,cost,min_fz,max_fz,"
           "max_mx,max_my,max_mz\n";
    for (const auto& r : rows) {
      out << "\"" << r.name << "\"," << r.bounded << "," << r.converged << ","
          << r.iters << "," << r.setup_ms << "," << r.solve_ms << ","
          << r.m.leg1_py << "," << r.m.final_px << "," << r.m.final_py << ","
          << r.m.final_pz << "," << r.m.final_psi << "," << r.m.final_vel_norm
          << "," << r.m.cost << "," << r.m.min_fz << "," << r.m.max_fz << ","
          << r.m.max_mx << "," << r.m.max_my << "," << r.m.max_mz << "\n";
    }
  }

  return ok ? 0 : 1;
}
