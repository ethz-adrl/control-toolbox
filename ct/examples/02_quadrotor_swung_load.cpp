#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

#include "ct/ct.hpp"
#include "ct/models/quadrotor_with_load.hpp"

int main(int argc, char** argv) {
  std::string csv_path;
  if (argc > 2 && std::string(argv[1]) == "--csv") {
    csv_path = argv[2];
  }

  namespace ql = ct::models::quadrotor_with_load;
  const ql::Parameters params;
  constexpr double dt = 0.025;
  constexpr int N = 120;  // 3.0s agile transport
  const ct::DiscreteDynamics dyn = ql::CreateDiscreteDynamics(dt, 1, params);

  ct::Vector x0 = ct::Vector::Zero(ql::kStateDim);
  x0(2) = 1.2;

  ct::Vector x_goal = ct::Vector::Zero(ql::kStateDim);
  x_goal(0) = 2.5;
  x_goal(1) = 1.2;
  x_goal(2) = 2.0;

  ct::Vector u_hover = ct::Vector::Zero(ql::kControlDim);
  u_hover(0) = params.hover_thrust();

  ct::Matrix Q = ct::Matrix::Zero(ql::kStateDim, ql::kStateDim);
  Q.diagonal() << 10.0, 10.0, 14.0, 3.0, 3.0, 4.0, 18.0, 18.0, 1.5, 1.5, 2.0,
      0.5, 0.5, 0.5, 4.0, 4.0;
  ct::Matrix R = ct::Matrix::Zero(ql::kControlDim, ql::kControlDim);
  R.diagonal() << 0.05, 4.0, 4.0, 4.0;
  ct::Matrix Qf = ct::Matrix::Zero(ql::kStateDim, ql::kStateDim);
  Qf.diagonal() << 500.0, 500.0, 600.0, 60.0, 60.0, 60.0, 700.0, 700.0, 40.0,
      40.0, 50.0, 12.0, 12.0, 12.0, 80.0, 80.0;

  ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Qf, x_goal, u_hover);

  ct::Vector u_lb(4), u_ub(4);
  u_lb << 1.0, -0.35, -0.35, -0.25;
  u_ub << 22.0, 0.35, 0.35, 0.25;

  ct::GNMS::Options opts = ct::GnmsMPC::DefaultOptions();
  opts.max_iterations = 45;
  opts.cost_tolerance = 1e-6;
  opts.defect_tolerance = 1e-5;
  opts.num_threads = 4;
  opts.qp_backend = ct::LQOCSolver::Backend::kHpipm;

  ct::GNMS gnms(dyn, cost, N, dt, opts);
  gnms.SetInputBounds(u_lb, u_ub);
  ct::StateFeedbackPolicy policy(ql::kStateDim, ql::kControlDim, N);

  // Hover-thrust warm start
  std::vector<ct::Vector> u_init(N, u_hover);
  gnms.SetInitialGuess(std::vector<ct::Vector>(N + 1, x0), u_init);

  const auto t0 = std::chrono::steady_clock::now();
  const auto res = gnms.Solve(x0, policy);
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();

  const ct::Vector& xf = gnms.x_trajectory().back();
  const double pos_err = (xf.head<3>() - x_goal.head<3>()).norm();
  const double swing_err = xf.segment<2>(6).norm();

  if (!csv_path.empty()) {
    std::ofstream csv(csv_path);
    csv << "t,px,py,pz,phi,theta,psi,ax,ay,lx,ly,lz,fz,mx,my,mz\n";
    const auto& xt = gnms.x_trajectory();
    const auto& ut = gnms.u_trajectory();
    for (int k = 0; k <= N; ++k) {
      const Eigen::Vector3d pl = ql::PayloadPosition(xt[k], params);
      const ct::Vector uk = (k < N) ? ut[k] : u_hover;
      csv << std::setprecision(7) << k * dt << "," << xt[k](0) << ","
          << xt[k](1) << "," << xt[k](2) << "," << xt[k](3) << "," << xt[k](4)
          << "," << xt[k](5) << "," << xt[k](6) << "," << xt[k](7) << ","
          << pl(0) << "," << pl(1) << "," << pl(2) << "," << uk(0) << ","
          << uk(1) << "," << uk(2) << "," << uk(3) << "\n";
    }
  }

  std::cout << "[02_quadrotor_swung_load] converged=" << res.converged
            << ", iters=" << res.iterations << ", time=" << ms
            << " ms, final_pos_err=" << pos_err
            << " m, final_swing=" << swing_err
            << " rad, defect=" << res.final_defect_l1 << "\n";
  return (res.converged && pos_err < 0.05 && swing_err < 0.05) ? 0 : 1;
}
