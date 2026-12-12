#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "ct/ct.hpp"

namespace ct {
namespace {

TEST(NumericsTest, Rk4AchievesFourthOrderAccuracy) {
  RK4Integrator rk4(1, 1,
                    [](double t, const ConstVectorRef& x, const ConstVectorRef&,
                       VectorRef xd) { xd(0) = -2.0 * x(0) + std::cos(t); });

  const double T = 1.0;
  const double x_exact =
      0.6 * std::exp(-2.0 * T) + 0.4 * std::cos(T) + 0.2 * std::sin(T);

  auto eval_err = [&](int steps) {
    Vector x = Vector::Ones(1);
    Vector u = Vector::Zero(1);
    Vector x_next = Vector::Zero(1);
    rk4.Step(0.0, T, x, u, x_next, steps);
    return std::abs(x_next(0) - x_exact);
  };

  const double err_10 = eval_err(10);
  const double err_20 = eval_err(20);
  EXPECT_LT(err_20, 1e-6);
  EXPECT_GT(err_10 / err_20, 14.0);
}

TEST(NumericsTest, FiniteDiffLinearizerSecondOrderAndMultiOutput) {
  FiniteDiffLinearizer fd(2, 1, 3, 1e-6);
  auto fn = [](double, const ConstVectorRef& x, const ConstVectorRef& u,
               VectorRef y) {
    y(0) = std::sin(x(0)) + x(1) * u(0);
    y(1) = std::exp(x(1)) - x(0) * x(0);
    y(2) = u(0) * u(0) + 3.0 * x(0) - 2.0 * x(1);
  };

  Vector x(2);
  x << 0.7, -0.4;
  Vector u(1);
  u << 1.3;
  Matrix A(3, 2), B(3, 1);
  fd.Linearize(fn, 0.0, x, u, A, B);

  Matrix A_exact(3, 2);
  A_exact << std::cos(x(0)), u(0), -2.0 * x(0), std::exp(x(1)), 3.0, -2.0;
  Matrix B_exact(3, 1);
  B_exact << x(1), 0.0, 2.0 * u(0);

  EXPECT_LT((A - A_exact).cwiseAbs().maxCoeff(), 1e-9);
  EXPECT_LT((B - B_exact).cwiseAbs().maxCoeff(), 1e-9);
}

TEST(NumericsTest, DareHandlesSingularDelaySystemAndRandomSystems) {
  Matrix A(3, 3);
  A << 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0;
  Matrix B(3, 1);
  B << 0.0, 0.0, 1.0;
  Matrix Q = Matrix::Identity(3, 3);
  Matrix R = Matrix::Identity(1, 1) * 0.25;

  LqrResult res = Dlqr(A, B, Q, R);
  ASSERT_TRUE(res.converged);
  Matrix H = R + B.transpose() * res.P * B;
  Matrix BT_P_A = B.transpose() * res.P * A;
  Matrix ric_res = Q + A.transpose() * res.P * A -
                   BT_P_A.transpose() * H.llt().solve(BT_P_A) - res.P;
  EXPECT_LT(ric_res.cwiseAbs().maxCoeff(), 1e-11);

  std::mt19937 rng(42);
  std::normal_distribution<double> dist(0.0, 0.4);
  const int nx = 6, nu = 3;
  Matrix Ac(nx, nx), Bc(nx, nu);
  for (int i = 0; i < nx; ++i) {
    for (int j = 0; j < nx; ++j) Ac(i, j) = dist(rng);
    for (int j = 0; j < nu; ++j) Bc(i, j) = dist(rng);
  }
  for (int i = 0; i < nx - 1; ++i) Ac(i, i + 1) += 1.0;
  for (int j = 0; j < nu; ++j) Bc(nx - 1 - j, j) += 1.0;

  Matrix Qc = Matrix::Identity(nx, nx) * 2.0;
  Matrix Rc = Matrix::Identity(nu, nu) * 0.5;
  LqrResult cres = Lqr(Ac, Bc, Qc, Rc);
  ASSERT_TRUE(cres.converged);
  Matrix c_res = Ac.transpose() * cres.P + cres.P * Ac -
                 cres.P * Bc * Rc.llt().solve(Bc.transpose() * cres.P) + Qc;
  EXPECT_LT(c_res.cwiseAbs().maxCoeff(), 1e-8);
}

TEST(NumericsTest, LqocStateBoundsAndGeneralConstraintsKkt) {
#ifdef CT_USE_HPIPM
  const int nx = 2;
  const int nu = 1;
  const int N = 12;
  const int ng = 1;

  LQOCProblem prob;
  prob.Resize(nx, nu, N, ng);
  Matrix A(2, 2);
  A << 1.0, 0.1, 0.0, 1.0;
  Matrix B(2, 1);
  B << 0.005, 0.1;

  for (int k = 0; k < N; ++k) {
    prob.A[k] = A;
    prob.B[k] = B;
    prob.b[k] << 0.0, 0.02;
    prob.Q[k] = Matrix::Identity(2, 2);
    prob.R[k] = Matrix::Constant(1, 1, 0.1);
    prob.q[k] << -1.0, 0.0;
  }
  prob.Q[N] = Matrix::Identity(2, 2) * 5.0;
  prob.q[N] << -2.0, 0.0;

  prob.has_x_bounds = true;
  for (int k = 1; k <= N; ++k) {
    prob.dx_lb[k] << -10.0, -10.0;
    prob.dx_ub[k] << 0.12, 10.0;
  }
  prob.has_general_constraints = true;
  for (int k = 0; k < N; ++k) {
    prob.C[k] << 0.0, 1.0;
    prob.D[k] << 0.5;
    prob.d_lb[k] << -0.25;
    prob.d_ub[k] << 0.25;
  }
  prob.C[N] << 0.0, 1.0;
  prob.D[N] << 0.0;
  prob.d_lb[N] << -0.25;
  prob.d_ub[N] << 0.25;

  LQOCSolver solver;
  LQOCProblem::Solution sol;
  ASSERT_TRUE(solver.Solve(prob, sol));

  for (int k = 1; k <= N; ++k) {
    EXPECT_LE(sol.dx[k](0), 0.12 + 1e-6);
    if (k < N) {
      double g = (prob.C[k] * sol.dx[k] + prob.D[k] * sol.du[k])(0);
      EXPECT_GE(g, -0.25 - 1e-6);
      EXPECT_LE(g, 0.25 + 1e-6);
      Vector dx_next = A * sol.dx[k] + B * sol.du[k] + prob.b[k];
      EXPECT_LT((sol.dx[k + 1] - dx_next).norm(), 1e-9);
    }
  }
#endif
}

TEST(NumericsTest, IlqrCustomNonlinearCostAndStateBounds) {
  const double dt = 0.05;
  const int N = 35;
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef xd) {
                      xd(0) = x(1);
                      xd(1) = u(0) - 0.1 * x(1);
                    });
  auto dyn = rk4.AsDiscreteDynamics(dt, 1);

  CostModel custom_cost = CostModel::Custom(
      2, 1,
      [](double, const ConstVectorRef& x, const ConstVectorRef& u) {
        return 5.0 * (x(0) * x(0) + 0.5 * std::pow(x(0), 4)) +
               0.5 * x(1) * x(1) + 0.05 * u(0) * u(0);
      },
      [](double, const ConstVectorRef& x) {
        return 25.0 * x(0) * x(0) + 5.0 * x(1) * x(1);
      });

  ILQR ilqr(dyn, custom_cost, N, dt);
  Vector x0(2);
  x0 << 1.2, 0.0;
  StateFeedbackPolicy policy;
  auto res = ilqr.Solve(x0, policy);
  EXPECT_TRUE(res.converged);
  EXPECT_LT(res.final_cost, 0.3 * res.initial_cost);
  EXPECT_LT(ilqr.x_trajectory().back().norm(), 0.05);

#ifdef CT_USE_HPIPM
  ILQR::Options box_opts;
  box_opts.qp_backend = LQOCSolver::Backend::kHpipm;
  ILQR bounded_ilqr(dyn, custom_cost, N, dt, box_opts);
  bounded_ilqr.SetStateBounds((Vector(2) << -2.0, -0.9).finished(),
                              (Vector(2) << 2.0, 0.9).finished());
  auto res_b = bounded_ilqr.Solve(x0, policy);
  EXPECT_LT(res_b.final_cost, res_b.initial_cost);
  for (size_t k = 1; k < bounded_ilqr.x_trajectory().size(); ++k) {
    EXPECT_GE(bounded_ilqr.x_trajectory()[k](1), -0.9 - 1e-4);
    EXPECT_LE(bounded_ilqr.x_trajectory()[k](1), 0.9 + 1e-4);
  }
#endif
}

TEST(NumericsTest, EkfAndUkfNonlinearPolarTracking) {
  const double dt = 0.05;
  Matrix A = Matrix::Identity(4, 4);
  A(0, 2) = dt;
  A(1, 3) = dt;
  DiscreteDynamics dyn(
      4, 1,
      [A](double, const ConstVectorRef& x, const ConstVectorRef&,
          VectorRef xn) { xn = A * x; },
      [A](double, const ConstVectorRef&, const ConstVectorRef&, MatrixRef Ao,
          MatrixRef Bo) {
        Ao = A;
        Bo.setZero();
      });

  auto polar_meas = [](double, const ConstVectorRef& x, VectorRef y) {
    y(0) = std::hypot(x(0), x(1));
    y(1) = std::atan2(x(1), x(0));
  };

  Matrix Q = Matrix::Identity(4, 4) * 1e-4;
  Matrix R = (Matrix(2, 2) << 1e-3, 0.0, 0.0, 1e-3).finished();
  Matrix P0 = Matrix::Identity(4, 4) * 0.1;
  Vector x_true(4);
  x_true << 2.0, 1.5, 0.4, -0.3;
  Vector x0(4);
  x0 << 2.3, 1.2, 0.2, -0.1;

  ExtendedKalmanFilter ekf(dyn, 2, polar_meas, Q, R, x0, P0);
  UnscentedKalmanFilter ukf(dyn, 2, polar_meas, Q, R, x0, P0);

  Vector u = Vector::Zero(1);
  Vector y(2);
  Vector x_next(4);
  for (int k = 0; k < 40; ++k) {
    const double t = k * dt;
    dyn.Evaluate(t, x_true, u, x_next);
    x_true = x_next;
    polar_meas(t + dt, x_true, y);

    ekf.Predict(t, u);
    ekf.Update(t + dt, y);
    ukf.Predict(t, u);
    ukf.Update(t + dt, y);
  }
  EXPECT_LT((ekf.state() - x_true).norm(), 0.05);
  EXPECT_LT((ukf.state() - x_true).norm(), 0.05);
}

TEST(NumericsTest, PidAntiWindupPreventsRunaway) {
  PID::Parameters p;
  p.kp = 2.0;
  p.ki = 10.0;
  p.kd = 0.0;
  p.u_min = -1.0;
  p.u_max = 1.0;
  p.anti_windup = true;
  PID pid(p);
  pid.SetSetpoint(10.0);

  for (int k = 0; k < 200; ++k) {
    double u = pid.Compute(0.0, 0.0, 0.01);
    EXPECT_DOUBLE_EQ(u, 1.0);
  }
  EXPECT_LT(pid.integral_error(), 0.2);
}

}  // namespace
}  // namespace ct
