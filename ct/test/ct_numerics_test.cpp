#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <Eigen/LU>

#include <atomic>
#include <cmath>
#include <mutex>
#include <random>
#include <set>
#include <thread>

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
  // #99: Verify PSD symmetric P and stabilizing closed-loop eigenvalues.
  EXPECT_LT((res.P - res.P.transpose()).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_GE(res.P.selfadjointView<Eigen::Lower>().eigenvalues().minCoeff(),
            -1e-11);
  const Eigen::VectorXcd d_eigs = (A - B * res.K).eigenvalues();
  for (Eigen::Index i = 0; i < d_eigs.size(); ++i) {
    EXPECT_LT(std::abs(d_eigs(i)), 1.0 - 1e-6);
  }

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
  EXPECT_LT((cres.P - cres.P.transpose()).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_GE(cres.P.selfadjointView<Eigen::Lower>().eigenvalues().minCoeff(),
            -1e-10);
  const Eigen::VectorXcd c_eigs = (Ac - Bc * cres.K).eigenvalues();
  for (Eigen::Index i = 0; i < c_eigs.size(); ++i) {
    EXPECT_LT(c_eigs(i).real(), -1e-6);
  }
}

TEST(NumericsTest, LqocStateBoundsAndGeneralConstraintsKkt) {
#ifndef CT_USE_HPIPM
  GTEST_SKIP() << "HPIPM backend disabled";
#else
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

  for (std::size_t k = 0; k < static_cast<std::size_t>(N); ++k) {
    prob.A[k] = A;
    prob.B[k] = B;
    prob.b[k] << 0.0, 0.02;
    prob.Q[k] = Matrix::Identity(2, 2);
    prob.R[k] = Matrix::Constant(1, 1, 0.1);
    prob.q[k] << -1.0, 0.0;
  }
  const auto N_sz = static_cast<std::size_t>(N);
  prob.Q[N_sz] = Matrix::Identity(2, 2) * 5.0;
  prob.q[N_sz] << -2.0, 0.0;

  prob.has_x_bounds = true;
  for (std::size_t k = 1; k <= N_sz; ++k) {
    prob.dx_lb[k] << -10.0, -10.0;
    prob.dx_ub[k] << 0.12, 10.0;
  }
  prob.has_general_constraints = true;
  for (std::size_t k = 0; k < N_sz; ++k) {
    prob.C[k] << 0.0, 1.0;
    prob.D[k] << 0.5;
    prob.d_lb[k] << -0.25;
    prob.d_ub[k] << 0.25;
  }
  prob.C[N_sz] << 0.0, 1.0;
  prob.D[N_sz] << 0.0;
  prob.d_lb[N_sz] << -0.25;
  prob.d_ub[N_sz] << 0.25;

  LQOCSolver solver;
  LQOCProblem::Solution sol;
  ASSERT_TRUE(solver.Solve(prob, sol));

  // #99: Check stages k = 0..N (including k=0, k=N) and lower/upper bounds.
  EXPECT_LT(sol.dx[0].norm(), 1e-12);
  const double g0 = (prob.C[0] * sol.dx[0] + prob.D[0] * sol.du[0])(0);
  EXPECT_GE(g0, -0.25 - 1e-6);
  EXPECT_LE(g0, 0.25 + 1e-6);
  for (std::size_t k = 1; k <= N_sz; ++k) {
    EXPECT_GE(sol.dx[k](0), -10.0 - 1e-6);
    EXPECT_LE(sol.dx[k](0), 0.12 + 1e-6);
    if (k < N_sz) {
      const double g = (prob.C[k] * sol.dx[k] + prob.D[k] * sol.du[k])(0);
      EXPECT_GE(g, -0.25 - 1e-6);
      EXPECT_LE(g, 0.25 + 1e-6);
      const Vector dx_next = A * sol.dx[k] + B * sol.du[k] + prob.b[k];
      EXPECT_LT((sol.dx[k + 1] - dx_next).norm(), 1e-9);
    } else {
      const double gN = (prob.C[N_sz] * sol.dx[N_sz])(0);
      EXPECT_GE(gN, -0.25 - 1e-6);
      EXPECT_LE(gN, 0.25 + 1e-6);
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

TEST(NumericsTest, CareHardCasesAndUnstabilizableRejection) {
  // Pure double integrator with tiny Q and large R (eigenvalues near j*omega).
  Matrix A(2, 2);
  A << 0.0, 1.0, 0.0, 0.0;
  Matrix B(2, 1);
  B << 0.0, 1.0;
  Matrix Q = Matrix::Identity(2, 2) * 1e-4;
  Matrix R = Matrix::Identity(1, 1) * 100.0;
  auto res = Lqr(A, B, Q, R);
  ASSERT_TRUE(res.converged);
  Matrix ric = A.transpose() * res.P + res.P * A -
               res.P * B * R.inverse() * B.transpose() * res.P + Q;
  EXPECT_LT(ric.cwiseAbs().maxCoeff(), 1e-9);

  // Lightly damped 4-state system with non-diagonal coupling and ill scaling.
  Matrix A4 = Matrix::Zero(4, 4);
  A4(0, 1) = 1.0;
  A4(1, 0) = -100.0;
  A4(1, 1) = -1e-4;
  A4(1, 2) = 10.0;
  A4(2, 3) = 1.0;
  A4(3, 2) = -25.0;
  A4(3, 3) = -1e-4;
  Matrix B4 = Matrix::Zero(4, 2);
  B4(1, 0) = 1.0;
  B4(3, 1) = 1.0;
  Matrix Q4 = Matrix::Identity(4, 4) * 0.01;
  Matrix R4 = Matrix::Identity(2, 2) * 10.0;
  auto res4 = Lqr(A4, B4, Q4, R4);
  ASSERT_TRUE(res4.converged);
  Matrix ric4 = A4.transpose() * res4.P + res4.P * A4 -
                res4.P * B4 * R4.inverse() * B4.transpose() * res4.P + Q4;
  EXPECT_LT(ric4.cwiseAbs().maxCoeff(), 1e-7);

  // Cross-term N != 0 must satisfy the coupled Riccati equation and gain.
  Matrix N4 = Matrix::Zero(4, 2);
  N4(0, 0) = 0.25;
  N4(2, 1) = -0.15;
  auto res4_n = Lqr(A4, B4, Q4, R4, N4);
  ASSERT_TRUE(res4_n.converged);
  Matrix bt_p_nt = B4.transpose() * res4_n.P + N4.transpose();
  Matrix ric4_n = A4.transpose() * res4_n.P + res4_n.P * A4 -
                  bt_p_nt.transpose() * R4.inverse() * bt_p_nt + Q4;
  EXPECT_LT(ric4_n.cwiseAbs().maxCoeff(), 1e-7);
  EXPECT_LT((res4_n.K - R4.inverse() * bt_p_nt).cwiseAbs().maxCoeff(), 1e-9);

  // Unstabilizable system: unstable mode x0' = +1*x0 has zero control
  // authority.
  Matrix Au(2, 2);
  Au << 1.0, 0.0, 0.0, -1.0;
  Matrix Bu(2, 1);
  Bu << 0.0, 1.0;
  auto unstab = Lqr(Au, Bu, Matrix::Identity(2, 2), Matrix::Identity(1, 1));
  EXPECT_FALSE(unstab.converged);

  // NaN input is rejected immediately.
  Matrix Anan = Au;
  Anan(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(
      (void)Lqr(Anan, Bu, Matrix::Identity(2, 2), Matrix::Identity(1, 1)),
      std::invalid_argument);
}

TEST(NumericsTest, CustomCostRecoversCoupledHessian) {
  DiscreteDynamics dyn(2, 1,
                       [](double, const ConstVectorRef& x,
                          const ConstVectorRef& u, VectorRef x_next) {
                         x_next(0) = x(0) + 0.1 * x(1);
                         x_next(1) = x(1) + 0.1 * u(0);
                       });

  // Strongly coupled non-diagonal stage + terminal cost.
  CostModel cost = CostModel::Custom(
      2, 1,
      [](double, const ConstVectorRef& x, const ConstVectorRef& u) {
        const double z = x(0) + 2.0 * x(1) + 0.5 * u(0);
        return 0.5 * (z * z + 0.2 * x.squaredNorm() + 0.1 * u.squaredNorm());
      },
      [](double, const ConstVectorRef& x) {
        const double e = x(0) - x(1);
        return 2.0 * (e * e + 0.5 * x.squaredNorm());
      });

  Matrix Q(2, 2), R(1, 1), P(1, 2);
  Vector q(2), r(1);
  Vector x_pt(2), u_pt(1);
  x_pt << 0.5, -0.3;
  u_pt << 0.2;
  cost.QuadraticizeStage(0, 0.0, x_pt, u_pt, Q, R, P, q, r);
  EXPECT_NEAR(Q(0, 1), 2.0, 1e-4);
  EXPECT_NEAR(Q(1, 0), 2.0, 1e-4);
  EXPECT_NEAR(P(0, 0), 0.5, 1e-4);
  EXPECT_NEAR(P(0, 1), 1.0, 1e-4);
  EXPECT_NEAR(R(0, 0), 0.35, 1e-4);

  ILQR ilqr(dyn, cost, 25, 0.1);
  StateFeedbackPolicy policy(2, 1, 25);
  Vector x0(2);
  x0 << 1.0, -0.5;
  auto res = ilqr.Solve(x0, policy, 0.0);
  EXPECT_TRUE(res.converged);
  EXPECT_LT(res.final_cost, res.initial_cost * 0.2);
}

TEST(NumericsTest, LqocValidationAndFreezeAllocations) {
  LQOCProblem prob;
  prob.Resize(2, 1, 4, 1);
  for (std::size_t k = 0; k <= 4; ++k) {
    prob.Q[k] = Matrix::Identity(2, 2);
    prob.q[k].setZero();
  }
  for (std::size_t k = 0; k < 4; ++k) {
    prob.A[k] = Matrix::Identity(2, 2);
    prob.B[k] = Vector::Unit(2, 1);
    prob.R[k] = Matrix::Identity(1, 1);
    prob.r[k].setZero();
  }

  LQOCSolver solver;
  LQOCSolver::Options opts;
  opts.freeze_allocations = true;
  solver.SetOptions(opts);
  solver.Resize(2, 1, 4, 0);

  LQOCProblem::Solution sol;
  sol.Resize(2, 1, 4);
  EXPECT_TRUE(solver.Solve(prob, sol));

  // Changing horizon while freeze_allocations=true must throw instead of
  // malloc.
  LQOCProblem bad_h;
  bad_h.Resize(2, 1, 5);
  for (std::size_t k = 0; k <= 5; ++k) bad_h.Q[k] = Matrix::Identity(2, 2);
  for (std::size_t k = 0; k < 5; ++k) {
    bad_h.A[k] = Matrix::Identity(2, 2);
    bad_h.B[k] = Vector::Unit(2, 1);
    bad_h.R[k] = Matrix::Identity(1, 1);
  }
  LQOCProblem::Solution bad_sol;
  bad_sol.Resize(2, 1, 5);
  EXPECT_THROW((void)solver.Solve(bad_h, bad_sol), std::runtime_error);

  // Inverted bounds are caught cleanly.
  prob.has_u_bounds = true;
  prob.du_lb[0](0) = 1.0;
  prob.du_ub[0](0) = -1.0;
  EXPECT_THROW((void)solver.Solve(prob, sol), std::invalid_argument);
}

TEST(NumericsTest, FilterTryUpdateAndMpcTimeChecks) {
  DiscreteDynamics dyn(2, 1,
                       [](double, const ConstVectorRef& x,
                          const ConstVectorRef& u, VectorRef x_next) {
                         x_next(0) = x(0) + 0.05 * x(1);
                         x_next(1) = x(1) + 0.05 * u(0);
                       });
  // Zero measurement matrix + zero R gives singular innovation covariance S =
  // 0.
  auto zero_h = [](double, const ConstVectorRef&, VectorRef y) { y(0) = 0.0; };
  ExtendedKalmanFilter ekf(dyn, 1, zero_h, Matrix::Identity(2, 2) * 1e-3,
                           Matrix::Zero(1, 1), Vector::Zero(2),
                           Matrix::Identity(2, 2));
  EXPECT_FALSE(ekf.TryUpdate(0.0, Vector::Zero(1)));

  // MPC preserves explicit max_iterations = 50 and rejects backwards time.
  Matrix Q = Matrix::Identity(2, 2);
  Matrix R = Matrix::Identity(1, 1) * 0.1;
  CostModel cost = CostModel::Quadratic(Q, R, Q);
  ILQR::Options mpc_opts;
  mpc_opts.max_iterations = 50;
  MPC mpc(dyn, cost, 10, 0.05, mpc_opts);
  EXPECT_EQ(mpc.solver().options().max_iterations, 50);

  Vector x0 = Vector::Ones(2);
  Vector u0 = Vector::Zero(1);
  (void)mpc.Step(0.10, x0, u0);
  EXPECT_THROW((void)mpc.Step(0.05, x0, u0), std::invalid_argument);
  mpc.Reset();
  EXPECT_NO_THROW((void)mpc.Step(0.05, x0, u0));
}

#ifdef CT_TEST_DYN_PLUGIN_PATH
TEST(NumericsTest, CLibraryDynamicsAndRk4LoadAndSolve) {
  RK4Integrator rk4 =
      RK4Integrator::FromCLibrary(2, 1, CT_TEST_DYN_PLUGIN_PATH, "ct_ode");
  DiscreteDynamics dyn = rk4.AsDiscreteDynamics(0.02, 2);

  Matrix Q = Matrix::Zero(2, 2);
  Q.diagonal() << 20.0, 2.0;
  Matrix R = Matrix::Identity(1, 1) * 0.05;
  CostModel cost = CostModel::Quadratic(Q, R, Q * 50.0);

  ILQR solver(dyn, cost, 50, 0.02);
  StateFeedbackPolicy policy;
  Vector x0(2);
  x0 << 0.8, 0.0;
  auto res = solver.Solve(x0, policy);
  EXPECT_TRUE(res.converged);
  EXPECT_LT(solver.x_trajectory().back().norm(), 0.05);

  DiscreteDynamics lin_dyn = DiscreteDynamics::FromCLibrary(
      2, 1, CT_TEST_DYN_PLUGIN_PATH, "ct_step", "ct_lin");
  EXPECT_TRUE(lin_dyn.has_analytic_jacobian());
  Vector x1(2), u1(1), xn(2);
  x1 << 0.2, -0.3;
  u1 << 0.5;
  lin_dyn.Evaluate(0.0, x1, u1, xn);
  EXPECT_NEAR(xn(0), 0.2 + 0.05 * (-0.3), 1e-12);
  Matrix A(2, 2), B(2, 1);
  lin_dyn.Linearize(0.0, x1, u1, A, B);
  EXPECT_NEAR(A(0, 1), 0.05, 1e-12);
  EXPECT_NEAR(B(1, 0), 0.05, 1e-12);

  RK4Integrator rk4_jac = RK4Integrator::FromCLibrary(
      2, 1, CT_TEST_DYN_PLUGIN_PATH, "ct_ode", "ct_ode_lin");
  EXPECT_TRUE(rk4_jac.has_analytic_jacobian());
  DiscreteDynamics var_dyn = rk4_jac.AsDiscreteDynamics(0.02, 2);
  EXPECT_TRUE(var_dyn.has_analytic_jacobian());
  DiscreteDynamics cen_dyn = rk4.AsDiscreteDynamics(
      0.02, 2, 1e-6, FiniteDiffLinearizer::Scheme::kCentral);
  Matrix A_var(2, 2), B_var(2, 1), A_cen(2, 2), B_cen(2, 1);
  Vector x_v(2), u_v(1);
  x_v << 0.4, -0.25;
  u_v << 0.6;
  var_dyn.Linearize(0.0, x_v, u_v, A_var, B_var);
  cen_dyn.Linearize(0.0, x_v, u_v, A_cen, B_cen);
  EXPECT_LT((A_var - A_cen).cwiseAbs().maxCoeff(), 1e-9);
  EXPECT_LT((B_var - B_cen).cwiseAbs().maxCoeff(), 1e-9);

  SemiImplicitEulerIntegrator sym_lib =
      SemiImplicitEulerIntegrator::FromCLibrary(
          1, 1, 1, CT_TEST_DYN_PLUGIN_PATH, "ct_ode", "ct_ode_lin", true);
  DiscreteDynamics sym_dyn = sym_lib.AsDiscreteDynamics(0.02, 2);
  EXPECT_TRUE(sym_dyn.has_analytic_jacobian());
  Matrix A_sym(2, 2), B_sym(2, 1), A_sym_fd(2, 2), B_sym_fd(2, 1);
  sym_dyn.Linearize(0.0, x_v, u_v, A_sym, B_sym);
  SemiImplicitEulerIntegrator::FromCLibrary(1, 1, 1, CT_TEST_DYN_PLUGIN_PATH,
                                            "ct_ode", "", true)
      .AsDiscreteDynamics(0.02, 2, 1e-6, FiniteDiffLinearizer::Scheme::kCentral)
      .Linearize(0.0, x_v, u_v, A_sym_fd, B_sym_fd);
  EXPECT_LT((A_sym - A_sym_fd).cwiseAbs().maxCoeff(), 1e-9);
  EXPECT_LT((B_sym - B_sym_fd).cwiseAbs().maxCoeff(), 1e-9);

  ImplicitEulerIntegrator imp_lib = ImplicitEulerIntegrator::FromCLibrary(
      2, 1, CT_TEST_DYN_PLUGIN_PATH, "ct_ode", "ct_ode_lin");
  DiscreteDynamics imp_dyn = imp_lib.AsDiscreteDynamics(0.02, 2);
  EXPECT_TRUE(imp_dyn.has_analytic_jacobian());
  Vector xn_imp(2);
  imp_dyn.Evaluate(0.0, x_v, u_v, xn_imp);
  EXPECT_TRUE(xn_imp.allFinite());

  EXPECT_THROW((void)RK4Integrator::FromCLibrary(2, 1, "/nonexistent.so"),
               std::runtime_error);
  EXPECT_THROW((void)RK4Integrator::FromCLibrary(2, 1, CT_TEST_DYN_PLUGIN_PATH,
                                                 "missing_symbol"),
               std::runtime_error);
}
#endif

TEST(NumericsTest, LinearOscillatorOneOuterIteration) {
  const int nx = 2;
  const int nu = 1;
  const int N = 100;
  const double dt = 0.02;
  const double wn = 2.0;
  const double zeta = 0.05;

  RK4Integrator rk4(nx, nu,
                    [wn, zeta](double, const ConstVectorRef& x,
                               const ConstVectorRef& u, VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = -(wn * wn) * x(0) - 2.0 * zeta * wn * x(1) + u(0);
                    });
  DiscreteDynamics dyn = rk4.AsDiscreteDynamics(dt, 1);

  Matrix Q = Matrix::Zero(nx, nx);
  Q.diagonal() << 10.0, 1.0;
  Matrix R = Matrix::Identity(nu, nu) * 0.1;
  Matrix Qf = 10.0 * Q;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);

  Vector x0(2);
  x0 << 1.0, 0.0;

  for (auto backend :
       {LQOCSolver::Backend::kRiccati, LQOCSolver::Backend::kHpipm}) {
    if (backend == LQOCSolver::Backend::kHpipm &&
        !LQOCSolver::HasHpipmSupport()) {
      continue;
    }
    ILQR::Options opts;
    opts.qp_backend = backend;
    ILQR solver(dyn, cost, N, dt, opts);
    StateFeedbackPolicy policy;
    auto res = solver.Solve(x0, policy, 0.0);
    EXPECT_TRUE(res.converged);
    EXPECT_EQ(res.iterations, 1);
    EXPECT_LT(res.final_step_norm, 1e-6);
  }
}

TEST(NumericsTest, Rk4VariationalJacobianAndForwardFdMatchCentral) {
  auto ode = [](double t, const ConstVectorRef& x, const ConstVectorRef& u,
                VectorRef xd) {
    xd(0) = x(1) + 0.1 * std::sin(t);
    xd(1) = -9.81 * std::sin(x(0)) - 0.2 * x(1) + (1.0 + 0.05 * x(0)) * u(0);
  };
  auto jac = [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                MatrixRef Ac, MatrixRef Bc) {
    Ac(0, 0) = 0.0;
    Ac(0, 1) = 1.0;
    Ac(1, 0) = -9.81 * std::cos(x(0)) + 0.05 * u(0);
    Ac(1, 1) = -0.2;
    Bc(0, 0) = 0.0;
    Bc(1, 0) = 1.0 + 0.05 * x(0);
  };

  RK4Integrator rk4_var(2, 1, ode, jac);
  RK4Integrator rk4_fd(2, 1, ode);
  Vector x(2), u(1), xn(2);
  x << 0.5, -0.3;
  u << 0.8;

  for (int substeps : {1, 3}) {
    DiscreteDynamics d_var = rk4_var.AsDiscreteDynamics(0.05, substeps);
    DiscreteDynamics d_cen = rk4_fd.AsDiscreteDynamics(
        0.05, substeps, 1e-6, FiniteDiffLinearizer::Scheme::kCentral);
    DiscreteDynamics d_fwd = rk4_fd.AsDiscreteDynamics(
        0.05, substeps, 1e-6, FiniteDiffLinearizer::Scheme::kForward);
    Matrix A_var(2, 2), B_var(2, 1);
    Matrix A_cen(2, 2), B_cen(2, 1);
    Matrix A_fwd(2, 2), B_fwd(2, 1);
    d_var.Evaluate(0.2, x, u, xn);
    d_var.Linearize(0.2, x, u, A_var, B_var);
    d_cen.Linearize(0.2, x, u, A_cen, B_cen);
    d_fwd.LinearizeAt(0.2, x, u, xn, A_fwd, B_fwd);

    EXPECT_LT((A_var - A_cen).cwiseAbs().maxCoeff(), 1e-9);
    EXPECT_LT((B_var - B_cen).cwiseAbs().maxCoeff(), 1e-9);
    EXPECT_LT((A_fwd - A_var).cwiseAbs().maxCoeff(), 1e-5);
    EXPECT_LT((B_fwd - B_var).cwiseAbs().maxCoeff(), 1e-5);
  }
}

TEST(NumericsTest, SemiImplicitEulerVariationalAndSymplecticConservation) {
  // General coupled 2nd-order system where q_dot depends weakly on q as well:
  //   q_dot = v + 0.1 * sin(q) + 0.05 * u
  //   v_dot = -4.0 * q - 0.3 * v + (1.0 + 0.1 * q) * u
  auto ode = [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                VectorRef xd) {
    xd(0) = x(1) + 0.1 * std::sin(x(0)) + 0.05 * u(0);
    xd(1) = -4.0 * x(0) - 0.3 * x(1) + (1.0 + 0.1 * x(0)) * u(0);
  };
  auto jac = [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                MatrixRef Ac, MatrixRef Bc) {
    Ac(0, 0) = 0.1 * std::cos(x(0));
    Ac(0, 1) = 1.0;
    Ac(1, 0) = -4.0 + 0.1 * u(0);
    Ac(1, 1) = -0.3;
    Bc(0, 0) = 0.05;
    Bc(1, 0) = 1.0 + 0.1 * x(0);
  };

  Vector x(2), u(1), xn(2);
  x << 0.4, -0.35;
  u << 0.7;

  for (bool vel_is_qdot : {false, true}) {
    auto ode_cur = [&](double t, const ConstVectorRef& xx,
                       const ConstVectorRef& uu, VectorRef xd) {
      if (vel_is_qdot) {
        xd(0) = xx(1);
        xd(1) = -4.0 * xx(0) - 0.3 * xx(1) + (1.0 + 0.1 * xx(0)) * uu(0);
      } else {
        ode(t, xx, uu, xd);
      }
    };
    auto jac_cur = [&](double t, const ConstVectorRef& xx,
                       const ConstVectorRef& uu, MatrixRef Ac, MatrixRef Bc) {
      if (vel_is_qdot) {
        Ac(0, 0) = 0.0;
        Ac(0, 1) = 1.0;
        Ac(1, 0) = -4.0 + 0.1 * uu(0);
        Ac(1, 1) = -0.3;
        Bc(0, 0) = 0.0;
        Bc(1, 0) = 1.0 + 0.1 * xx(0);
      } else {
        jac(t, xx, uu, Ac, Bc);
      }
    };
    SemiImplicitEulerIntegrator sym_var(1, 1, 1, ode_cur, jac_cur, vel_is_qdot);
    SemiImplicitEulerIntegrator sym_fd(1, 1, 1, ode_cur, nullptr, vel_is_qdot);
    for (int substeps : {1, 3}) {
      DiscreteDynamics d_var = sym_var.AsDiscreteDynamics(0.04, substeps);
      DiscreteDynamics d_cen = sym_fd.AsDiscreteDynamics(
          0.04, substeps, 1e-6, FiniteDiffLinearizer::Scheme::kCentral);
      Matrix A_var(2, 2), B_var(2, 1), A_cen(2, 2), B_cen(2, 1);
      d_var.Evaluate(0.0, x, u, xn);
      d_var.Linearize(0.0, x, u, A_var, B_var);
      d_cen.Linearize(0.0, x, u, A_cen, B_cen);
      EXPECT_LT((A_var - A_cen).cwiseAbs().maxCoeff(), 1e-9);
      EXPECT_LT((B_var - B_cen).cwiseAbs().maxCoeff(), 1e-9);
    }
  }

  // Symplectic energy preservation on undamped harmonic oscillator (wn = 5
  // rad/s): explicit Euler blows up energy monotonically; semi-implicit stays
  // bounded.
  const double wn = 5.0;
  SemiImplicitEulerIntegrator sym_osc(
      1, 1, 1,
      [wn](double, const ConstVectorRef& xx, const ConstVectorRef&,
           VectorRef xd) {
        xd(0) = xx(1);
        xd(1) = -(wn * wn) * xx(0);
      },
      nullptr, true);
  Vector x_s(2), u_z = Vector::Zero(1);
  x_s << 1.0, 0.0;
  const double E0 = 0.5 * wn * wn * x_s(0) * x_s(0);
  const double dt = 0.04;  // wn * dt = 0.2
  for (int k = 0; k < 500; ++k) {
    sym_osc.Step(0.0, dt, x_s, u_z, x_s, 1);
  }
  const double E_end = 0.5 * (wn * wn * x_s(0) * x_s(0) + x_s(1) * x_s(1));
  EXPECT_LT(std::abs(E_end - E0) / E0, 0.12);
}

TEST(NumericsTest, ImplicitEulerNewtonIftAndStiffStability) {
  // Stiff linear/nonlinear system: x0' = x1, x1' = -2500 * x0 - 10 * x1 - 5 *
  // x0^3 + u0 At dt = 0.05 (|h * omega| = 2.5, stiff eigenvalue with damping),
  // plus ultra-stiff scalar x' = -500 * x + u at dt = 0.05 (|h * lambda| = 25
  // >> explicit RK4 stability 2.78).
  auto stiff_ode = [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                      VectorRef xd) {
    xd(0) = -500.0 * x(0) + x(1) + u(0);
    xd(1) = -2.0 * x(1) - 0.5 * x(0) * x(0) + 0.3 * u(0);
  };
  auto stiff_jac = [](double, const ConstVectorRef& x, const ConstVectorRef&,
                      MatrixRef Ac, MatrixRef Bc) {
    Ac(0, 0) = -500.0;
    Ac(0, 1) = 1.0;
    Ac(1, 0) = -x(0);
    Ac(1, 1) = -2.0;
    Bc(0, 0) = 1.0;
    Bc(1, 0) = 0.3;
  };

  ImplicitEulerIntegrator imp_ana(2, 1, stiff_ode, stiff_jac);
  ImplicitEulerIntegrator imp_fd(2, 1, stiff_ode);
  Vector x(2), u(1), xn_ana(2), xn_fd(2);
  x << 1.0, 0.5;
  u << 2.0;
  imp_ana.Step(0.0, 0.05, x, u, xn_ana, 1);
  imp_fd.Step(0.0, 0.05, x, u, xn_fd, 1);
  EXPECT_TRUE(xn_ana.allFinite());
  EXPECT_LT(xn_ana.norm(), 1.5);
  EXPECT_LT((xn_ana - xn_fd).norm(), 1e-8);

  // Check exact IFT sensitivities against central finite difference of Step()
  // across substeps = 1 and 3, for both analytic Jacobian and FD Jacobian.
  FiniteDiffLinearizer outer_cen(2, 1, 2, 1e-6,
                                 FiniteDiffLinearizer::Scheme::kCentral);
  for (int substeps : {1, 3}) {
    Matrix A_ift(2, 2), B_ift(2, 1), A_fdi(2, 2), B_fdi(2, 1), A_cen(2, 2),
        B_cen(2, 1);
    imp_ana.LinearizeStep(0.0, 0.05, x, u, A_ift, B_ift, substeps);
    imp_fd.LinearizeStep(0.0, 0.05, x, u, A_fdi, B_fdi, substeps);
    outer_cen.Linearize(
        [&](double t, const ConstVectorRef& xx, const ConstVectorRef& uu,
            VectorRef out) { imp_ana.Step(t, 0.05, xx, uu, out, substeps); },
        0.0, x, u, A_cen, B_cen);
    EXPECT_LT((A_ift - A_cen).cwiseAbs().maxCoeff(), 1e-8);
    EXPECT_LT((B_ift - B_cen).cwiseAbs().maxCoeff(), 1e-8);
    EXPECT_LT((A_fdi - A_ift).cwiseAbs().maxCoeff(), 1e-5);
    EXPECT_LT((B_fdi - B_ift).cwiseAbs().maxCoeff(), 1e-5);
  }
}

TEST(Phase1ModelingTest, ExactDiscretizeAndLtiSecondOrderFactories) {
  // Singular double integrator: x_dot = [[0, 1], [0, 0]] x + [[0], [1]] u
  Matrix A_c(2, 2);
  A_c << 0.0, 1.0, 0.0, 0.0;
  Matrix B_c(2, 1);
  B_c << 0.0, 1.0;
  const double dt = 0.25;
  const LtiDiscretization disc = ExactDiscretize(A_c, B_c, dt);

  Matrix A_expected(2, 2);
  A_expected << 1.0, dt, 0.0, 1.0;
  Matrix B_expected(2, 1);
  B_expected << 0.5 * dt * dt, dt;
  EXPECT_LT((disc.A_d - A_expected).cwiseAbs().maxCoeff(), 1e-14);
  EXPECT_LT((disc.B_d - B_expected).cwiseAbs().maxCoeff(), 1e-14);

  DiscreteDynamics lti = DiscreteDynamics::FromLTI(disc.A_d, disc.B_d);
  DiscreteDynamics clti = DiscreteDynamics::FromContinuousLTI(A_c, B_c, dt);
  Vector x(2), u(1), x1(2), x2(2);
  x << 1.2, -0.4;
  u << 0.7;
  lti.Evaluate(0.0, x, u, x1);
  clti.Evaluate(0.0, x, u, x2);
  EXPECT_LT((x1 - x2).norm(), 1e-14);

  // Undamped unit harmonic oscillator: FromSecondOrder(nq=1, wn=2, zeta=0)
  DiscreteDynamics osc = DiscreteDynamics::FromSecondOrder(1, 2.0, 0.0, 0.1);
  Vector xo(2), uo(1), xn(2);
  xo << 1.0, 0.0;
  uo << 0.0;
  osc.Evaluate(0.0, xo, uo, xn);
  EXPECT_NEAR(xn(0), std::cos(0.2), 1e-12);
  EXPECT_NEAR(xn(1), -2.0 * std::sin(0.2), 1e-12);
}

TEST(Phase1ModelingTest, SwitchedDiscreteDynamicsAndPhaseSequence) {
  Matrix A0(1, 1), B0(1, 1), A1(1, 1), B1(1, 1);
  A0 << 1.0;
  B0 << 1.0;
  A1 << 0.5;
  B1 << 2.0;

  PhaseSequence seq(0);
  seq.AddSwitch(0.5, 1);
  seq.AddSwitch(1.0, 0);

  DiscreteDynamics switched = DiscreteDynamics::FromSwitched(
      1, 1,
      {DiscreteDynamics::FromLTI(A0, B0), DiscreteDynamics::FromLTI(A1, B1)},
      seq);

  // #96: Use non-degenerate (x=3, u=2) so Mode 0 (5.0) != Mode 1 (5.5).
  Vector x(1), u(1), xn(1);
  x << 3.0;
  u << 2.0;
  Matrix A(1, 1), B(1, 1);

  switched.Evaluate(0.2, x, u, xn);
  EXPECT_DOUBLE_EQ(xn(0), 5.0);
  switched.Linearize(0.2, x, u, A, B);
  EXPECT_DOUBLE_EQ(A(0, 0), 1.0);
  EXPECT_DOUBLE_EQ(B(0, 0), 1.0);

  switched.Evaluate(0.5, x, u, xn);
  EXPECT_DOUBLE_EQ(xn(0), 5.5);  // 0.5*3 + 2*2 = 5.5
  switched.Linearize(0.5, x, u, A, B);
  EXPECT_DOUBLE_EQ(A(0, 0), 0.5);
  EXPECT_DOUBLE_EQ(B(0, 0), 2.0);

  switched.Evaluate(1.2, x, u, xn);
  EXPECT_DOUBLE_EQ(xn(0), 5.0);
  switched.Linearize(1.2, x, u, A, B);
  EXPECT_DOUBLE_EQ(A(0, 0), 1.0);
}

TEST(Phase1ModelingTest, Ode45AndObservers) {
  // Exponential decay x_dot = -2 x + u, u = 0 => x(t) = exp(-2 t) x0.
  ContinuousOdeFn decay = [](double, const ConstVectorRef& x,
                             const ConstVectorRef& u,
                             VectorRef dx) { dx(0) = -2.0 * x(0) + u(0); };
  ODE45Integrator ode45(1, 1, decay);
  ODE45Integrator::Options opts;
  opts.abs_tol = 1e-11;
  opts.rel_tol = 1e-10;
  opts.dt_init = 0.1;
  ode45.SetOptions(opts);

  Vector x0(1), u(1), x_out(1);
  x0 << 1.5;
  u << 0.0;
  double last_t = -1.0;
  int obs_count = 0;
  const bool finished = ode45.Integrate(0.0, 2.0, x0, u, x_out,
                                        [&](double t, const ConstVectorRef& x) {
                                          EXPECT_GE(t, last_t);
                                          last_t = t;
                                          ++obs_count;
                                          return x.allFinite();
                                        });
  EXPECT_TRUE(finished);
  EXPECT_GT(obs_count, 2);
  EXPECT_NEAR(x_out(0), 1.5 * std::exp(-4.0), 1e-9);

  // Stop early when x drops below 0.5.
  const bool stopped = ode45.Integrate(
      0.0, 2.0, x0, u, x_out,
      [&](double, const ConstVectorRef& x) { return x(0) >= 0.5; });
  EXPECT_FALSE(stopped);
  EXPECT_LT(x_out(0), 0.5);

  // Observer on fixed-step integrators.
  RK4Integrator rk4(1, 1, decay);
  int rk_steps = 0;
  const bool rk_done = rk4.StepWithObserver(
      0.0, 1.0, x0, u, x_out, 10,
      [&](double, const ConstVectorRef&) { return (++rk_steps < 4); });
  EXPECT_FALSE(rk_done);
  EXPECT_EQ(rk_steps, 4);
}

TEST(Phase1ModelingTest, HeaderAutoDiffOdeAndDiscrete) {
  auto pendulum_ode = []<typename Scalar>(double, const Scalar* x,
                                          const Scalar* u, Scalar* dx) {
    using std::sin;
    dx[0] = x[1];
    dx[1] = -9.81 * sin(x[0]) + u[0];
  };
  auto [ode_fn, jac_fn] = MakeAutoDiffOde<2, 1>(pendulum_ode);
  Vector x(2), u(1), dx(2);
  x << 0.4, -0.7;
  u << 1.2;
  ode_fn(0.0, x, u, dx);
  Matrix Ac(2, 2), Bc(2, 1);
  jac_fn(0.0, x, u, Ac, Bc);

  EXPECT_NEAR(dx(0), -0.7, 1e-14);
  EXPECT_NEAR(dx(1), -9.81 * std::sin(0.4) + 1.2, 1e-14);
  EXPECT_DOUBLE_EQ(Ac(0, 0), 0.0);
  EXPECT_DOUBLE_EQ(Ac(0, 1), 1.0);
  EXPECT_NEAR(Ac(1, 0), -9.81 * std::cos(0.4), 1e-13);
  EXPECT_DOUBLE_EQ(Ac(1, 1), 0.0);
  EXPECT_DOUBLE_EQ(Bc(0, 0), 0.0);
  EXPECT_DOUBLE_EQ(Bc(1, 0), 1.0);

  DiscreteDynamics dd = MakeAutoDiffDiscrete<2, 1>(
      []<typename Scalar>(double, const Scalar* xv, const Scalar* uv,
                          Scalar* xn) {
        using std::cos;
        xn[0] = xv[0] + 0.1 * xv[1];
        xn[1] = xv[1] + 0.1 * (uv[0] * cos(xv[0]) - xv[0]);
      });
  Matrix Ad(2, 2), Bd(2, 1);
  dd.Linearize(0.0, x, u, Ad, Bd);
  EXPECT_NEAR(Ad(1, 0), 0.1 * (-1.2 * std::sin(0.4) - 1.0), 1e-13);
  EXPECT_NEAR(Bd(1, 0), 0.1 * std::cos(0.4), 1e-13);
}

TEST(Phase2CostAndObserverTest, TimeActivationsAndCostTermAnalyticQuad) {
  EXPECT_DOUBLE_EQ(TimeActivation::Constant(2.5).Eval(10.0), 2.5);
  EXPECT_DOUBLE_EQ(TimeActivation::Single(0.2, 0.8, 3.0).Eval(0.5), 3.0);
  EXPECT_DOUBLE_EQ(TimeActivation::Single(0.2, 0.8, 3.0).Eval(0.9), 0.0);

  const auto barrier = TimeActivation::Barrier(0.2, 0.8, 40.0, 2.0);
  EXPECT_GT(barrier.Eval(0.5), 1.99);
  EXPECT_LT(barrier.Eval(0.0), 1e-2);
  EXPECT_LT(barrier.Eval(1.0), 1e-2);

  const auto lin = TimeActivation::Linear(0.0, 2.0, 1.0, 5.0);
  EXPECT_DOUBLE_EQ(lin.Eval(-0.5), 1.0);
  EXPECT_DOUBLE_EQ(lin.Eval(1.0), 3.0);
  EXPECT_DOUBLE_EQ(lin.Eval(3.0), 5.0);

  const auto per = TimeActivation::Periodic(1.0, 0.25, 0.1, 4.0, 0.5);
  EXPECT_DOUBLE_EQ(per.Eval(0.2), 4.0);
  EXPECT_DOUBLE_EQ(per.Eval(0.6), 0.5);
  EXPECT_DOUBLE_EQ(per.Eval(1.2), 4.0);

  const auto rbf = TimeActivation::RBFGauss({0.5, 1.5}, 0.2, 2.0, {1.0, 0.5});
  EXPECT_NEAR(rbf.Eval(0.5), 2.0, 1e-5);
  EXPECT_NEAR(rbf.Eval(1.5), 1.0, 1e-5);

  // Verify analytic quadraticization matches FD on SmoothAbs + StateBarrier +
  // Mixed + Linear + QuadraticTimeVarying inside Composite CostModel.
  Matrix Q = Matrix::Identity(2, 2);
  Matrix R = Matrix::Identity(1, 1) * 0.5;
  Matrix M(1, 2);
  M << 0.3, -0.2;
  Vector wx(2), wu(1), lb(2), ub(2), cx(2), cu(1);
  wx << 2.0, 1.5;
  wu << 0.8;
  lb << -0.5, -10.0;
  ub << 0.5, 10.0;
  cx << 0.4, -0.1;
  cu << 0.2;

  CostModel cost = CostModel::Composite(2, 1);
  cost.AddStageTerm(
      CostTerm::QuadraticTimeVarying(Q, R,
                                     [](double t, VectorRef xr, VectorRef ur) {
                                       xr << std::sin(t), std::cos(t);
                                       ur << 0.1 * t;
                                     }),
      TimeActivation::Linear(0.0, 2.0, 0.5, 1.5));
  cost.AddStageTerm(
      CostTerm::SmoothAbs(wx, wu, Vector::Zero(2), Vector::Zero(1), 0.05),
      TimeActivation::RBFGauss({0.4}, 0.3));
  cost.AddStageTerm(CostTerm::StateBarrier(lb, ub, 5.0, 0.1, 0.03),
                    TimeActivation::Constant());
  cost.AddStageTerm(CostTerm::Mixed(M), TimeActivation::Periodic(1.0, 0.6));
  cost.AddStageTerm(CostTerm::Linear(cx, cu), TimeActivation::Single(0.0, 1.0));
  cost.AddTerminalTerm(CostTerm::Quadratic(Q * 5.0, R, Vector::Zero(2)),
                       TimeActivation::Constant());

  Vector x(2), u(1);
  x << 0.43, -0.25;  // inside barrier margin near upper lb/ub
  u << -0.6;
  const double t = 0.35;

  Matrix Q_ana(2, 2), R_ana(1, 1), P_ana(1, 2), Qf_ana(2, 2);
  Vector q_ana(2), r_ana(1), qf_ana(2);
  cost.QuadraticizeStage(0, t, x, u, Q_ana, R_ana, P_ana, q_ana, r_ana);
  cost.QuadraticizeTerminal(t, x, Qf_ana, qf_ana);

  const double h = 1e-5;
  for (int i = 0; i < 2; ++i) {
    Vector xp = x;
    xp(i) += h;
    const double fp = cost.EvaluateStage(0, t, xp, u);
    xp(i) = x(i) - h;
    const double fm = cost.EvaluateStage(0, t, xp, u);
    EXPECT_NEAR(q_ana(i), (fp - fm) / (2.0 * h), 1e-7);

    const double f0 = cost.EvaluateStage(0, t, x, u);
    EXPECT_NEAR(Q_ana(i, i), (fp - 2.0 * f0 + fm) / (h * h), 1e-4);
  }
  {
    Vector up = u;
    up(0) += h;
    const double fp = cost.EvaluateStage(0, t, x, up);
    up(0) = u(0) - h;
    const double fm = cost.EvaluateStage(0, t, x, up);
    const double f0 = cost.EvaluateStage(0, t, x, u);
    EXPECT_NEAR(r_ana(0), (fp - fm) / (2.0 * h), 1e-7);
    EXPECT_NEAR(R_ana(0, 0), (fp - 2.0 * f0 + fm) / (h * h), 1e-4);
  }

  // Solve an ILQR time-varying waypoint problem with Composite cost.
  DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 1.5, 0.2, 0.05);
  CostModel tv = CostModel::Composite(2, 1);
  Matrix Q_track = Matrix::Identity(2, 2) * 10.0;
  Matrix R_track = Matrix::Identity(1, 1) * 0.05;
  tv.AddStageTerm(
      CostTerm::Quadratic(Q_track, R_track, (Vector(2) << 1.0, 0.0).finished()),
      TimeActivation::RBFGauss({0.8}, 0.15, 5.0));
  tv.AddStageTerm(CostTerm::Quadratic(Matrix::Zero(2, 2), R_track),
                  TimeActivation::Constant());
  tv.AddTerminalTerm(CostTerm::Quadratic(Matrix::Identity(2, 2) * 200.0,
                                         R_track, Vector::Zero(2)),
                     TimeActivation::Constant());

  ILQR ilqr(lti, tv, 40, 0.05);
  StateFeedbackPolicy policy(2, 1, 40);
  const auto res = ilqr.Solve(Vector::Zero(2), policy);
  EXPECT_TRUE(res.converged);
  // At t=0.8 (k=16), x[0] moves strongly toward waypoint 1.0,
  // then returns near 0 by terminal t=2.0.
  EXPECT_GT(ilqr.x_trajectory()[16](0), 0.4);
  EXPECT_LT(std::abs(ilqr.x_trajectory().back()(0)), 0.15);
}

TEST(Phase2CostAndObserverTest, DisturbanceObserverAndIoExport) {
  // x_{k+1} = 0.9 x_k + 0.5 (u_k + d_true), y_k = x_k
  Matrix A(1, 1), B(1, 1), C(1, 1);
  A << 0.9;
  B << 0.5;
  C << 1.0;

  DisturbanceObserver dob;
  dob.ConfigureLinear(A, B, C, Matrix::Identity(1, 1) * 1e-4,
                      Matrix::Identity(1, 1) * 1e-2,
                      Matrix::Identity(1, 1) * 1e-4, Vector::Zero(1),
                      Vector::Zero(1), Matrix::Identity(2, 2));

  double x_true = 0.0;
  const double d_true = 0.6;
  Vector u(1), y(1);
  u << 0.2;
  for (int k = 0; k < 40; ++k) {
    dob.Predict(0.05 * k, u);
    x_true = 0.9 * x_true + 0.5 * (u(0) + d_true);
    y << x_true;
    dob.Update(0.05 * (k + 1), y);
  }
  EXPECT_NEAR(dob.state()(0), x_true, 1e-2);
  EXPECT_NEAR(dob.disturbance()(0), d_true, 2e-2);

  io::TrajectoryRecord traj;
  traj.time = {0.0, 0.1, 0.2};
  traj.x = {(Vector(2) << 1.0, 0.0).finished(),
            (Vector(2) << 0.8, -0.2).finished(),
            (Vector(2) << 0.5, -0.3).finished()};
  traj.u = {(Vector(1) << -0.5).finished(), (Vector(1) << 0.1).finished()};
  io::DiagnosticsRecord diag{.solver = "ILQR",
                             .converged = true,
                             .iterations = 4,
                             .initial_cost = 10.0,
                             .final_cost = 0.25,
                             .solve_ms = 0.42};
  const std::string csv = io::TrajectoryToCsv(traj);
  const std::string json = io::TrajectoryToJson(traj, &diag);
  EXPECT_NE(csv.find("t,x0,x1,u0"), std::string::npos);
  EXPECT_NE(csv.find("0.2,0.5,-0.3,\n"), std::string::npos);
  EXPECT_NE(json.find("\"solver\": \"ILQR\""), std::string::npos);
  EXPECT_NE(json.find("\"converged\": true"), std::string::npos);
}

TEST(Phase3OptimalControlTest, FiniteHorizonDifferentialLqrAndTimeVarying) {
  // Double integrator LTI long-horizon converges to CARE solution at t=0.
  Matrix A(2, 2), B(2, 1), Q(2, 2), R(1, 1), Qf(2, 2);
  A << 0.0, 1.0, 0.0, 0.0;
  B << 0.0, 1.0;
  Q = Matrix::Identity(2, 2);
  R << 0.25;
  Qf = Matrix::Identity(2, 2) * 2.0;

  FHDTLQR fh(2, 1);
  const auto res = fh.Solve(A, B, Q, R, Qf, 0.0, 12.0, 240);
  EXPECT_TRUE(res.converged);
  const auto care_res = Lqr(A, B, Q, R);
  EXPECT_TRUE(care_res.converged);
  EXPECT_LT((res.P.front() - care_res.P).cwiseAbs().maxCoeff(), 1e-6);
  EXPECT_LT((res.K.front() - care_res.K).cwiseAbs().maxCoeff(), 1e-6);

  // Time-varying check: verify terminal P(tf) == Qf and policy evaluates
  // cleanly.
  const auto tv_res = fh.Solve(
      2, 1,
      [&](double t, MatrixRef Am, MatrixRef Bm, MatrixRef Qm, MatrixRef Rm,
          MatrixRef Nm) {
        Am = A;
        Am(1, 0) = -0.5 * std::sin(t);
        Bm = B;
        Qm = Q * (1.0 + 0.5 * t);
        Rm = R;
        Nm.setZero();
      },
      Qf, 0.0, 2.0, 80);
  EXPECT_TRUE(tv_res.converged);
  EXPECT_LT((tv_res.P.back() - Qf).cwiseAbs().maxCoeff(), 1e-12);
  Vector u_eval(1);
  Vector x_q(2);
  x_q << 0.5, -0.2;
  tv_res.policy.Evaluate(0.73, x_q, u_eval);
  EXPECT_TRUE(u_eval.allFinite());
}

TEST(Phase3OptimalControlTest, IlqrNonlinearPathAndTerminalConstraints) {
  DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 1.0, 0.1, 0.05);
  Matrix Q = Matrix::Identity(2, 2);
  Matrix R = Matrix::Identity(1, 1) * 0.05;
  Matrix Qf = Matrix::Identity(2, 2) * 5.0;
  CostModel cost =
      CostModel::Quadratic(Q, R, Qf, Vector::Zero(2), Vector::Zero(1));

  // Terminal equality: drive state from (1, 0) to exact target (0.4, 0.0) and
  // enforce coupled nonlinear path constraint: u + 0.2 * x[0]^2 <= 1.2
  Vector x_goal(2);
  x_goal << 0.4, 0.0;
  Vector g_lb(1), g_ub(1);
  g_lb << -10.0;
  g_ub << 1.2;

  for (auto backend :
       {LQOCSolver::Backend::kAuto, LQOCSolver::Backend::kRiccati}) {
    ILQR::Options opts;
    opts.qp_backend = backend;
    opts.max_iterations = 80;
    opts.constraint_tolerance = 1e-3;
    opts.al_max_iterations = 8;

    ILQR ilqr(lti, cost, 30, 0.05, opts);
    ilqr.AddPathConstraint(
        1,
        [](double, const ConstVectorRef& x, const ConstVectorRef& u,
           VectorRef g) { g(0) = u(0) + 0.2 * x(0) * x(0); },
        g_lb, g_ub);
    ilqr.AddTerminalConstraint(
        2, [](double, const ConstVectorRef& x, VectorRef g) { g = x; }, x_goal,
        x_goal);

    StateFeedbackPolicy policy(2, 1, 30);
    Vector x0(2);
    x0 << 1.0, 0.0;
    const auto res = ilqr.Solve(x0, policy);
    EXPECT_TRUE(res.converged);
    EXPECT_LT((ilqr.x_trajectory().back() - x_goal).norm(), 1e-2);
    EXPECT_LE(res.max_constraint_violation, 1e-2);
  }
}

TEST(Phase3OptimalControlTest, GnmsOneIterLinearDefectsAndMultithreaded) {
  DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 2.0, 0.2, 0.05);
  Matrix Q = Matrix::Identity(2, 2) * 10.0;
  Matrix R = Matrix::Identity(1, 1) * 0.1;
  Matrix Qf = Matrix::Identity(2, 2) * 20.0;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);

  Vector x0(2);
  x0 << 1.0, -0.5;

  ILQR ilqr(lti, cost, 25, 0.05);
  StateFeedbackPolicy ilqr_pol(2, 1, 25);
  const auto ilqr_res = ilqr.Solve(x0, ilqr_pol);
  EXPECT_TRUE(ilqr_res.converged);

  // Start GNMS with large artificial shooting defects in x_init.
  std::vector<Vector> x_bad(26, (Vector(2) << 3.0, -2.0).finished());
  std::vector<Vector> u_bad(25, (Vector(1) << 1.5).finished());

  GNMS::Options g_opts;
  g_opts.max_iterations = 20;
  g_opts.num_threads = 1;
  GNMS gnms(lti, cost, 25, 0.05, g_opts);
  gnms.SetInitialGuess(x_bad, u_bad);
  StateFeedbackPolicy gnms_pol(2, 1, 25);
  const auto gnms_res = gnms.Solve(x0, gnms_pol);

  EXPECT_TRUE(gnms_res.converged);
  EXPECT_GT(gnms_res.initial_defect_l1, 5.0);
  EXPECT_LE(gnms_res.final_defect_l1, 1e-9);
  EXPECT_EQ(gnms_res.iterations, 1);
  EXPECT_NEAR(gnms_res.final_cost, ilqr_res.final_cost, 1e-8);

  // Multi-threaded nonlinear pendulum check: num_threads=1 vs num_threads=4.
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = -9.81 * std::sin(x(0)) + u(0);
                    });
  DiscreteDynamics pend = rk4.AsDiscreteDynamics(0.04, 2);

  CostModel pcost = CostModel::Quadratic(Q, R, Qf);
  GNMS g1(pend, pcost, 24, 0.04);
  GNMS::Options opts4;
  opts4.num_threads = 4;
  GNMS g4(pend, pcost, 24, 0.04, opts4);
  StateFeedbackPolicy p1, p4;
  Vector px0(2);
  px0 << 0.8, 0.0;
  const auto r1 = g1.Solve(px0, p1);
  const auto r4 = g4.Solve(px0, p4);
  EXPECT_TRUE(r1.converged);
  EXPECT_TRUE(r4.converged);
  EXPECT_NEAR(r1.final_cost, r4.final_cost, 1e-10);
  EXPECT_LE(r4.final_defect_l1, 1e-8);
}

TEST(Phase4OptimalControlTest, ControlBarrierAnalyticAndRiccatiReuse) {
  Vector lb(2), ub(2);
  lb << -5.0, -3.0;
  ub << 4.0, 6.0;
  CostTerm cb = CostTerm::ControlBarrier(lb, ub, 8.0, 0.5, 0.1);
  EXPECT_EQ(cb.nx(), 0);
  EXPECT_EQ(cb.nu(), 2);

  Vector x = Vector::Zero(3);
  Vector u(2);
  u << 3.8, -2.7;
  Matrix Q(3, 3), R(2, 2), P(2, 3), Qf(3, 3);
  Vector q(3), r(2), qf(3);
  cb.QuadraticizeStage(0.0, x, u, Q, R, P, q, r);
  EXPECT_DOUBLE_EQ(cb.EvaluateTerminal(0.0, x), 0.0);
  cb.QuadraticizeTerminal(0.0, x, Qf, qf);
  EXPECT_DOUBLE_EQ(Qf.norm(), 0.0);

  const double eps = 1e-6;
  const double c0 = cb.EvaluateStage(0.0, x, u);
  for (int i = 0; i < 2; ++i) {
    Vector up = u, um = u;
    up(i) += eps;
    um(i) -= eps;
    const double cp = cb.EvaluateStage(0.0, x, up);
    const double cm = cb.EvaluateStage(0.0, x, um);
    EXPECT_NEAR(r(i), (cp - cm) / (2.0 * eps), 1e-6);
    const double eps2 = 1e-4;
    Vector up2 = u, um2 = u;
    up2(i) += eps2;
    um2(i) -= eps2;
    const double cp2 = cb.EvaluateStage(0.0, x, up2);
    const double cm2 = cb.EvaluateStage(0.0, x, um2);
    EXPECT_NEAR(R(i, i), (cp2 - 2.0 * c0 + cm2) / (eps2 * eps2), 1e-5);
  }

  // Verify SolveWithFixedFactorization matches fresh SolveRiccati after RHS
  // update.
  const int nx = 3, nu = 2, N = 8;
  LQOCProblem prob;
  prob.Resize(nx, nu, N);
  for (std::size_t k = 0; k < static_cast<std::size_t>(N); ++k) {
    prob.A[k] = Matrix::Identity(nx, nx) + 0.05 * Matrix::Ones(nx, nx);
    prob.B[k] = Matrix::Ones(nx, nu) * 0.2;
    prob.B[k](0, 1) = -0.1;
    prob.b[k] = Vector::LinSpaced(nx, -0.2, 0.3);
    prob.Q[k] = Matrix::Identity(nx, nx) * 4.0;
    prob.R[k] = Matrix::Identity(nu, nu) * 0.5;
    prob.P[k].setZero();
    prob.q[k] = Vector::LinSpaced(nx, 0.1, -0.2);
    prob.r[k] = Vector::LinSpaced(nu, -0.05, 0.15);
  }
  const auto N_sz = static_cast<std::size_t>(N);
  prob.Q[N_sz] = Matrix::Identity(nx, nx) * 6.0;
  prob.q[N_sz] = Vector::LinSpaced(nx, -0.3, 0.2);

  LQOCSolver::Options lq_opts;
  lq_opts.backend = LQOCSolver::Backend::kRiccati;
  LQOCSolver reuse_solver, ref_solver;
  reuse_solver.SetOptions(lq_opts);
  ref_solver.SetOptions(lq_opts);
  LQOCProblem::Solution sol_init, sol_reuse, sol_ref;
  ASSERT_TRUE(reuse_solver.Solve(prob, sol_init));

  // Modify only RHS terms (b, q, r) as done during SOC.
  for (std::size_t k = 0; k < N_sz; ++k) {
    prob.b[k] *= -1.4;
    prob.b[k](0) += 0.25;
    prob.q[k](1) -= 0.7;
    prob.r[k](0) += 0.3;
  }
  prob.q[N_sz](2) += 0.4;
  ASSERT_TRUE(reuse_solver.SolveWithFixedFactorization(prob, sol_reuse));
  ASSERT_TRUE(ref_solver.Solve(prob, sol_ref));
  EXPECT_NEAR(sol_reuse.cost, sol_ref.cost, 1e-11);
  for (std::size_t k = 0; k < N_sz; ++k) {
    EXPECT_LT((sol_reuse.dx[k] - sol_ref.dx[k]).norm(), 1e-11);
    EXPECT_LT((sol_reuse.du[k] - sol_ref.du[k]).norm(), 1e-11);
    EXPECT_LT((sol_reuse.lam[k] - sol_ref.lam[k]).norm(), 1e-11);
  }
  EXPECT_LT((sol_reuse.dx[N_sz] - sol_ref.dx[N_sz]).norm(), 1e-11);
}

TEST(Phase4OptimalControlTest, GnmsFunnelSocTrustBoxAndGnmsMpcClosedLoop) {
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = -9.81 * std::sin(x(0)) - 0.1 * x(1) + u(0);
                    });
  const double dt = 0.04;
  DiscreteDynamics pend = rk4.AsDiscreteDynamics(dt, 2);

  Matrix Q = Matrix::Identity(2, 2);
  Q(0, 0) = 15.0;
  Q(1, 1) = 1.5;
  Matrix R = Matrix::Identity(1, 1) * 0.05;
  Matrix Qf = Matrix::Identity(2, 2) * 30.0;
  CostModel cost = CostModel::Composite(2, 1);
  cost.AddStageTerm(CostTerm::Quadratic(Q, R, Vector::Zero(2), Vector::Zero(1),
                                        Matrix(), Qf));
  cost.AddTerminalTerm(CostTerm::Quadratic(Q, R, Vector::Zero(2),
                                           Vector::Zero(1), Matrix(), Qf));
  // Soft torque penalty + hard input bounds.
  Vector u_soft_lb(1), u_soft_ub(1);
  u_soft_lb << -7.0;
  u_soft_ub << 7.0;
  cost.AddStageTerm(
      CostTerm::ControlBarrier(u_soft_lb, u_soft_ub, 5.0, 0.5, 0.25));

  // Offline Funnel + SOC + primal trust box solve from large initial defect.
  const bool has_hpipm = LQOCSolver::HasHpipmSupport();
  const auto qp_backend = has_hpipm ? LQOCSolver::Backend::kHpipm
                                    : LQOCSolver::Backend::kBoxRiccati;
  GNMS::Options off_opts = GNMS::Options::Offline();
  off_opts.dx_trust_radius =
      has_hpipm ? 0.8 : std::numeric_limits<double>::infinity();
  off_opts.qp_backend = qp_backend;
  GNMS gnms(pend, cost, 30, dt, off_opts);
  Vector u_lb(1), u_ub(1);
  u_lb << -12.0;
  u_ub << 12.0;
  gnms.SetInputBounds(u_lb, u_ub);
  std::vector<Vector> x_bad(31, (Vector(2) << -0.5, 0.5).finished());
  std::vector<Vector> u_bad(30, Vector::Zero(1));
  gnms.SetInitialGuess(x_bad, u_bad);

  Vector x0(2);
  x0 << 1.1, 0.0;
  StateFeedbackPolicy pol(2, 1, 30);
  const auto res = gnms.Solve(x0, pol);
  EXPECT_TRUE(res.converged);
  EXPECT_LE(res.final_defect_l1, 1e-6);

  // GnmsMPC globalized multi-step mode + GnmsMPC RTI Prepare/Feedback mode.
  for (bool use_rti : {false, true}) {
    GNMS::Options m_opts = GnmsMPC::DefaultOptions();
    if (!use_rti) {
      m_opts.globalization = GNMS::GlobalizationMode::kFunnel;
      m_opts.max_iterations = 4;
      m_opts.max_soc_steps = 1;
      m_opts.line_search_max_evals = 4;
    }
    m_opts.qp_backend = qp_backend;
    GnmsMPC mpc(pend, cost, 25, dt, m_opts);
    mpc.solver().SetInputBounds(u_lb, u_ub);

    Vector x = x0;
    Vector u(1);
    for (int step = 0; step < 65; ++step) {
      const double t_now = static_cast<double>(step) * dt;
      if (use_rti) {
        (void)mpc.Prepare(t_now);
        mpc.Feedback(x, u);
      } else {
        (void)mpc.Step(t_now, x, u);
      }
      EXPECT_GE(u(0), u_lb(0) - 1e-8);
      EXPECT_LE(u(0), u_ub(0) + 1e-8);
      Vector x_next(2);
      pend.Evaluate(t_now, x, u, x_next);
      x = x_next;
    }
    EXPECT_LT(x.norm(), 0.08);
  }
}

TEST(Phase4BoxAndDualTest, DualComparisonAndEigenInteroperability) {
  const Dual<3> a = Dual<3>::Seed(2.0, 0);
  const Dual<3> b(2.0);
  const Dual<3> c(3.5);
  EXPECT_TRUE(a == b);
  EXPECT_FALSE(a != b);
  EXPECT_TRUE(a != c);
  EXPECT_TRUE(a < c);
  EXPECT_TRUE(ad::isfinite(a));
  EXPECT_FALSE(ad::isinf(a));
  EXPECT_FALSE(ad::isnan(a));

  // Verify MakeAutoDiffOde works cleanly with Eigen::PartialPivLU and
  // Eigen::Quaternion inside templated dynamics (C++20 operator==/!= check).
  auto [ode_fn, jac_fn] = MakeAutoDiffOde<6, 2>(
      []<typename S>(double, const S* x, const S* u, S* dx) {
        using std::cos;
        using std::sin;
        Eigen::Matrix<S, 2, 2> M;
        M(0, 0) = S(2.0) + S(0.3) * cos(x[1]);
        M(0, 1) = S(0.4);
        M(1, 0) = S(0.4);
        M(1, 1) = S(1.5);
        Eigen::Matrix<S, 2, 1> rhs;
        rhs(0) = S(u[0]) - S(0.2) * x[2];
        rhs(1) = S(u[1]) - S(0.5) * sin(x[0]) - S(0.1) * x[3];
        const Eigen::Matrix<S, 2, 1> qdd = M.lu().solve(rhs);

        Eigen::Quaternion<S> q(S(1.0), S(0.5) * x[4], S(0.5) * x[5], S(0.0));
        q.normalize();
        const Eigen::Matrix<S, 3, 1> v_body(qdd(0), qdd(1), S(1.0));
        const Eigen::Matrix<S, 3, 1> v_world = q * v_body;

        dx[0] = x[2];
        dx[1] = x[3];
        dx[2] = qdd(0);
        dx[3] = qdd(1);
        dx[4] = v_world(0);
        dx[5] = v_world(1);
      });

  Vector x(6);
  x << 0.4, -0.3, 0.7, -0.2, 0.1, -0.15;
  Vector u(2);
  u << 1.2, -0.8;
  Vector dx(6);
  Matrix A(6, 6);
  Matrix B(6, 2);
  ode_fn(0.0, x, u, dx);
  jac_fn(0.0, x, u, A, B);

  const double eps = 1e-6;
  Matrix A_fd(6, 6);
  Matrix B_fd(6, 2);
  Vector xp = x, xm = x, up = u, um = u, dxp(6), dxm(6);
  for (int i = 0; i < 6; ++i) {
    xp = x;
    xm = x;
    xp(i) += eps;
    xm(i) -= eps;
    ode_fn(0.0, xp, u, dxp);
    ode_fn(0.0, xm, u, dxm);
    A_fd.col(i) = (dxp - dxm) / (2.0 * eps);
  }
  for (int i = 0; i < 2; ++i) {
    up = u;
    um = u;
    up(i) += eps;
    um(i) -= eps;
    ode_fn(0.0, x, up, dxp);
    ode_fn(0.0, x, um, dxm);
    B_fd.col(i) = (dxp - dxm) / (2.0 * eps);
  }
  EXPECT_LT((A - A_fd).cwiseAbs().maxCoeff(), 1e-8);
  EXPECT_LT((B - B_fd).cwiseAbs().maxCoeff(), 1e-8);
}

TEST(Phase4BoxAndDualTest, BoxRiccatiMatchesHpipmAndSupportsIlqrAndGnms) {
  if (!LQOCSolver::HasHpipmSupport()) {
    GTEST_SKIP() << "HPIPM not enabled";
  }

  // 1) Coupled Box-LQOC check: BoxRiccati vs HPIPM (exact match).
  const int nx = 4;
  const int nu = 2;
  const int N = 25;
  LQOCProblem prob;
  prob.Resize(nx, nu, N, 0);
  prob.has_u_bounds = true;
  const auto N_sz = static_cast<std::size_t>(N);
  for (std::size_t k = 0; k < N_sz; ++k) {
    prob.Q[k] = Matrix::Identity(nx, nx) * 10.0;
    prob.R[k] = (Matrix(2, 2) << 2.0, 0.7, 0.7, 2.0).finished();
    prob.q[k] << -1.0 * static_cast<double>(k % 3), 2.0, -0.5, 0.3;
    prob.r[k] << (k < 12 ? 8.0 : -8.0), (k % 2 == 0 ? 5.0 : -5.0);
    prob.A[k] = Matrix::Identity(nx, nx);
    prob.A[k](0, 2) = 0.05;
    prob.A[k](1, 3) = 0.05;
    prob.B[k] << 0.01, 0.0, 0.0, 0.01, 0.2, 0.05, 0.05, 0.2;
    prob.b[k] << 0.1, -0.1, 0.05, -0.02;
    prob.du_lb[k] << -1.5, -1.0;
    prob.du_ub[k] << 1.2, 1.0;
  }
  prob.Q[N_sz] = Matrix::Identity(nx, nx) * 50.0;
  prob.q[N_sz] << -20.0, 15.0, -5.0, 3.0;

  LQOCSolver s_hpipm;
  LQOCSolver::Options o_h;
  o_h.backend = LQOCSolver::Backend::kHpipm;
  o_h.warm_start = true;
  s_hpipm.SetOptions(o_h);

  LQOCSolver s_box;
  LQOCSolver::Options o_b;
  o_b.backend = LQOCSolver::Backend::kBoxRiccati;
  s_box.SetOptions(o_b);

  LQOCProblem::Solution sol_h, sol_b;
  ASSERT_TRUE(s_hpipm.Solve(prob, sol_h));
  ASSERT_TRUE(s_box.Solve(prob, sol_b));
  EXPECT_NEAR(sol_b.cost, sol_h.cost, 1e-6);
  for (std::size_t k = 0; k < N_sz; ++k) {
    EXPECT_LT((sol_b.du[k] - sol_h.du[k]).cwiseAbs().maxCoeff(), 1e-6);
    EXPECT_LT((sol_b.dx[k + 1] - sol_h.dx[k + 1]).cwiseAbs().maxCoeff(), 1e-6);
    EXPECT_LT((sol_b.lam[k + 1] - sol_h.lam[k + 1]).cwiseAbs().maxCoeff(),
              1e-6);
  }
  const Vector expected_lam0 = prob.q[0] + prob.P[0].transpose() * sol_b.du[0] +
                               prob.A[0].transpose() * sol_b.lam[1];
  EXPECT_LT((sol_b.lam[0] - expected_lam0).cwiseAbs().maxCoeff(), 1e-6);

  // Calling BoxRiccati with x bounds must reject clearly.
  prob.has_x_bounds = true;
  EXPECT_THROW(s_box.Solve(prob, sol_b), std::invalid_argument);
  prob.has_x_bounds = false;

  // 2) Nonlinear pendulum compared across ILQR and GNMS with BoxRiccati and
  //    HPIPM (both warm and cold).
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = -9.81 * std::sin(x(0)) - 0.1 * x(1) + u(0);
                    });
  const double dt = 0.04;
  DiscreteDynamics pend = rk4.AsDiscreteDynamics(dt, 2);
  Matrix Q = Matrix::Zero(2, 2);
  Q.diagonal() << 15.0, 1.5;
  Matrix R = Matrix::Identity(1, 1) * 0.05;
  Matrix Qf = Matrix::Zero(2, 2);
  Qf.diagonal() << 30.0, 3.0;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);
  Vector x0(2);
  x0 << 1.1, 0.0;
  Vector u_lb(1), u_ub(1);
  u_lb << -7.0;
  u_ub << 7.0;

  double ref_ilqr_cost = 0.0;
  for (auto backend :
       {LQOCSolver::Backend::kBoxRiccati, LQOCSolver::Backend::kHpipm}) {
    for (bool warm : {false, true}) {
      if (backend == LQOCSolver::Backend::kBoxRiccati && !warm) {
        continue;
      }
      ILQR::Options i_opts;
      i_opts.qp_backend = backend;
      i_opts.qp_warm_start = warm;
      ILQR ilqr(pend, cost, 30, dt, i_opts);
      ilqr.SetInputBounds(u_lb, u_ub);
      StateFeedbackPolicy i_pol(2, 1, 30);
      const auto ri = ilqr.Solve(x0, i_pol);
      EXPECT_TRUE(ri.converged);

      GNMS::Options g_opts = GNMS::Options::Offline();
      g_opts.qp_backend = backend;
      g_opts.qp_warm_start = warm;
      GNMS gnms(pend, cost, 30, dt, g_opts);
      gnms.SetInputBounds(u_lb, u_ub);
      StateFeedbackPolicy g_pol(2, 1, 30);
      const auto rg = gnms.Solve(x0, g_pol);
      EXPECT_TRUE(rg.converged);
      EXPECT_LE(rg.final_defect_l1, 1e-6);

      if (ref_ilqr_cost == 0.0) {
        ref_ilqr_cost = ri.final_cost;
      }
      EXPECT_NEAR(ri.final_cost, ref_ilqr_cost, 1e-4);
      EXPECT_NEAR(rg.final_cost, ref_ilqr_cost, 1e-4);
      for (std::size_t k = 0; k < 30; ++k) {
        EXPECT_LE(ilqr.u_trajectory()[k](0), u_ub(0) + 1e-6);
        EXPECT_GE(ilqr.u_trajectory()[k](0), u_lb(0) - 1e-6);
        EXPECT_LE(gnms.u_trajectory()[k](0), u_ub(0) + 1e-6);
        EXPECT_GE(gnms.u_trajectory()[k](0), u_lb(0) - 1e-6);
      }
    }
  }
}

TEST(CostModelTest, TaskSpacePoseGradientAndOptimization) {
  // 6-DOF SE(3) rigid body state x = [px, py, pz, rx, ry, rz] (exponential
  // coordinates for SO(3) around identity via Euler/AngleAxis composition).
  auto pose_fn = [](const ConstVectorRef& x, VectorRef p, MatrixRef R,
                    MatrixRef J_pos, MatrixRef J_rot) {
    // 2-link planar arm + tool pitch: q = x[0..2], dq = x[3..5].
    constexpr int kNx = 6;
    const double q0 = x(0);
    const double q1 = x(1);
    const double q2 = x(2);
    const double c0 = std::cos(q0);
    const double s0 = std::sin(q0);
    const double c01 = std::cos(q0 + q1);
    const double s01 = std::sin(q0 + q1);
    const double c012 = std::cos(q0 + q1 + q2);
    const double s012 = std::sin(q0 + q1 + q2);

    p(0) = c0 + 0.8 * c01;
    p(1) = s0 + 0.8 * s01;
    p(2) = 0.2 * q2;

    // Rotation in SO(3): Rz(q0 + q1) * Rx(q2)
    Eigen::Matrix3d Rz;
    Rz << c01, -s01, 0.0, s01, c01, 0.0, 0.0, 0.0, 1.0;
    Eigen::Matrix3d Rx;
    const double cr = std::cos(q2);
    const double sr = std::sin(q2);
    Rx << 1.0, 0.0, 0.0, 0.0, cr, -sr, 0.0, sr, cr;
    R = Rz * Rx;
    (void)c012;
    (void)s012;

    J_pos.setZero();
    J_pos(0, 0) = -s0 - 0.8 * s01;
    J_pos(0, 1) = -0.8 * s01;
    J_pos(1, 0) = c0 + 0.8 * c01;
    J_pos(1, 1) = 0.8 * c01;
    J_pos(2, 2) = 0.2;

    // World angular velocity = z_world*(dq0+dq1) + (Rz * x_axis)*dq2
    J_rot.setZero();
    J_rot(2, 0) = 1.0;
    J_rot(2, 1) = 1.0;
    J_rot(0, 2) = c01;
    J_rot(1, 2) = s01;
    (void)kNx;
  };

  const Matrix Q_pos = Matrix::Identity(3, 3) * 15.0;
  const Matrix Q_rot = Matrix::Identity(3, 3) * 6.0;
  Vector p_ref(3);
  p_ref << 0.4, 1.1, 0.15;
  Eigen::AngleAxisd aa(1.9, Eigen::Vector3d(1.0, -0.5, 0.8).normalized());
  Matrix R_ref = aa.toRotationMatrix();

  const CostTerm term = CostTerm::TaskSpacePose(6, 3, pose_fn, Q_pos, Q_rot,
                                                p_ref, R_ref, Q_pos, Q_rot);

  // Finite-difference gradient check across large 3D orientation errors.
  Vector x(6);
  x << 0.3, -0.7, 0.9, 0.1, -0.2, 0.05;
  const Vector u = Vector::Zero(3);
  Matrix Q(6, 6), R_u(3, 3), P(3, 6);
  Vector q(6), r_u(3);
  term.QuadraticizeStage(0.0, x, u, MatrixRef(Q), MatrixRef(R_u), MatrixRef(P),
                         VectorRef(q), VectorRef(r_u));

  // Verify Gauss-Newton Hessian is symmetric PSD and matches FD gradient.
  EXPECT_LT((Q - Q.transpose()).cwiseAbs().maxCoeff(), 1e-12);
  Eigen::SelfAdjointEigenSolver<Matrix> eig(Q);
  EXPECT_GE(eig.eigenvalues().minCoeff(), -1e-12);

  constexpr double kEps = 1e-6;
  for (int i = 0; i < 6; ++i) {
    Vector xp = x;
    Vector xm = x;
    xp(i) += kEps;
    xm(i) -= kEps;
    const double fd =
        (term.EvaluateStage(0.0, xp, u) - term.EvaluateStage(0.0, xm, u)) /
        (2.0 * kEps);
    EXPECT_NEAR(q(i), fd, 1e-5) << "mismatch at dim " << i;
  }

  // Reachable 6-DOF target generated from q_goal = (0.7, 0.6, -0.5).
  Vector x_goal = Vector::Zero(6);
  x_goal.head(3) << 0.7, 0.6, -0.5;
  Vector p_reach(3);
  Matrix R_reach(3, 3), Jp_tmp(3, 6), Jr_tmp(3, 6);
  pose_fn(x_goal, VectorRef(p_reach), MatrixRef(R_reach), MatrixRef(Jp_tmp),
          MatrixRef(Jr_tmp));
  const CostTerm reach_term = CostTerm::TaskSpacePose(
      6, 3, pose_fn, Matrix::Identity(3, 3) * 20.0,
      Matrix::Identity(3, 3) * 8.0, p_reach, R_reach,
      Matrix::Identity(3, 3) * 100.0, Matrix::Identity(3, 3) * 40.0);

  // Solve double-integrator end-effector reaching task with ILQR.
  const double dt = 0.05;
  RK4Integrator rk4(6, 3,
                    [](double, const ConstVectorRef& xs,
                       const ConstVectorRef& us, VectorRef x_dot) {
                      x_dot.head(3) = xs.tail(3);
                      x_dot.tail(3) = us;
                    });
  const DiscreteDynamics dyn = rk4.AsDiscreteDynamics(dt, 1);

  CostModel cost = CostModel::Composite(6, 3);
  cost.AddStageTerm(reach_term);
  cost.AddTerminalTerm(reach_term);
  const CostTerm reg = CostTerm::Quadratic(
      Matrix::Identity(6, 6) * 1e-3, Matrix::Identity(3, 3) * 0.02, Vector(),
      Vector(), Matrix(), Matrix::Identity(6, 6) * 0.05);
  cost.AddStageTerm(reg);
  cost.AddTerminalTerm(reg);

  Vector x0 = Vector::Zero(6);
  ILQR ilqr(dyn, cost, 30, dt);
  StateFeedbackPolicy pol(6, 3, 30);
  const auto res = ilqr.Solve(x0, pol);
  EXPECT_TRUE(res.converged);
  Vector p_end(3);
  Matrix R_end(3, 3);
  pose_fn(ilqr.x_trajectory().back(), VectorRef(p_end), MatrixRef(R_end),
          MatrixRef(Jp_tmp), MatrixRef(Jr_tmp));
  EXPECT_LT((p_end - p_reach).norm(), 0.05);
  EXPECT_LT((R_end - R_reach).norm(), 0.05);
}

TEST(CostModelTest, TaskSpaceTimeVarying) {
  auto pos_fn = [](const ConstVectorRef& x, VectorRef p, MatrixRef J_pos) {
    p(0) = x(0);
    p(1) = x(1);
    p(2) = 0.0;
    J_pos.setZero();
    J_pos(0, 0) = 1.0;
    J_pos(1, 1) = 1.0;
  };
  auto ref_fn = [](double t, VectorRef p_ref) {
    p_ref(0) = 0.5 + t;
    p_ref(1) = -0.3 * t;
    p_ref(2) = 0.0;
  };
  const Matrix Q_pos = Matrix::Identity(3, 3) * 4.0;
  const CostTerm term =
      CostTerm::TaskSpacePositionTimeVarying(2, 1, pos_fn, Q_pos, ref_fn);
  Vector x(2);
  x << 1.2, -0.4;
  Vector u = Vector::Zero(1);
  // At t = 0.5: p_ref = (1.0, -0.15, 0), e = (0.2, -0.25, 0)
  EXPECT_NEAR(term.EvaluateStage(0.5, x, u),
              0.5 * 4.0 * (0.2 * 0.2 + 0.25 * 0.25), 1e-12);
  EXPECT_NEAR(term.EvaluateTerminal(0.5, x), 0.0, 1e-12);
}

TEST(GeometryAndNoiseTest, QuantizationNoiseCarryOverAndBounds) {
  QuantizationNoise qn_floor(0.25, 0.10, QuantizationNoise::Method::kFloor, 2);
  EXPECT_DOUBLE_EQ(qn_floor.Apply(0.30, 0), 0.25 + 0.10);
  // Remainder 0.05 carries into next sample on channel 0 (0.20 + 0.05 = 0.25).
  EXPECT_DOUBLE_EQ(qn_floor.Apply(0.20, 0), 0.25 + 0.10);
  // Multi-channel expansion beyond initial capacity (previously out-of-bounds).
  EXPECT_DOUBLE_EQ(qn_floor.Apply(0.51, 5), 0.50 + 0.10);
  EXPECT_EQ(qn_floor.num_channels(), 6u);

  // Mean-preservation over a constant fractional signal with kRound.
  QuantizationNoise qn_round(0.2, 0.0, QuantizationNoise::Method::kRound, 1);
  double sum = 0.0;
  for (int i = 0; i < 100; ++i) {
    sum += qn_round.Apply(0.37, 0);
  }
  EXPECT_NEAR(sum / 100.0, 0.37, 0.005);

  Vector vec(3);
  vec << 0.12, 0.61, 0.99;
  qn_floor.Reset();
  qn_floor.ApplyInPlace(vec);
  EXPECT_NEAR(vec(0), 0.10, 1e-12);
  EXPECT_NEAR(vec(1), 0.60, 1e-12);
  EXPECT_NEAR(vec(2), 0.85, 1e-12);

  EXPECT_THROW((void)QuantizationNoise(0.0), std::invalid_argument);
  EXPECT_THROW((void)QuantizationNoise(-0.1), std::invalid_argument);
}

TEST(GeometryAndNoiseTest, PlaneAndPlaneEstimatorOrthogonalFit) {
  // Plane passing directly through origin: n = (1, 2, -2)/3, d = 0.
  Matrix pts(5, 3);
  pts << 0.0, 0.0, 0.0, 2.0, -1.0, 0.0, 0.0, 1.0, 1.0, 2.0, 1.0, 2.0, -2.0, 2.0,
      1.0;
  double rms = 1.0;
  const Plane p = PlaneEstimator::Estimate(pts, &rms);
  EXPECT_NEAR(rms, 0.0, 1e-12);
  EXPECT_NEAR(p.normal().norm(), 1.0, 1e-12);
  Vector expected_n(3);
  expected_n << 1.0 / 3.0, 2.0 / 3.0, -2.0 / 3.0;
  const double sign = (p.normal().dot(expected_n) >= 0.0) ? 1.0 : -1.0;
  EXPECT_LT((sign * p.normal() - expected_n).norm(), 1e-12);
  EXPECT_NEAR(p.offset(), 0.0, 1e-12);

  Vector q(3);
  q << 1.0, 2.0, 3.0;
  const Vector proj = p.Project(q);
  EXPECT_NEAR(p.Distance(proj), 0.0, 1e-12);
  EXPECT_NEAR(p.SolveZ(proj(0), proj(1)), proj(2), 1e-12);

  // Degenerate / insufficient point sets must throw.
  Matrix colinear(3, 3);
  colinear << 0, 0, 0, 1, 2, 3, 2, 4, 6;
  EXPECT_THROW((void)PlaneEstimator::Estimate(colinear), std::invalid_argument);
  EXPECT_THROW((void)PlaneEstimator::Estimate(Matrix::Zero(2, 3)),
               std::invalid_argument);
}

TEST(GeometryAndNoiseTest, EllipsoidLevelSetGradientAndGnmsObstacleAvoidance) {
  Vector center(3), radii(3);
  center << 1.0, 0.0, 0.0;
  radii << 0.6, 0.3, 0.4;
  const double angle = 0.4;
  Matrix R = Matrix::Identity(3, 3);
  R(0, 0) = std::cos(angle);
  R(0, 1) = -std::sin(angle);
  R(1, 0) = std::sin(angle);
  R(1, 1) = std::cos(angle);
  const Ellipsoid obs = Ellipsoid::FromRadii(center, radii, R);

  EXPECT_TRUE(obs.IsInside(center));
  Vector p_test(3);
  p_test << 1.4, 0.25, 0.1;
  const Vector g = obs.Gradient(p_test);
  for (int i = 0; i < 3; ++i) {
    Vector pp = p_test, pm = p_test;
    pp(i) += 1e-6;
    pm(i) -= 1e-6;
    const double fd = (obs.SignedLevelSet(pp) - obs.SignedLevelSet(pm)) / 2e-6;
    EXPECT_NEAR(g(i), fd, 1e-8);
  }

  // Steer 2D double integrator from (0,0) to (2,0) around ellipsoid at (1,0).
  const double dt = 0.05;
  const int horizon = 40;
  Matrix Ac = Matrix::Zero(4, 4);
  Ac(0, 2) = 1.0;
  Ac(1, 3) = 1.0;
  Matrix Bc = Matrix::Zero(4, 2);
  Bc(2, 0) = 1.0;
  Bc(3, 1) = 1.0;
  DiscreteDynamics dyn = DiscreteDynamics::FromContinuousLTI(Ac, Bc, dt);

  Vector x_goal(4);
  x_goal << 2.0, 0.0, 0.0, 0.0;
  Matrix Q = Matrix::Zero(4, 4);
  Q.diagonal() << 10.0, 10.0, 1.0, 1.0;
  Matrix R_u = Matrix::Identity(2, 2) * 0.2;
  CostModel cost = CostModel::Quadratic(Q, R_u, Q * 40.0, x_goal);

  GNMS::Options opts = GNMS::Options::Offline();
  opts.max_iterations = 40;
  GNMS gnms(dyn, cost, horizon, dt, opts);
  ConstraintSet cs;
  obs.AddPathConstraint(
      cs, 4, 2,
      [](double /*t*/, const ConstVectorRef& x, VectorRef p, MatrixRef J_pos) {
        p(0) = x(0);
        p(1) = x(1);
        p(2) = 0.0;
        J_pos.setZero();
        J_pos(0, 0) = 1.0;
        J_pos(1, 1) = 1.0;
      },
      0.05);
  cs.Resize(4, 2, horizon);
  // Register same ellipsoid path constraint directly on GNMS.
  gnms.AddPathConstraint(
      1,
      [&obs](double /*t*/, const ConstVectorRef& x, const ConstVectorRef& /*u*/,
             VectorRef gv) {
        Vector p3(3);
        p3 << x(0), x(1), 0.0;
        gv(0) = obs.SignedLevelSet(p3);
      },
      Vector::Constant(1, 0.05),
      Vector::Constant(1, std::numeric_limits<double>::infinity()),
      [&obs](double /*t*/, const ConstVectorRef& x, const ConstVectorRef& /*u*/,
             MatrixRef C, MatrixRef D) {
        Vector p3(3);
        p3 << x(0), x(1), 0.0;
        const Vector grad = obs.Gradient(p3);
        C.setZero();
        C(0, 0) = grad(0);
        C(0, 1) = grad(1);
        D.setZero();
      });

  // Seed slight lateral detour so gradient breaks symmetry around (1,0).
  std::vector<Vector> x_init(static_cast<std::size_t>(horizon + 1),
                             Vector::Zero(4));
  for (int k = 0; k <= horizon; ++k) {
    const double s = static_cast<double>(k) / static_cast<double>(horizon);
    x_init[static_cast<std::size_t>(k)] << 2.0 * s, 0.45 * std::sin(M_PI * s),
        0.0, 0.0;
  }
  gnms.SetInitialGuess(
      x_init,
      std::vector<Vector>(static_cast<std::size_t>(horizon), Vector::Zero(2)));
  StateFeedbackPolicy pol;
  const auto res = gnms.Solve(Vector::Zero(4), pol);
  EXPECT_TRUE(res.converged);
  EXPECT_LT(res.max_constraint_violation, 1e-4);
  EXPECT_LT(
      cs.ComputeViolation(0.0, dt, gnms.x_trajectory(), gnms.u_trajectory()),
      1e-4);
  // #98: Directly test Ellipsoid::AddPathConstraint's analytical Jacobian.
  {
    Vector x_probe(4), u_probe(2), g0(1), gp(1), gm(1);
    x_probe << 0.7, 0.3, 0.0, 0.0;
    u_probe.setZero();
    Matrix C_obs(1, 4), D_obs(1, 2);
    cs.EvalStage(0.0, x_probe, u_probe, g0, C_obs, D_obs, true);
    for (int i = 0; i < 4; ++i) {
      Vector xp = x_probe, xm = x_probe;
      xp(i) += 1e-6;
      xm(i) -= 1e-6;
      cs.EvalStage(0.0, xp, u_probe, gp, C_obs, D_obs, false);
      cs.EvalStage(0.0, xm, u_probe, gm, C_obs, D_obs, false);
      EXPECT_NEAR(C_obs(0, i), (gp(0) - gm(0)) / 2e-6, 1e-6);
    }
    EXPECT_EQ(D_obs.cwiseAbs().maxCoeff(), 0.0);
  }
  for (const auto& xk : gnms.x_trajectory()) {
    Vector p3(3);
    p3 << xk(0), xk(1), 0.0;
    EXPECT_FALSE(obs.IsInside(p3));
  }
}

TEST(Issue226CriticalTest, FhdtlqrPolicyIsStabilizingNegativeFeedback) {
  Matrix A = Matrix::Zero(1, 1);
  Matrix B = Matrix::Ones(1, 1);
  Matrix Q = Matrix::Ones(1, 1);
  Matrix R = Matrix::Ones(1, 1);
  Matrix Qf = Matrix::Ones(1, 1);
  FHDTLQR fh(1, 1);
  const auto res = fh.Solve(A, B, Q, R, Qf, 0.0, 1.0, 20);
  ASSERT_TRUE(res.converged);
  Vector x = Vector::Constant(1, 1.0);
  Vector u = Vector::Zero(1);
  res.policy.Evaluate(0.0, x, u);
  EXPECT_LT(u(0), -0.5);
  EXPECT_NEAR(u(0), -res.K.front()(0, 0) * x(0), 1e-12);
}

TEST(Issue226CriticalTest, CostModelUpgradePreservesStageAndTerminalTerms) {
  Matrix Q = Matrix::Identity(2, 2);
  Matrix R = Matrix::Identity(1, 1) * 0.5;
  Matrix Qf = Matrix::Identity(2, 2) * 3.0;
  Vector x_ref(2), u_ref(1), x_term(2);
  x_ref << 1.0, 0.0;
  u_ref << 0.5;
  x_term << 2.0, -1.0;

  Vector x(2), u(1);
  x << 3.0, 1.0;
  u << 2.5;

  CostModel c1 = CostModel::Quadratic(Q, R, Qf, x_ref, u_ref);
  c1.SetTerminalReference(x_term);
  const double s0 = c1.EvaluateStage(0, 0.0, x, u);
  const double t0 = c1.EvaluateTerminal(1.0, x);
  Vector q_lin = Vector::Zero(2), r_lin = Vector::Zero(1);
  c1.AddStageTerm(CostTerm::Linear(q_lin, r_lin));
  EXPECT_NEAR(c1.EvaluateStage(0, 0.0, x, u), s0, 1e-12);
  EXPECT_NEAR(c1.EvaluateTerminal(1.0, x), t0, 1e-12);

  CostModel c2 = CostModel::Quadratic(Q, R, Qf, x_ref, u_ref);
  c2.SetTerminalReference(x_term);
  c2.AddTerminalTerm(CostTerm::Linear(q_lin));
  EXPECT_NEAR(c2.EvaluateStage(0, 0.0, x, u), s0, 1e-12);
  EXPECT_NEAR(c2.EvaluateTerminal(1.0, x), t0, 1e-12);
}

TEST(Issue226CriticalTest, IlqrConstraintEditsPreserveBoundsAndInitialGuess) {
  DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 1.0, 0.1, 0.05);
  CostModel cost =
      CostModel::Quadratic(Matrix::Identity(2, 2), Matrix::Identity(1, 1) * 0.1,
                           Matrix::Identity(2, 2));
  ILQR ilqr(lti, cost, 8, 0.05);
  ilqr.SetInputBounds(Vector::Constant(1, -0.5), Vector::Constant(1, 0.5));
  ilqr.SetConstantInitialGuess(Vector::Constant(1, 0.3));
  ilqr.AddPathConstraint(
      1,
      [](double, const ConstVectorRef& x, const ConstVectorRef&, VectorRef g) {
        g(0) = x(0);
      },
      Vector::Constant(1, -10.0), Vector::Constant(1, 10.0));
  EXPECT_NEAR(ilqr.u_trajectory().front()(0), 0.3, 1e-12);
  StateFeedbackPolicy pol;
  (void)ilqr.Solve((Vector(2) << 2.0, 0.0).finished(), pol);
  for (const auto& u : ilqr.u_trajectory()) {
    EXPECT_GE(u(0), -0.5 - 1e-8);
    EXPECT_LE(u(0), 0.5 + 1e-8);
  }
  ilqr.ClearConstraints();
  EXPECT_EQ(ilqr.num_path_constraints(), 0);
  // Configure must clear constraints from previous setup.
  ilqr.AddPathConstraint(
      1,
      [](double, const ConstVectorRef& x, const ConstVectorRef&, VectorRef g) {
        g(0) = x(0);
      },
      Vector::Constant(1, -10.0), Vector::Constant(1, 10.0));
  ilqr.Configure(lti, cost, 8, 0.05, ILQR::Options{});
  EXPECT_EQ(ilqr.num_path_constraints(), 0);
}

TEST(Issue226CriticalTest, GnmsMultiThreadSyncsCostAndReconfiguresCleanly) {
  DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 1.0, 0.1, 0.05);
  CostModel cost = CostModel::Quadratic(Matrix::Identity(2, 2),
                                        Matrix::Identity(1, 1) * 0.05,
                                        Matrix::Identity(2, 2) * 2.0);
  GNMS::Options opts1;
  opts1.num_threads = 1;
  GNMS g1(lti, cost, 8, 0.05, opts1);
  GNMS::Options opts2;
  opts2.num_threads = 3;
  GNMS g2(lti, cost, 8, 0.05, opts2);

  Vector x_ref(2), u_ref(1);
  x_ref << 0.8, 0.0;
  u_ref << 0.0;
  g1.cost_model().SetReference(x_ref, u_ref);
  g2.cost_model().SetReference(x_ref, u_ref);

  StateFeedbackPolicy p1, p2;
  const auto r1 = g1.Solve(Vector::Zero(2), p1);
  const auto r2 = g2.Solve(Vector::Zero(2), p2);
  EXPECT_TRUE(r1.converged);
  EXPECT_TRUE(r2.converged);
  EXPECT_NEAR(g1.u_trajectory().front()(0), g2.u_trajectory().front()(0), 1e-6);

  // Re-configure across dimension changes (2,1) -> (4,2) must resize cost and
  // clear stale bounds/constraints.
  g2.SetInputBounds(Vector::Constant(1, -1.0), Vector::Constant(1, 1.0));
  DiscreteDynamics dyn4 = DiscreteDynamics::FromLTI(
      Matrix::Identity(4, 4), Matrix::Identity(4, 2) * 0.1);
  CostModel cost4 = CostModel::Quadratic(
      Matrix::Identity(4, 4), Matrix::Identity(2, 2), Matrix::Identity(4, 4));
  g2.Configure(dyn4, cost4, 6, 0.05, opts2);
  EXPECT_EQ(g2.nx(), 4);
  EXPECT_EQ(g2.nu(), 2);
  EXPECT_EQ(g2.cost_model().nx(), 4);
  EXPECT_EQ(g2.cost_model().nu(), 2);
  EXPECT_FALSE(g2.has_u_bounds());
}

TEST(Issue226CriticalTest, GnmsMultiThreadPropagatesExceptionsSafely) {
  DiscreteDynamics bad_dyn(
      2, 1,
      [](double, const ConstVectorRef& x, const ConstVectorRef&, VectorRef xn) {
        xn = x;
        if (x(0) > 100.0) {
          throw std::runtime_error("boom");
        }
      },
      [](double, const ConstVectorRef&, const ConstVectorRef&, MatrixRef A,
         MatrixRef B) {
        A.setIdentity();
        B.setZero();
      });
  CostModel cost = CostModel::Quadratic(
      Matrix::Identity(2, 2), Matrix::Identity(1, 1), Matrix::Identity(2, 2));
  GNMS::Options opts;
  opts.num_threads = 3;
  GNMS gnms(bad_dyn, cost, 8, 0.05, opts);
  std::vector<Vector> x_bad(9, Vector::Zero(2));
  x_bad[6](0) = 200.0;  // Triggers inside worker thread (not thread 0).
  gnms.SetInitialGuess(x_bad, std::vector<Vector>(8, Vector::Zero(1)));
  StateFeedbackPolicy pol;
  EXPECT_THROW((void)gnms.Solve(Vector::Zero(2), pol), std::runtime_error);
}

TEST(Issue226CriticalTest, GnmsMpcPrepareFeedbackClosesLoopWithMeasurement) {
  DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 1.0, 0.1, 0.1);
  CostModel cost = CostModel::Quadratic(Matrix::Identity(2, 2) * 2.0,
                                        Matrix::Identity(1, 1) * 0.05,
                                        Matrix::Identity(2, 2) * 5.0);
  GnmsMPC mpc(lti, cost, 10, 0.1, GnmsMPC::DefaultOptions());
  Vector u(1);
  (void)mpc.Prepare(0.0);
  Vector x_meas(2);
  x_meas << 4.0, 0.0;
  mpc.Feedback(x_meas, u);
  (void)mpc.Prepare(0.1);
  // x_nom[0] at t=0.1 must be propagated from measured x_meas (near 4.0),
  // NOT stuck near 0.0.
  EXPECT_GT(mpc.solver().x_trajectory().front()(0), 2.5);
}

TEST(Issue226BatchBTest, SymmetrizeAndAdAndMathFixes) {
  // #11: Asymmetric matrix symmetrization without aliasing corruption.
  Matrix M(2, 2);
  M << 1.0, 10.0, 0.0, 1.0;
  detail::SymmetrizeInPlace(M);
  EXPECT_DOUBLE_EQ(M(0, 1), 5.0);
  EXPECT_DOUBLE_EQ(M(1, 0), 5.0);

  // #15, #68, #86: AD edge cases, division scaling, and mixed types.
  using D2 = Dual<2>;
  const D2 x0 = D2::Seed(0.0, 0);
  const D2 neg2 = D2::Seed(-2.0, 0);
  const D2 exp2(2.0);
  EXPECT_DOUBLE_EQ(ad::pow(neg2, exp2).grad[0], -4.0);
  EXPECT_DOUBLE_EQ(ad::pow(neg2, exp2).grad[1], 0.0);
  EXPECT_DOUBLE_EQ(ad::pow(x0, exp2).grad[0], 0.0);
  EXPECT_DOUBLE_EQ(ad::pow(x0, exp2).grad[1], 0.0);
  EXPECT_DOUBLE_EQ(ad::pow(x0, 0.0).grad[0], 0.0);
  EXPECT_DOUBLE_EQ(ad::sqrt(x0).grad[1], 0.0);
  EXPECT_DOUBLE_EQ(ad::atan2(x0, D2::Seed(0.0, 1)).grad[0], 0.0);
  EXPECT_DOUBLE_EQ(ad::atan2(x0, D2::Seed(0.0, 1)).grad[1], 0.0);
  EXPECT_DOUBLE_EQ(ad::atan2(1.0, D2::Seed(1.0, 0)).grad[0], -0.5);
  EXPECT_DOUBLE_EQ(ad::atan2(D2::Seed(1.0, 0), 1.0).grad[0], 0.5);
  EXPECT_NEAR(ad::pow(2.0, D2::Seed(3.0, 1)).grad[1], 8.0 * std::log(2.0),
              1e-12);
  // #68: Dual /= under extreme denominator scales.
  const D2 big = D2::Seed(1e200, 0);
  const D2 big_d = D2::Seed(2e200, 1);
  const D2 q_big = big / big_d;
  EXPECT_DOUBLE_EQ(q_big.val, 0.5);
  EXPECT_TRUE(std::isfinite(q_big.grad[0]));
}

TEST(Issue226BatchBTest, PidControlPolicyAndIoFixes) {
  // #16: Negative ki anti-windup.
  PID::Parameters pp;
  pp.kp = 0.0;
  pp.ki = -10.0;
  pp.u_min = -1.0;
  pp.u_max = 1.0;
  pp.dt = 0.1;
  PID pid(pp);
  pid.SetSetpoint(0.0);
  // error = -5 -> raw_u = +5 > u_max; ki * error = +50 > 0 -> freezes integral.
  for (int i = 0; i < 20; ++i) {
    EXPECT_DOUBLE_EQ(pid.Compute(5.0, 0.0, 0.1), 1.0);
  }
  EXPECT_LE(std::abs(pid.integral_error()), 0.6);

  // #65, #66: Default Reset() has no derivative kick; dt=0/NaN throws.
  PID::Parameters pp2;
  pp2.kd = 1.0;
  pp2.dt = 0.1;
  PID pid2(pp2);
  pid2.Reset();
  EXPECT_DOUBLE_EQ(pid2.ComputeFromState(10.0, 0.1), 0.0);
  EXPECT_THROW((void)pid2.Compute(0.0, 0.0, 0.0), std::invalid_argument);
  EXPECT_THROW(
      (void)pid2.Compute(0.0, 0.0, std::numeric_limits<double>::quiet_NaN()),
      std::invalid_argument);

  // #12: Policy NaN rejection.
  StateFeedbackPolicy pol(1, 1, 2, InterpolationType::kLinear);
  pol.SetTimeStep(0, 0.0, Vector::Zero(1), Vector::Zero(1), Matrix::Zero(1, 1));
  pol.SetTimeStep(1, 1.0, Vector::Zero(1), Vector::Zero(1), Matrix::Zero(1, 1));
  Vector u_out(1);
  EXPECT_THROW(pol.Evaluate(std::numeric_limits<double>::quiet_NaN(),
                            Vector::Zero(1), u_out),
               std::invalid_argument);

  // #17, #73: IO validation and JSON control char escaping.
  io::TrajectoryRecord bad_rec;
  bad_rec.x = {Vector::Zero(2), Vector::Zero(1)};
  bad_rec.u = {Vector::Zero(1)};
  EXPECT_THROW((void)io::TrajectoryToCsv(bad_rec), std::invalid_argument);
  io::TrajectoryRecord good_rec;
  good_rec.x = {Vector::Zero(2)};
  io::DiagnosticsRecord diag;
  diag.solver = std::string("s\b\f\x01");
  const std::string json_s = io::TrajectoryToJson(good_rec, &diag);
  EXPECT_NE(json_s.find("\\b\\f\\u0001"), std::string::npos);
}

TEST(Issue226BatchBTest, DynamicsIntegratorsFiltersAndGeometryFixes) {
  // #13: FromSwitched validates initial_mode even when early switch <= -1e300.
  DiscreteDynamics m0 =
      DiscreteDynamics::FromLTI(Matrix::Identity(2, 2), Matrix::Ones(2, 1));
  PhaseSequence bad_seq(99);
  bad_seq.AddSwitch(-1e308, 0);
  EXPECT_THROW((void)DiscreteDynamics::FromSwitched(2, 1, {m0}, bad_seq),
               std::out_of_range);

  // #14: FromLTI in-place Evaluate(t, x, u, x) with swap matrix.
  Matrix A_swap(2, 2);
  A_swap << 0.0, 1.0, 1.0, 0.0;
  DiscreteDynamics swap_dyn =
      DiscreteDynamics::FromLTI(A_swap, Matrix::Zero(2, 1));
  Vector x_inplace(2);
  x_inplace << 1.0, 2.0;
  swap_dyn.Evaluate(0.0, x_inplace, Vector::Zero(1), x_inplace);
  EXPECT_DOUBLE_EQ(x_inplace(0), 2.0);
  EXPECT_DOUBLE_EQ(x_inplace(1), 1.0);

  // #18: ExactDiscretize rejects non-finite A_c / B_c.
  Matrix A_inf =
      Matrix::Constant(2, 2, std::numeric_limits<double>::infinity());
  EXPECT_THROW((void)ExactDiscretize(A_inf, Matrix::Zero(2, 1), 0.1),
               std::invalid_argument);

  // #19: ODE45 analytic Jacobian propagation + non-finite t1 + stiff min_dt.
  ODE45Integrator ode45(
      1, 1,
      [](double, const ConstVectorRef& x, const ConstVectorRef& u,
         VectorRef dx) { dx(0) = -x(0) + u(0); },
      [](double, const ConstVectorRef&, const ConstVectorRef&, MatrixRef A,
         MatrixRef B) {
        A(0, 0) = -1.0;
        B(0, 0) = 1.0;
      });
  DiscreteDynamics d45 = ode45.AsDiscreteDynamics(0.1);
  EXPECT_TRUE(d45.has_analytic_jacobian());
  Matrix A45(1, 1), B45(1, 1);
  d45.Linearize(0.0, Vector::Constant(1, 1.0), Vector::Constant(1, 0.5), A45,
                B45);
  EXPECT_NEAR(A45(0, 0), std::exp(-0.1), 1e-6);
  EXPECT_NEAR(B45(0, 0), 1.0 - std::exp(-0.1), 1e-6);
  Vector x45_out(1);
  EXPECT_THROW(
      (void)ode45.Integrate(0.0, std::numeric_limits<double>::infinity(),
                            Vector::Zero(1), Vector::Zero(1), x45_out),
      std::invalid_argument);

  // #64, #69, #70, #72, #71: Filters & Geometry.
  DisturbanceObserver dob;
  dob.ConfigureLinear(Matrix::Identity(1, 1), Matrix::Identity(1, 1),
                      Matrix::Identity(1, 1), Matrix::Identity(1, 1) * 0.01,
                      Matrix::Identity(1, 1) * 0.1,
                      Matrix::Identity(1, 1) * 0.01, Vector::Zero(1),
                      Vector::Zero(1), Matrix::Identity(2, 2));
  DisturbanceObserver dob_copy = dob;
  dob_copy.Predict(0.0, Vector::Constant(1, 1.0));
  dob_copy.Update(0.0, Vector::Constant(1, 1.5));
  EXPECT_DOUBLE_EQ(dob.state()(0), 0.0);

  UnscentedKalmanFilter::Options uopts;
  uopts.alpha = 1e-9;
  UnscentedKalmanFilter ukf;
  EXPECT_NO_THROW(ukf.Configure(
      m0, 1,
      [](double, const ConstVectorRef& x, VectorRef y) { y = x.head(1); },
      Matrix::Identity(2, 2), Matrix::Identity(1, 1), Vector::Zero(2),
      Matrix::Identity(2, 2), uopts));

  SteadyStateKalmanFilter sskf;
  EXPECT_TRUE(sskf.Configure(Matrix::Identity(1, 1), Matrix::Identity(1, 1),
                             Matrix::Identity(1, 1), Matrix::Identity(1, 1),
                             Matrix::Identity(1, 1), Vector::Zero(1)));
  EXPECT_FALSE(sskf.Configure(
      Matrix::Identity(1, 1) * 2.0, Matrix::Identity(1, 1), Matrix::Zero(1, 1),
      Matrix::Identity(1, 1), Matrix::Identity(1, 1), Vector::Zero(1)));
  EXPECT_NO_THROW((void)sskf.Update(Vector::Constant(1, 0.5)));

  QuantizationNoise qn(0.1);
  EXPECT_THROW((void)qn.Apply(std::numeric_limits<double>::quiet_NaN(), 0),
               std::invalid_argument);
  EXPECT_TRUE(std::isfinite(qn.Apply(0.15, 0)));

  Matrix tiny_pts(3, 3);
  tiny_pts << 0.0, 0.0, 0.0, 1e-8, 0.0, 1e-8, 0.0, 1e-8, 2e-8;
  EXPECT_NO_THROW((void)PlaneEstimator::Estimate(tiny_pts));
}

TEST(Issue226BatchCTest, CostConstraintsLqrAndLqocHpipmFixes) {
  // #20: CostTerm::Custom with nu == 0 must work without Eigen size assertion.
  CostTerm x_only = CostTerm::Custom(
      2, 0, [](double, const ConstVectorRef& x, const ConstVectorRef&) {
        return 0.5 * x.squaredNorm();
      });
  CostModel cm_comp = CostModel::Composite(2, 1);
  cm_comp.AddStageTerm(x_only);
  cm_comp.Resize(2, 1, 2);
  Matrix Q2(2, 2), R1(1, 1), P12(1, 2);
  Vector q2(2), r1(1);
  cm_comp.QuadraticizeStage(0, 0.0, Vector::Ones(2), Vector::Ones(1), Q2, R1,
                            P12, q2, r1);
  EXPECT_NEAR(q2(0), 1.0, 1e-4);

  // #54: Asymmetric 3x3 TaskSpacePosition weight symmetrization.
  Matrix W_asym(3, 3);
  W_asym << 2.0, 4.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 2.0;
  CostTerm ts_asym = CostTerm::TaskSpacePosition(
      3, 1,
      [](const ConstVectorRef& x, VectorRef p, MatrixRef J) {
        p = x;
        J.setIdentity();
      },
      W_asym, Vector::Zero(3));
  Matrix Q3(3, 3), R3(1, 1), P3(1, 3);
  Vector q3(3), r3(1);
  Vector x3(3);
  x3 << 1.0, 2.0, 0.0;
  ts_asym.QuadraticizeStage(0.0, x3, Vector::Zero(1), Q3, R3, P3, q3, r3);
  EXPECT_DOUBLE_EQ(Q3(0, 1), 2.0);
  EXPECT_DOUBLE_EQ(Q3(1, 0), 2.0);

  // #85: TimeActivation::Periodic duty=1.0 never returns inactive_weight.
  TimeActivation per_full = TimeActivation::Periodic(1.0, 1.0, 0.0, 1.0, 0.0);
  EXPECT_DOUBLE_EQ(per_full.Eval(-1e-17), 1.0);
  EXPECT_DOUBLE_EQ(per_full.Eval(1.0), 1.0);

  // #52: ConstraintSet AL equality Gauss-Newton Hessian when lam +
  // rho*(g-b)==0.
  ConstraintSet cs_eq;
  cs_eq.AddPathConstraint(
      1,
      [](double, const ConstVectorRef& x, const ConstVectorRef&, VectorRef g) {
        g(0) = x(0);
      },
      Vector::Zero(1), Vector::Zero(1),
      [](double, const ConstVectorRef&, const ConstVectorRef&, MatrixRef C,
         MatrixRef D) {
        C(0, 0) = 1.0;
        D.setZero();
      });
  cs_eq.Resize(1, 1, 2);
  Matrix Q_eq = Matrix::Zero(1, 1), R_eq = Matrix::Zero(1, 1),
         P_eq = Matrix::Zero(1, 1);
  Vector q_eq = Vector::Zero(1), r_eq = Vector::Zero(1);
  cs_eq.AddAugmentedLagrangianStageQuad(0, 0.0, 10.0, Vector::Zero(1),
                                        Vector::Zero(1), Q_eq, R_eq, P_eq, q_eq,
                                        r_eq);
  EXPECT_DOUBLE_EQ(Q_eq(0, 0), 10.0);

  // #53: CARE unsymmetrized R uses symmetric part.
  Matrix A_c = Matrix::Zero(1, 1), B_c = Matrix::Ones(1, 1),
         Q_c = Matrix::Ones(1, 1);
  Matrix R_c_asym(2, 2);
  R_c_asym << 2.0, 2.0, 0.0,
      2.0;  // sym = [[2,1],[1,2]] (SPD!), lower = [[2,0],[0,2]]
  Matrix B2_c(1, 2);
  B2_c << 1.0, 0.0;
  Matrix K2_c(2, 1), P1_c(1, 1);
  CARE care(1, 2);
  ASSERT_TRUE(care.Solve(A_c, B2_c, Q_c, R_c_asym, K2_c, P1_c));
  Matrix R_c_sym = 0.5 * (R_c_asym + R_c_asym.transpose());
  Matrix K2_ref(2, 1), P1_ref(1, 1);
  ASSERT_TRUE(care.Solve(A_c, B2_c, Q_c, R_c_sym, K2_ref, P1_ref));
  EXPECT_LT((K2_c - K2_ref).cwiseAbs().maxCoeff(), 1e-10);

  // #25: DARE r_regularization consistent in Doubling & ValueIteration even
  // with R = 0.
  DARE dare(1, 1);
  DARE::Options d_opts;
  d_opts.r_regularization = 0.25;
  Matrix Kd_doub(1, 1), Pd_doub(1, 1), Kd_vi(1, 1), Pd_vi(1, 1);
  ASSERT_TRUE(dare.Solve(Matrix::Ones(1, 1), Matrix::Ones(1, 1),
                         Matrix::Ones(1, 1), Matrix::Zero(1, 1), Kd_doub,
                         Pd_doub, d_opts));
  d_opts.method = DARE::Method::kValueIteration;
  ASSERT_TRUE(dare.Solve(Matrix::Ones(1, 1), Matrix::Ones(1, 1),
                         Matrix::Ones(1, 1), Matrix::Zero(1, 1), Kd_vi, Pd_vi,
                         d_opts));
  EXPECT_NEAR(Pd_doub(0, 0), Pd_vi(0, 0), 1e-8);
  EXPECT_NEAR(Kd_doub(0, 0), Kd_vi(0, 0), 1e-8);

  // #21-#24, #55, #57: LQOC & HPIPM fixes.
  if (LQOCSolver::HasHpipmSupport()) {
    LQOCProblem prob;
    prob.Resize(1, 1, 2, 0);
    for (std::size_t k = 0; k <= 2; ++k) {
      prob.Q[k] << 1.0;
      prob.q[k] << 0.0;
    }
    for (std::size_t k = 0; k < 2; ++k) {
      prob.A[k] << 1.0;
      prob.B[k] << 1.0;
      prob.b[k] << 0.0;
      prob.R[k] << 1.0;
      prob.r[k] << 1.0;
    }
    LQOCSolver ric_s, hp_s;
    LQOCSolver::Options o_r, o_h;
    o_r.backend = LQOCSolver::Backend::kRiccati;
    o_h.backend = LQOCSolver::Backend::kHpipm;
    o_r.regularization = 10.0;
    o_h.regularization = 10.0;
    ric_s.SetOptions(o_r);
    hp_s.SetOptions(o_h);
    LQOCProblem::Solution s_r, s_h;
    s_r.Resize(1, 1, 2);
    s_h.Resize(1, 1, 2);
    ASSERT_TRUE(ric_s.Solve(prob, s_r));
    ASSERT_TRUE(hp_s.Solve(prob, s_h));
    // #21: regularization adds only to R[k].
    EXPECT_NEAR(s_h.du[0](0), s_r.du[0](0), 1e-5);
    // #23: lam[0] matches Riccati lam[0].
    EXPECT_NEAR(s_h.lam[0](0), s_r.lam[0](0), 1e-5);

    // #22: freeze_allocations survives has_general_constraints toggling.
    LQOCProblem p_gen;
    p_gen.Resize(1, 1, 2, 1);
    for (std::size_t k = 0; k <= 2; ++k) {
      p_gen.Q[k] << 1.0;
      p_gen.C[k] << 1.0;
      p_gen.d_lb[k] << -5.0;
      p_gen.d_ub[k] << 5.0;
    }
    for (std::size_t k = 0; k < 2; ++k) {
      p_gen.A[k] << 1.0;
      p_gen.B[k] << 1.0;
      p_gen.R[k] << 1.0;
      p_gen.D[k] << 1.0;
    }
    p_gen.has_general_constraints = true;
    LQOCSolver hp_freeze;
    LQOCSolver::Options o_f;
    o_f.backend = LQOCSolver::Backend::kHpipm;
    o_f.freeze_allocations = true;
    hp_freeze.SetOptions(o_f);
    hp_freeze.Resize(1, 1, 2, 1);
    LQOCProblem::Solution s_f;
    s_f.Resize(1, 1, 2);
    EXPECT_TRUE(hp_freeze.Solve(p_gen, s_f));
    p_gen.has_general_constraints = false;
    EXPECT_TRUE(hp_freeze.Solve(p_gen, s_f));
    p_gen.has_general_constraints = true;
    EXPECT_TRUE(hp_freeze.Solve(p_gen, s_f));

    // #24: N == 1 with active terminal state bound yields accurate L[0].
    LQOCProblem p1;
    p1.Resize(1, 1, 1, 0);
    p1.Q[0] << 1.0;
    p1.Q[1] << 0.0;
    p1.A[0] << 1.0;
    p1.B[0] << 1.0;
    p1.b[0] << 1.0;
    p1.R[0] << 1.0;
    p1.has_x_bounds = true;
    p1.dx_lb[1] << -0.5;
    p1.dx_ub[1] << 0.0;  // active upper bound at x_1 = 0 => dx_1 = -dx_0
    LQOCSolver s1;
    LQOCSolver::Options o1;
    o1.backend = LQOCSolver::Backend::kHpipm;
    s1.SetOptions(o1);
    LQOCProblem::Solution sol1;
    sol1.Resize(1, 1, 1);
    ASSERT_TRUE(s1.Solve(p1, sol1));
    EXPECT_NEAR(sol1.L[0](0, 0), -1.0, 1e-4);
  }
}

TEST(Issue226BatchDTest, SolverValidationFunnelSocAlDmsAndMpcShiftFixes) {
  auto dyn = DiscreteDynamics::FromLTI((Matrix(1, 1) << 1.0).finished(),
                                       (Matrix(1, 1) << 0.1).finished());
  CostModel cost = CostModel::Quadratic((Matrix(1, 1) << 10.0).finished(),
                                        (Matrix(1, 1) << 0.1).finished(),
                                        (Matrix(1, 1) << 20.0).finished());

  // #59 / #61: Solver option & bound validation on Configure/SetOptions.
  {
    ILQR ilqr;
    ILQR::Options bad_opts;
    bad_opts.line_search_decay = 1.5;
    EXPECT_THROW(ilqr.Configure(dyn, cost, 10, 0.1, bad_opts),
                 std::invalid_argument);
    ILQR::Options nan_opts;
    nan_opts.cost_tolerance = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(ilqr.Configure(dyn, cost, 10, 0.1, nan_opts),
                 std::invalid_argument);
    EXPECT_THROW(ilqr.Configure(dyn, cost, 10, 0.0, ILQR::Options{}),
                 std::invalid_argument);

    ilqr.Configure(dyn, cost, 10, 0.1, ILQR::Options{});
    Vector lb(1), ub(1);
    lb << 2.0;
    ub << 1.0;
    EXPECT_THROW(ilqr.SetInputBounds(lb, ub), std::invalid_argument);
    EXPECT_THROW(ilqr.SetStateBounds(lb, ub), std::invalid_argument);

    GNMS gnms;
    GNMS::Options bad_gnms;
    bad_gnms.funnel_decay = 1.0;
    EXPECT_THROW(gnms.Configure(dyn, cost, 10, 0.1, bad_gnms),
                 std::invalid_argument);
    bad_gnms = GNMS::Options{};
    bad_gnms.al_rho_init = 0.0;
    EXPECT_THROW(gnms.Configure(dyn, cost, 10, 0.1, bad_gnms),
                 std::invalid_argument);
    bad_gnms = GNMS::Options{};
    bad_gnms.dx_trust_radius = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(gnms.Configure(dyn, cost, 10, 0.1, bad_gnms),
                 std::invalid_argument);

    // #61: Warm-start preservation after AddPathConstraint & ClearConstraints.
    gnms.Configure(dyn, cost, 6, 0.1, GNMS::Options::Offline());
    Vector x0_warm(1);
    x0_warm << 0.5;
    std::vector<Vector> u_guess(6, (Vector(1) << 0.42).finished());
    gnms.SetControlInitialGuess(x0_warm, u_guess);
    gnms.AddPathConstraint(
        1,
        [](double, const ConstVectorRef&, const ConstVectorRef& u,
           VectorRef g) { g(0) = u(0); },
        (Vector(1) << -5.0).finished(), (Vector(1) << 5.0).finished());
    EXPECT_NEAR(gnms.u_trajectory()[0](0), 0.42, 1e-12);
    gnms.ClearConstraints();
    EXPECT_NEAR(gnms.u_trajectory()[0](0), 0.42, 1e-12);
  }

  // #26 / #27 / #29 / #60: BoxRiccati with general constraints -> AL path,
  // non-latching across Solve() calls when switching back to kAuto.
  {
    Vector x0(1);
    x0 << 1.0;
    StateFeedbackPolicy policy;
    GNMS::Options opts = GNMS::Options::Offline();
    opts.qp_backend = LQOCSolver::Backend::kBoxRiccati;
    opts.al_max_iterations = 6;
    opts.constraint_tolerance = 1e-4;
    GNMS gnms(dyn, cost, 12, 0.1, opts);
    gnms.AddPathConstraint(
        1,
        [](double, const ConstVectorRef&, const ConstVectorRef& u,
           VectorRef g) { g(0) = u(0); },
        (Vector(1) << -0.5).finished(), (Vector(1) << 0.5).finished());
    auto res_box_al = gnms.Solve(x0, policy);
    EXPECT_LE(res_box_al.max_constraint_violation, 1e-3);
    for (std::size_t k = 0; k < 12; ++k) {
      EXPECT_LE(std::abs(gnms.u_trajectory()[k](0)), 0.5 + 1e-3);
    }

    // Same setup for ILQR with kBoxRiccati + general constraint (#27, #29,
    // #60).
    ILQR::Options iopts;
    iopts.qp_backend = LQOCSolver::Backend::kBoxRiccati;
    iopts.al_max_iterations = 6;
    iopts.constraint_tolerance = 1e-4;
    ILQR ilqr(dyn, cost, 12, 0.1, iopts);
    ilqr.AddPathConstraint(
        1,
        [](double, const ConstVectorRef&, const ConstVectorRef& u,
           VectorRef g) { g(0) = u(0); },
        (Vector(1) << -0.5).finished(), (Vector(1) << 0.5).finished());
    auto ires = ilqr.Solve(x0, policy);
    EXPECT_LE(ires.max_constraint_violation, 1e-3);

    // #26: Switching back to kAuto re-enables direct HPIPM without latching.
    if (LQOCSolver::HasHpipmSupport()) {
      opts.qp_backend = LQOCSolver::Backend::kAuto;
      gnms.SetOptions(opts);
      auto res_auto = gnms.Solve(x0, policy);
      EXPECT_LE(res_auto.max_constraint_violation, 1e-4);
    }
  }

  // #28 / #61: Funnel small initial threshold + multiple SOC steps on nonlinear
  // double integrator defect reduction.
  {
    auto nl_dyn = DiscreteDynamics(2, 1,
                                   [](double, const ConstVectorRef& x,
                                      const ConstVectorRef& u, VectorRef xn) {
                                     xn(0) = x(0) + 0.05 * x(1);
                                     xn(1) =
                                         x(1) + 0.05 * (-std::sin(x(0)) + u(0));
                                   });
    CostModel nl_cost =
        CostModel::Quadratic((Matrix(2, 2) << 2.0, 0.0, 0.0, 0.2).finished(),
                             (Matrix(1, 1) << 0.05).finished(),
                             (Matrix(2, 2) << 10.0, 0.0, 0.0, 1.0).finished());
    GNMS::Options fopts = GNMS::Options::Offline();
    fopts.globalization = GNMS::GlobalizationMode::kFunnel;
    fopts.funnel_theta_max_init = 1e-5;  // intentionally tiny -> scaled up
    fopts.max_soc_steps = 2;
    GNMS gnms(nl_dyn, nl_cost, 25, 0.05, fopts);
    Vector x0(2);
    x0 << 1.2, 0.0;
    StateFeedbackPolicy policy;
    auto res = gnms.Solve(x0, policy);
    EXPECT_TRUE(res.converged);
    EXPECT_LE(res.final_defect_l1, 1e-5);
  }

  // #32: High-rate MPC clock accumulation shifts properly without stalling at
  // 0.
  {
    CostModel zero_cost = CostModel::Quadratic(
        Matrix::Zero(1, 1), Matrix::Zero(1, 1), Matrix::Zero(1, 1));
    GNMS::Options rti = GNMS::Options::Mpc();
    GnmsMPC mpc(dyn, zero_cost, 10, 0.1, rti);
    Vector x0(1);
    x0 << 0.0;
    std::vector<Vector> u_guess(10);
    for (std::size_t k = 0; k < 10; ++k) {
      u_guess[k] = (Vector(1) << static_cast<double>(k + 1)).finished();
    }
    mpc.Reset(x0, u_guess, 0.0);
    Vector u0(1);
    for (int i = 1; i <= 8; ++i) {
      mpc.Step(0.025 * static_cast<double>(i), x0, u0);
    }
    // t = 0.20s -> 2 full 0.1s shifts from initial guess starting at 1..10,
    // so u_trajectory[0] shifted from 1.0 -> 3.0.
    EXPECT_NEAR(mpc.solver().u_trajectory()[0](0), 3.0, 1e-4);
    // Bad non-finite timestamp throws cleanly (#32).
    EXPECT_THROW(mpc.Step(std::numeric_limits<double>::quiet_NaN(), x0, u0),
                 std::invalid_argument);
  }

  // #33 / #63: Unconfigured MPC/GnmsMPC and Feedback-before-Prepare throw.
  {
    MPC uninit_mpc;
    Vector x0(1), u0(1);
    x0 << 0.0;
    EXPECT_THROW(uninit_mpc.Reset(), std::runtime_error);
    EXPECT_THROW(uninit_mpc.Step(0.0, x0, u0), std::runtime_error);

    GnmsMPC uninit_gnms;
    EXPECT_THROW(uninit_gnms.Reset(), std::runtime_error);
    EXPECT_THROW(uninit_gnms.Prepare(0.0), std::runtime_error);
    EXPECT_THROW(uninit_gnms.Feedback(x0, u0), std::runtime_error);

    GnmsMPC configured(dyn, cost, 5, 0.1);
    EXPECT_THROW(configured.Feedback(x0, u0), std::runtime_error);
    configured.Prepare(0.0);
    EXPECT_NO_THROW(configured.Feedback(x0, u0));
  }
}

TEST(CostModelTest, FeedforwardControlDerivativesAndIlqrStateBoxRecovery) {
  Matrix R(1, 1);
  R << 2.5;
  CostTerm ff = CostTerm::FeedforwardControl(
      2, 1, R,
      [](double /*t*/, const ConstVectorRef& x, VectorRef u_ff, MatrixRef J_x) {
        u_ff(0) = 3.0 * std::sin(x(0)) + 0.4 * x(1);
        J_x.setZero();
        J_x(0, 0) = 3.0 * std::cos(x(0));
        J_x(0, 1) = 0.4;
      },
      /*use_state_jacobian=*/true);

  Vector x(2), u(1);
  x << 0.7, -0.3;
  u << 1.25;

  Matrix Q(2, 2), R_q(1, 1), P(1, 2);
  Vector q(2), r(1);
  ff.QuadraticizeStage(0.0, x, u, MatrixRef(Q), MatrixRef(R_q), MatrixRef(P),
                       VectorRef(q), VectorRef(r));

  // Verify gradients q, r and Hessians Q, R, P against centered FD.
  constexpr double eps = 1e-6;
  const double f0 = ff.EvaluateStage(0.0, x, u);
  EXPECT_NEAR(f0, 0.5 * 2.5 * std::pow(1.25 - (3.0 * std::sin(0.7) - 0.12), 2),
              1e-12);
  for (int i = 0; i < 2; ++i) {
    Vector xp = x, xm = x;
    xp(i) += eps;
    xm(i) -= eps;
    const double grad_fd =
        (ff.EvaluateStage(0.0, xp, u) - ff.EvaluateStage(0.0, xm, u)) /
        (2.0 * eps);
    EXPECT_NEAR(q(i), grad_fd, 1e-7);
  }
  Vector up(1), um(1);
  up << u(0) + eps;
  um << u(0) - eps;
  EXPECT_NEAR(r(0),
              (ff.EvaluateStage(0.0, x, up) - ff.EvaluateStage(0.0, x, um)) /
                  (2.0 * eps),
              1e-7);
  EXPECT_EQ(ff.EvaluateTerminal(0.0, x), 0.0);
  // P = d(grad_u)/dx and Q is PSD (rank-1 Gauss-Newton).
  EXPECT_GE(Q.eigenvalues().real().minCoeff(), -1e-12);
  Matrix Q_r(2, 2), R_r(1, 1), P_r(1, 2);
  Vector q_r(2), r_r(1);
  for (int i = 0; i < 2; ++i) {
    Vector xp = x, xm = x;
    xp(i) += eps;
    xm(i) -= eps;
    ff.QuadraticizeStage(0.0, xp, u, MatrixRef(Q_r), MatrixRef(R_r),
                         MatrixRef(P_r), VectorRef(q_r), VectorRef(r_r));
    const double d_ru_dxi = (r_r(0) - r(0)) / eps;
    EXPECT_NEAR(P(0, i), d_ru_dxi, 1e-5);
  }

  // Generic double-integrator MPC with tight state bounds and zero-step jump:
  // ILQR must make progress cleanly instead of stalling at 0 iterations.
  DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 1.0, 0.1, 0.05);
  Matrix Qc = Matrix::Zero(2, 2);
  Qc.diagonal() << 800.0, 1.0;
  Matrix Rc = Matrix::Identity(1, 1) * 0.01;
  Vector x_ref(2);
  x_ref << 1.5, 0.0;
  CostModel cm = CostModel::Quadratic(Qc, Rc, Qc * 2.0, x_ref);
  ILQR::Options opts;
  opts.max_iterations = 10;
  ILQR ilqr(lti, cm, 20, 0.05, opts);
  Vector u_lb(1), u_ub(1), x_lb(2), x_ub(2);
  u_lb << -4.0;
  u_ub << 4.0;
  x_lb << -2.0, -0.5;
  x_ub << 2.0, 0.5;
  ilqr.SetInputBounds(u_lb, u_ub);
  ilqr.SetStateBounds(x_lb, x_ub);

  StateFeedbackPolicy pol(2, 1, 20);
  Vector x0(2);
  x0 << -0.5, 0.0;
  const auto res = ilqr.Solve(x0, pol);
  EXPECT_GT(res.iterations, 0);
  EXPECT_LT(res.final_cost, res.initial_cost);
}

TEST(IlqrParityTest,
     MultiThreadedMatchesSingleThreadedAndPropagatesExceptions) {
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = -9.81 * std::sin(x(0)) - 0.1 * x(1) + u(0);
                    });
  const double dt = 0.04;
  const int N = 28;
  DiscreteDynamics pend = rk4.AsDiscreteDynamics(dt, 2);

  Matrix Q = Matrix::Zero(2, 2);
  Q.diagonal() << 12.0, 1.2;
  Matrix R = Matrix::Identity(1, 1) * 0.05;
  Matrix Qf = Q * 5.0;
  CostModel cost = CostModel::Composite(2, 1);
  cost.AddStageTerm(CostTerm::Quadratic(Q, R, Vector::Zero(2), Vector::Zero(1),
                                        Matrix(), Qf));
  cost.AddTerminalTerm(CostTerm::Quadratic(Q, R, Vector::Zero(2),
                                           Vector::Zero(1), Matrix(), Qf));
  Vector u_lb(1), u_ub(1);
  u_lb << -7.0;
  u_ub << 7.0;
  cost.AddStageTerm(CostTerm::ControlBarrier(u_lb, u_ub, 4.0, 0.5, 0.2));

  ILQR::Options bad_opts;
  bad_opts.num_threads = 0;
  EXPECT_THROW((void)ILQR(pend, cost, N, dt, bad_opts), std::invalid_argument);

  ILQR::Options o1;
  o1.num_threads = 1;
  o1.qp_backend = LQOCSolver::Backend::kBoxRiccati;
  ILQR::Options o4 = o1;
  o4.num_threads = 4;

  ILQR s1(pend, cost, N, dt, o1);
  ILQR s4(pend, cost, N, dt, o4);
  s1.SetInputBounds(u_lb, u_ub);
  s4.SetInputBounds(u_lb, u_ub);

  Vector x0(2);
  x0 << 1.1, -0.3;
  StateFeedbackPolicy p1, p4;
  const auto r1 = s1.Solve(x0, p1);
  const auto r4 = s4.Solve(x0, p4);
  EXPECT_TRUE(r1.converged);
  EXPECT_TRUE(r4.converged);
  EXPECT_EQ(r1.iterations, r4.iterations);
  EXPECT_NEAR(r1.initial_cost, r4.initial_cost, 1e-12);
  EXPECT_NEAR(r1.final_cost, r4.final_cost, 1e-11);
  for (std::size_t k = 0; k < static_cast<std::size_t>(N); ++k) {
    EXPECT_LT((s1.x_trajectory()[k] - s4.x_trajectory()[k]).norm(), 1e-10);
    EXPECT_LT((s1.u_trajectory()[k] - s4.u_trajectory()[k]).norm(), 1e-10);
    EXPECT_LT((s1.feedback_gains()[k] - s4.feedback_gains()[k]).norm(), 1e-9);
  }
  EXPECT_LT((s1.x_trajectory().back() - s4.x_trajectory().back()).norm(),
            1e-10);

  // Worker exception propagation from non-main thread.
  std::atomic<int> call_count{0};
  DiscreteDynamics bad_dyn(
      2, 1,
      [](double, const ConstVectorRef& x, const ConstVectorRef&, VectorRef xn) {
        xn = x;
      },
      [&call_count](double t, const ConstVectorRef&, const ConstVectorRef&,
                    MatrixRef A, MatrixRef B) {
        ++call_count;
        if (t > 0.25) {
          throw std::runtime_error("ilqr_worker_boom");
        }
        A.setIdentity();
        B.setZero();
      });
  ILQR::Options o3;
  o3.num_threads = 3;
  ILQR s_bad(bad_dyn, CostModel::Quadratic(Q, R, Qf), 12, 0.05, o3);
  StateFeedbackPolicy p_bad;
  EXPECT_THROW((void)s_bad.Solve(Vector::Zero(2), p_bad), std::runtime_error);
  EXPECT_GT(call_count.load(), 0);

  // Confirm Phase 1 linearization actually dispatches across multiple threads.
  std::mutex tid_mu;
  std::set<std::thread::id> worker_tids;
  DiscreteDynamics tid_dyn(
      2, 1,
      [](double, const ConstVectorRef& x, const ConstVectorRef& u,
         VectorRef xn) {
        xn(0) = x(0) + 0.05 * x(1);
        xn(1) = x(1) + 0.05 * u(0);
      },
      [&tid_mu, &worker_tids](double, const ConstVectorRef&,
                              const ConstVectorRef&, MatrixRef A, MatrixRef B) {
        {
          const std::scoped_lock lock(tid_mu);
          worker_tids.insert(std::this_thread::get_id());
        }
        A.setIdentity();
        A(0, 1) = 0.05;
        B.setZero();
        B(1, 0) = 0.05;
      });
  ILQR s_tid(tid_dyn, CostModel::Quadratic(Q, R, Qf), 16, 0.05, o4);
  StateFeedbackPolicy p_tid;
  EXPECT_TRUE(s_tid.Solve(x0, p_tid).converged);
  EXPECT_GT(worker_tids.size(), 1u);
}

TEST(IlqrParityTest, ClosedLoopNominalRolloutStabilizesUnstableSystem) {
  // Open-loop unstable upright inverted pendulum over T = 2.4s
  // (exp(sqrt(9.81)*2.4) > 1800): open-loop rollout after a state perturbation
  // diverges dramatically, while closed-loop single-shooting nominal rollout
  // stays stabilized before iter 0.
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = 9.81 * std::sin(x(0)) - 0.05 * x(1) + u(0);
                    });
  const double dt = 0.04;
  const int N = 60;
  DiscreteDynamics inv_pend = rk4.AsDiscreteDynamics(dt, 2);

  Matrix Q = Matrix::Zero(2, 2);
  Q.diagonal() << 15.0, 1.5;
  Matrix R = Matrix::Identity(1, 1) * 0.05;
  Matrix Qf = Matrix::Zero(2, 2);
  Qf.diagonal() << 40.0, 4.0;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);

  ILQR::Options opts;
  opts.max_iterations = 30;
  opts.num_threads = 4;
  ILQR ilqr_cl(inv_pend, cost, N, dt, opts);
  Vector x0(2);
  x0 << 0.12, 0.0;
  StateFeedbackPolicy pol;
  const auto r0 = ilqr_cl.Solve(x0, pol, 0.0);
  ASSERT_TRUE(r0.converged);

  // Shift by 1 step and perturb state strongly from shifted nominal.
  const Vector x_shifted_nom = ilqr_cl.x_trajectory()[1];
  ilqr_cl.ShiftWarmStart(1);
  std::vector<Vector> u_shifted_only = ilqr_cl.u_trajectory();

  Vector x_pert = x_shifted_nom;
  x_pert(0) += 0.25;
  x_pert(1) -= 0.30;

  // Closed-loop single-shooting rollout stabilizes immediately at iteration 0.
  ILQR::Options one_iter = opts;
  one_iter.max_iterations = 1;
  ilqr_cl.SetOptions(one_iter);
  const auto r_cl = ilqr_cl.Solve(x_pert, pol, dt);
  EXPECT_LT(r_cl.initial_cost, 15.0);
  EXPECT_LT(ilqr_cl.x_trajectory().back().norm(), 0.05);

  // Compare against open-loop nominal rollout with the exact same shifted
  // u_nom.
  ILQR ilqr_ol(inv_pend, cost, N, dt, one_iter);
  ilqr_ol.SetInitialGuess(u_shifted_only);  // clears feedback -> open-loop
  StateFeedbackPolicy pol_ol;
  const auto r_ol = ilqr_ol.Solve(x_pert, pol_ol, dt);
  EXPECT_GT(r_ol.initial_cost, 100.0 * r_cl.initial_cost);

  // Closed-loop MPC under repeated impulse disturbances keeps upright pendulum
  // stabilized with bounded iterations and input saturation.
  ILQR::Options mpc_opts;
  mpc_opts.max_iterations = 3;
  mpc_opts.num_threads = 4;
  mpc_opts.qp_backend = LQOCSolver::Backend::kBoxRiccati;
  MPC mpc(inv_pend, cost, N, dt, mpc_opts);
  mpc.solver().SetInputBounds(Vector::Constant(1, -15.0),
                              Vector::Constant(1, 15.0));
  Vector x = x0;
  Vector u(1);
  for (int step = 0; step < 65; ++step) {
    if (step == 10 || step == 25) {
      x(0) += 0.22;
      x(1) -= 0.25;
    }
    const auto r_step = mpc.Step(static_cast<double>(step) * dt, x, u);
    EXPECT_TRUE(std::isfinite(r_step.final_cost));
    Vector x_next(2);
    inv_pend.Evaluate(static_cast<double>(step) * dt, x, u, x_next);
    x = x_next;
  }
  EXPECT_LT(x.norm(), 0.05);
  // Reset / SetConstantInitialGuess clears prior feedback policy cleanly.
  mpc.Reset();
  for (const auto& L : mpc.solver().feedback_gains()) {
    EXPECT_DOUBLE_EQ(L.norm(), 0.0);
  }
  mpc_opts.max_iterations = 25;
  mpc.solver().SetOptions(mpc_opts);
  const auto r_after_reset = mpc.Step(0.0, x0, u);
  EXPECT_TRUE(r_after_reset.converged);
}

TEST(FixedQpBudgetTest, PresetsAndMaxIterHandling) {
  static_assert(std::is_same_v<ILQR::Options, SolverOptions>);
  static_assert(std::is_same_v<GNMS::Options, SolverOptions>);
  static_assert(std::is_same_v<MPC::Options, SolverOptions>);
  static_assert(std::is_same_v<GnmsMPC::Options, SolverOptions>);

  EXPECT_FALSE(SolverOptions{}.qp_fixed_budget);
  EXPECT_FALSE(SolverOptions::Offline().qp_fixed_budget);
  EXPECT_EQ(SolverOptions::Offline().max_iterations,
            SolverOptions{}.max_iterations);
  EXPECT_EQ(SolverOptions::Offline().qp_max_iterations,
            LQOCSolver::Options{}.max_iterations);
  EXPECT_TRUE(SolverOptions::Mpc().qp_fixed_budget);
  EXPECT_TRUE(MPC::DefaultOptions().qp_fixed_budget);
  EXPECT_TRUE(GnmsMPC::DefaultOptions().qp_fixed_budget);
  EXPECT_EQ(MPC::DefaultOptions().max_iterations,
            GnmsMPC::DefaultOptions().max_iterations);

  const SolverOptions glob = SolverOptions::MpcGlobalized();
  EXPECT_EQ(glob.max_iterations, 5);
  EXPECT_EQ(glob.globalization, GlobalizationMode::kFunnel);
  EXPECT_TRUE(glob.qp_fixed_budget);

  const SolverOptions box = SolverOptions::MpcBox();
  EXPECT_EQ(box.qp_backend, LQOCSolver::Backend::kBoxRiccati);
  EXPECT_FALSE(box.soft_x_bounds);
  EXPECT_TRUE(box.qp_fixed_budget);

  const SolverOptions custom =
      SolverOptions::Mpc().WithMaxIterations(4).WithNumThreads(2).WithQpBudget(
          false, 40, 1e-6);
  EXPECT_EQ(custom.max_iterations, 4);
  EXPECT_EQ(custom.num_threads, 2);
  EXPECT_FALSE(custom.qp_fixed_budget);
  EXPECT_EQ(custom.qp_max_iterations, 40);
  EXPECT_DOUBLE_EQ(custom.qp_tolerance, 1e-6);

#ifdef CT_USE_HPIPM
  // Force HPIPM status == 1 (max_iter reached) on a tight bounded QP and
  // verify fixed_budget=false rejects it while fixed_budget=true accepts
  // the finite capped iterate on a single IPM pass.
  const int nx = 2;
  const int nu = 1;
  const int N = 15;
  LQOCProblem prob;
  prob.Resize(nx, nu, N);
  for (std::size_t k = 0; k < static_cast<std::size_t>(N); ++k) {
    prob.Q[k] = Matrix::Identity(nx, nx);
    prob.R[k] = Matrix::Identity(nu, nu) * 0.1;
    prob.q[k] << -1.0, 0.2;
    prob.A[k] << 1.0, 0.05, 0.0, 1.0;
    prob.B[k] << 0.00125, 0.05;
    prob.du_lb[k].setConstant(-0.4);
    prob.du_ub[k].setConstant(0.4);
    prob.dx_lb[k + 1] << -0.35, -0.8;
    prob.dx_ub[k + 1] << 0.35, 0.8;
  }
  prob.Q[static_cast<std::size_t>(N)] = Matrix::Identity(nx, nx) * 10.0;
  prob.q[static_cast<std::size_t>(N)] << -2.0, 0.0;
  prob.has_u_bounds = true;
  prob.has_x_bounds = true;

  LQOCProblem::Solution sol;
  sol.Resize(nx, nu, N);
  LQOCSolver solver;
  solver.Resize(nx, nu, N);

  LQOCSolver::Options offline_opts;
  offline_opts.backend = LQOCSolver::Backend::kHpipm;
  offline_opts.max_iterations = 1;
  offline_opts.tolerance = 1e-10;
  offline_opts.soft_x_bounds = true;
  offline_opts.fixed_budget = false;
  solver.SetOptions(offline_opts);
  EXPECT_FALSE(solver.Solve(prob, sol));
  EXPECT_EQ(solver.last_hpipm_status(), 1);

  LQOCSolver::Options rti_opts = offline_opts;
  rti_opts.fixed_budget = true;
  solver.SetOptions(rti_opts);
  EXPECT_TRUE(solver.Solve(prob, sol));
  EXPECT_EQ(solver.last_hpipm_status(), 1);
  EXPECT_EQ(solver.last_hpipm_iters(), 1);
  for (std::size_t k = 0; k < static_cast<std::size_t>(N); ++k) {
    EXPECT_TRUE(sol.du[k].allFinite());
    EXPECT_TRUE(sol.L[k].allFinite());
  }

  // End-to-end GnmsMPC and MPC succeed under tight qp_max_iterations=2 with
  // qp_fixed_budget=true.
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = -9.81 * std::sin(x(0)) - 0.1 * x(1) + u(0);
                    });
  const double dt = 0.04;
  DiscreteDynamics pend = rk4.AsDiscreteDynamics(dt, 2);
  CostModel cost =
      CostModel::Quadratic(Matrix::Identity(2, 2), Matrix::Identity(1, 1) * 0.1,
                           Matrix::Identity(2, 2) * 5.0);

  SolverOptions gm_opts = GnmsMPC::DefaultOptions();
  gm_opts.qp_max_iterations = 2;
  GnmsMPC gmpc(pend, cost, N, dt, gm_opts);
  gmpc.solver().SetInputBounds(Vector::Constant(1, -4.0),
                               Vector::Constant(1, 4.0));
  gmpc.solver().SetStateBounds(Vector::Constant(2, -1.5),
                               Vector::Constant(2, 1.5));
  Vector x0(2);
  x0 << 0.8, 0.0;
  Vector u_cmd(1);
  for (int k = 0; k < 5; ++k) {
    const auto r = gmpc.Step(static_cast<double>(k) * dt, x0, u_cmd);
    EXPECT_TRUE(std::isfinite(r.final_cost));
    EXPECT_TRUE(u_cmd.allFinite());
  }

  SolverOptions im_opts = MPC::DefaultOptions();
  im_opts.qp_max_iterations = 2;
  MPC impc(pend, cost, N, dt, im_opts);
  impc.solver().SetInputBounds(Vector::Constant(1, -4.0),
                               Vector::Constant(1, 4.0));
  impc.solver().SetStateBounds(Vector::Constant(2, -1.5),
                               Vector::Constant(2, 1.5));
  for (int k = 0; k < 5; ++k) {
    const auto r = impc.Step(static_cast<double>(k) * dt, x0, u_cmd);
    EXPECT_TRUE(std::isfinite(r.final_cost));
    EXPECT_TRUE(u_cmd.allFinite());
  }
#endif
}

TEST(NumericsTest, HpipmSparseBoundsAndSoftSlackInitialization) {
#ifdef CT_USE_HPIPM
  constexpr int kNx = 12;
  constexpr int kNu = 3;
  constexpr int kN = 20;
  const double inf = std::numeric_limits<double>::infinity();

  auto make_prob = [&]() {
    LQOCProblem prob;
    prob.Resize(kNx, kNu, kN);
    for (std::size_t k = 0; k < static_cast<std::size_t>(kN); ++k) {
      prob.Q[k] = Matrix::Identity(kNx, kNx) * 2.0;
      prob.Q[k](2, 2) = 18.0;
      prob.Q[k](7, 7) = 14.0;
      prob.R[k] = Matrix::Identity(kNu, kNu) * 0.05;
      prob.q[k].setZero();
      prob.q[k](2) = -4.0;
      prob.q[k](7) = 3.0;
      prob.A[k] = Matrix::Identity(kNx, kNx);
      prob.A[k](2, 3) = 0.04;
      prob.A[k](7, 8) = 0.04;
      prob.B[k] = Matrix::Zero(kNx, kNu);
      prob.B[k](3, 0) = 0.08;
      prob.B[k](8, 1) = 0.08;
      prob.B[k](0, 2) = 0.05;
      prob.du_lb[k] << -1.5, -1.5, -inf;
      prob.du_ub[k] << 1.5, 1.5, inf;
      prob.dx_lb[k + 1].setConstant(-inf);
      prob.dx_ub[k + 1].setConstant(inf);
      prob.dx_lb[k + 1](2) = -0.35;
      prob.dx_ub[k + 1](2) = 0.35;
      prob.dx_lb[k + 1](7) = -0.25;
      prob.dx_ub[k + 1](7) = 0.25;
    }
    prob.Q[static_cast<std::size_t>(kN)] = Matrix::Identity(kNx, kNx) * 5.0;
    prob.Q[static_cast<std::size_t>(kN)](2, 2) = 30.0;
    prob.dx_lb[static_cast<std::size_t>(kN)].setConstant(-inf);
    prob.dx_ub[static_cast<std::size_t>(kN)].setConstant(inf);
    prob.dx_lb[static_cast<std::size_t>(kN)](2) = -0.35;
    prob.dx_ub[static_cast<std::size_t>(kN)](2) = 0.35;
    prob.dx_lb[static_cast<std::size_t>(kN)](7) = -0.25;
    prob.dx_ub[static_cast<std::size_t>(kN)](7) = 0.25;
    prob.has_u_bounds = true;
    prob.has_x_bounds = true;
    return prob;
  };

  LQOCProblem sparse_prob = make_prob();
  LQOCProblem::Solution sparse_sol;
  sparse_sol.Resize(kNx, kNu, kN);

  LQOCSolver solver;
  solver.Resize(kNx, kNu, kN);
  LQOCSolver::Options opts;
  opts.backend = LQOCSolver::Backend::kHpipm;
  opts.max_iterations = 25;
  opts.tolerance = 1e-6;
  opts.soft_x_bounds = true;
  opts.x_slack_l1 = 500.0;
  opts.x_slack_l2 = 100.0;
  opts.warm_start = false;
  solver.SetOptions(opts);

  ASSERT_TRUE(solver.Solve(sparse_prob, sparse_sol));
  EXPECT_EQ(solver.last_hpipm_status(), 0);
  EXPECT_LE(solver.last_hpipm_iters(), 12);

  // Verify numerical equivalence against dense bounds on all coordinates.
  LQOCProblem dense_prob = make_prob();
  for (std::size_t k = 1; k <= static_cast<std::size_t>(kN); ++k) {
    for (int i = 0; i < kNx; ++i) {
      if (!std::isfinite(dense_prob.dx_lb[k](i))) {
        dense_prob.dx_lb[k](i) = -1e4;
        dense_prob.dx_ub[k](i) = 1e4;
      }
    }
  }
  LQOCProblem::Solution dense_sol;
  dense_sol.Resize(kNx, kNu, kN);
  LQOCSolver dense_solver;
  dense_solver.Resize(kNx, kNu, kN);
  dense_solver.SetOptions(opts);
  ASSERT_TRUE(dense_solver.Solve(dense_prob, dense_sol));
  EXPECT_EQ(dense_solver.last_hpipm_status(), 0);
  for (std::size_t k = 0; k < static_cast<std::size_t>(kN); ++k) {
    EXPECT_LT((sparse_sol.du[k] - dense_sol.du[k]).lpNorm<Eigen::Infinity>(),
              1e-4);
    const Vector dx_diff = sparse_sol.dx[k + 1] - dense_sol.dx[k + 1];
    EXPECT_LT(dx_diff.lpNorm<Eigen::Infinity>(), 1e-4);
  }

  // One-sided soft state bounds fallback must still converge cleanly at tight
  // tolerances.
  LQOCProblem onesided_prob = make_prob();
  for (std::size_t k = 1; k <= static_cast<std::size_t>(kN); ++k) {
    onesided_prob.dx_lb[k].setConstant(-inf);
    onesided_prob.dx_ub[k].setConstant(inf);
    onesided_prob.dx_ub[k](2) = 0.20;
    onesided_prob.dx_lb[k](7) = -0.20;
  }
  opts.tolerance = 1e-8;
  opts.max_iterations = 40;
  solver.SetOptions(opts);
  ASSERT_TRUE(solver.Solve(onesided_prob, sparse_sol));
  EXPECT_EQ(solver.last_hpipm_status(), 0);

  // All-infinite bounds with has_x_bounds=true degrade cleanly to nbx=0, ns=0.
  for (std::size_t k = 1; k <= static_cast<std::size_t>(kN); ++k) {
    onesided_prob.dx_lb[k].setConstant(-inf);
    onesided_prob.dx_ub[k].setConstant(inf);
  }
  ASSERT_TRUE(solver.Solve(onesided_prob, sparse_sol));
  EXPECT_EQ(solver.last_hpipm_status(), 0);
#endif
}

TEST(NumericsTest, HpipmSparseBoundsWithGeneralConstraintsAndShift) {
#ifdef CT_USE_HPIPM
  constexpr int kNx = 6;
  constexpr int kNu = 2;
  constexpr int kN = 10;
  constexpr int kNg = 2;
  const double inf = std::numeric_limits<double>::infinity();

  LQOCProblem prob;
  prob.Resize(kNx, kNu, kN, kNg);
  for (std::size_t k = 0; k < static_cast<std::size_t>(kN); ++k) {
    prob.Q[k] = Matrix::Identity(kNx, kNx) * 2.0;
    prob.R[k] = Matrix::Identity(kNu, kNu) * 0.2;
    prob.q[k].setConstant(-0.3);
    prob.A[k] = Matrix::Identity(kNx, kNx);
    prob.A[k](0, 1) = 0.05;
    prob.B[k] = Matrix::Zero(kNx, kNu);
    prob.B[k](1, 0) = 0.1;
    prob.B[k](3, 1) = 0.1;
    prob.du_lb[k] << -1.0, -inf;
    prob.du_ub[k] << 1.0, inf;
    prob.dx_lb[k + 1].setConstant(-inf);
    prob.dx_ub[k + 1].setConstant(inf);
    prob.dx_lb[k + 1](0) = -0.3;
    prob.dx_ub[k + 1](0) = 0.3;
    if (k != 4) {
      prob.dx_lb[k + 1](3) = -0.25;
      prob.dx_ub[k + 1](3) = 0.25;
    }
    prob.C[k].setZero();
    prob.C[k](0, 0) = 1.0;
    prob.C[k](1, 2) = 1.0;
    prob.D[k].setZero();
    prob.D[k](0, 0) = 0.5;
    prob.d_lb[k] << -0.8, -0.8;
    prob.d_ub[k] << 0.8, 0.8;
  }
  prob.Q[static_cast<std::size_t>(kN)] = Matrix::Identity(kNx, kNx) * 4.0;
  prob.dx_lb[static_cast<std::size_t>(kN)].setConstant(-inf);
  prob.dx_ub[static_cast<std::size_t>(kN)].setConstant(inf);
  prob.dx_lb[static_cast<std::size_t>(kN)](0) = -0.3;
  prob.dx_ub[static_cast<std::size_t>(kN)](0) = 0.3;
  prob.C[static_cast<std::size_t>(kN)].setZero();
  prob.C[static_cast<std::size_t>(kN)](0, 0) = 1.0;
  prob.d_lb[static_cast<std::size_t>(kN)] << -0.8, -inf;
  prob.d_ub[static_cast<std::size_t>(kN)] << 0.8, inf;
  prob.has_u_bounds = true;
  prob.has_x_bounds = true;
  prob.has_general_constraints = true;

  LQOCProblem::Solution sol;
  sol.Resize(kNx, kNu, kN);

  LQOCSolver solver;
  solver.Resize(kNx, kNu, kN, kNg);
  LQOCSolver::Options opts;
  opts.backend = LQOCSolver::Backend::kHpipm;
  opts.soft_x_bounds = true;
  opts.warm_start = true;
  opts.max_iterations = 30;
  opts.tolerance = 1e-6;
  solver.SetOptions(opts);

  ASSERT_TRUE(solver.Solve(prob, sol));
  EXPECT_EQ(solver.last_hpipm_status(), 0);
  EXPECT_TRUE(sol.L[0].allFinite());

  // Shift heterogeneous-stage duals/slacks cleanly and re-solve warm-started.
  solver.ShiftWarmStart(1);
  ASSERT_TRUE(solver.Solve(prob, sol));
  EXPECT_EQ(solver.last_hpipm_status(), 0);
  EXPECT_TRUE(sol.du[0].allFinite());
  EXPECT_TRUE(sol.L[0].allFinite());
#endif
}

TEST(NumericsTest, RtiSkipsTrailingRolloutInGnmsAndIlqr) {
  constexpr int kNx = 2;
  constexpr int kNu = 1;
  constexpr int kHorizon = 10;
  constexpr double kDt = 0.04;

  int eval_calls = 0;
  int lin_calls = 0;
  auto step_fn = [&](double, const ConstVectorRef& x, const ConstVectorRef& u,
                     VectorRef x_next) {
    ++eval_calls;
    const double acc = -9.81 * std::sin(x(0)) - 0.1 * x(1) + u(0);
    x_next(0) = x(0) + kDt * x(1) + 0.5 * kDt * kDt * acc;
    x_next(1) = x(1) + kDt * acc;
  };
  auto lin_fn = [&](double, const ConstVectorRef& x, const ConstVectorRef&,
                    MatrixRef A, MatrixRef B) {
    ++lin_calls;
    const double da_dx0 = -9.81 * std::cos(x(0));
    const double da_dx1 = -0.1;
    A << 1.0 + 0.5 * kDt * kDt * da_dx0, kDt + 0.5 * kDt * kDt * da_dx1,
        kDt * da_dx0, 1.0 + kDt * da_dx1;
    B << 0.5 * kDt * kDt, kDt;
  };

  DiscreteDynamics dyn(kNx, kNu, step_fn, lin_fn);
  Matrix Q = Matrix::Zero(kNx, kNx);
  Q.diagonal() << 15.0, 1.5;
  Matrix R = Matrix::Identity(kNu, kNu) * 0.05;
  Matrix Qf = Matrix::Zero(kNx, kNx);
  Qf.diagonal() << 30.0, 3.0;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);

  auto verify_controller = [&](auto tag, LQOCSolver::Backend backend,
                               bool split_rti, bool with_x_bounds) {
    using ControllerT = decltype(tag);
    SolverOptions opts = SolverOptions::Mpc().WithQpBackend(backend);
    ControllerT mpc(dyn, cost, kHorizon, kDt, opts);
    if (backend != LQOCSolver::Backend::kRiccati) {
      mpc.solver().SetInputBounds(Vector::Constant(1, -6.0),
                                  Vector::Constant(1, 6.0));
    }
    if (with_x_bounds) {
      mpc.solver().SetStateBounds(Vector::Constant(2, -1.5),
                                  Vector::Constant(2, 1.5));
    }
    Vector x(2);
    x << 0.8, 0.0;
    mpc.Reset(x,
              std::vector<Vector>(static_cast<std::size_t>(kHorizon),
                                  Vector::Zero(1)),
              0.0);
    if (split_rti) {
      eval_calls = 0;
      lin_calls = 0;
      const auto pr0 = mpc.Prepare(0.0);
      EXPECT_EQ(pr0.iterations, 1);
      EXPECT_EQ(eval_calls, kHorizon);
      EXPECT_EQ(lin_calls, kHorizon);
    }

    Vector u0(1);
    Vector x_next(2);
    for (int k = 0; k < 50; ++k) {
      const double t = static_cast<double>(k) * kDt;
      eval_calls = 0;
      lin_calls = 0;
      if (split_rti) {
        mpc.Feedback(x, u0);
        const auto pr = mpc.Prepare(t + kDt);
        EXPECT_EQ(pr.iterations, 1);
        EXPECT_EQ(eval_calls, kHorizon + 1);  // 1 prediction + horizon rollout
      } else {
        const auto r = mpc.Step(t, x, u0);
        EXPECT_EQ(r.iterations, 1);
        EXPECT_EQ(eval_calls, kHorizon);
      }
      EXPECT_EQ(lin_calls, kHorizon);
      if (backend != LQOCSolver::Backend::kRiccati) {
        EXPECT_LE(std::abs(u0(0)), 6.0 + 1e-9);
      }
      dyn.Evaluate(t, x, u0, x_next);
      x = x_next;
    }
    EXPECT_LT(x.norm(), 0.15);
  };

  for (const auto backend :
       {LQOCSolver::Backend::kRiccati, LQOCSolver::Backend::kBoxRiccati}) {
    verify_controller(GnmsMPC{}, backend, false, false);
    verify_controller(MPC{}, backend, false, false);
    verify_controller(GnmsMPC{}, backend, true, false);
    verify_controller(MPC{}, backend, true, false);
  }
  // ILQR with kBoxRiccati + state bounds uses single-pass AL penalty under RTI.
  verify_controller(MPC{}, LQOCSolver::Backend::kBoxRiccati, false, true);
#ifdef CT_USE_HPIPM
  verify_controller(GnmsMPC{}, LQOCSolver::Backend::kHpipm, false, true);
  verify_controller(MPC{}, LQOCSolver::Backend::kHpipm, false, true);
  verify_controller(GnmsMPC{}, LQOCSolver::Backend::kHpipm, true, true);
  verify_controller(MPC{}, LQOCSolver::Backend::kHpipm, true, true);
#endif
}

TEST(NumericsTest, HpipmWorkspaceCacheInvalidatesSlackAndArgs) {
#ifndef CT_USE_HPIPM
  GTEST_SKIP() << "HPIPM support disabled";
#else
  constexpr int kNx = 2;
  constexpr int kNu = 1;
  constexpr int kN = 8;

  LQOCProblem prob;
  prob.Resize(kNx, kNu, kN);
  for (std::size_t k = 0; k < static_cast<std::size_t>(kN); ++k) {
    prob.Q[k] = Matrix::Identity(kNx, kNx);
    prob.R[k] = Matrix::Identity(kNu, kNu) * 0.1;
    prob.A[k] << 1.0, 0.05, 0.0, 1.0;
    prob.B[k] << 0.00125, 0.05;
    prob.q[k] << -1.0, 0.0;
    prob.du_lb[k].setConstant(-1.0);
    prob.du_ub[k].setConstant(1.0);
    prob.dx_lb[k + 1] << -0.01, -1.0;
    prob.dx_ub[k + 1] << 0.01, 1.0;
  }
  prob.Q[static_cast<std::size_t>(kN)] = Matrix::Identity(kNx, kNx) * 10.0;
  prob.q[static_cast<std::size_t>(kN)] << -3.0, 0.0;
  prob.has_u_bounds = true;
  prob.has_x_bounds = true;

  LQOCSolver solver;
  solver.Resize(kNx, kNu, kN);
  LQOCSolver::Options opts;
  opts.backend = LQOCSolver::Backend::kHpipm;
  opts.soft_x_bounds = true;
  opts.x_slack_l1 = 0.5;
  opts.x_slack_l2 = 0.1;
  opts.warm_start = true;
  opts.max_iterations = 40;
  opts.tolerance = 1e-10;
  solver.SetOptions(opts);

  LQOCProblem::Solution sol_low_1, sol_low_2, sol_high;
  sol_low_1.Resize(kNx, kNu, kN);
  sol_low_2.Resize(kNx, kNu, kN);
  sol_high.Resize(kNx, kNu, kN);

  ASSERT_TRUE(solver.Solve(prob, sol_low_1));
  ASSERT_TRUE(solver.Solve(prob, sol_low_2));
  EXPECT_NEAR((sol_low_1.du[0] - sol_low_2.du[0]).norm(), 0.0, 1e-5);

  // Raise slack weights: cached Zl/Zu/zl/zu must refresh immediately.
  opts.x_slack_l1 = 5000.0;
  opts.x_slack_l2 = 1000.0;
  solver.SetOptions(opts);
  ASSERT_TRUE(solver.Solve(prob, sol_high));
  EXPECT_LT(sol_high.dx[static_cast<std::size_t>(kN)](0),
            sol_low_1.dx[static_cast<std::size_t>(kN)](0) - 5e-3);
#endif
}

TEST(NumericsTest, IntegratorsFusedStepAndLinearizeAccuracyAndCounts) {
  constexpr int kNx = 2;
  constexpr int kNu = 1;
  int ode_calls = 0;
  int jac_calls = 0;
  int fused_calls = 0;

  auto eval_ode = [&](double /*t*/, const ConstVectorRef& x,
                      const ConstVectorRef& u, VectorRef xdot) {
    ++ode_calls;
    xdot(0) = x(1);
    xdot(1) = -2.0 * std::sin(x(0)) - 0.15 * x(1) + u(0);
  };
  auto eval_jac = [&](double /*t*/, const ConstVectorRef& x,
                      const ConstVectorRef& /*u*/, MatrixRef A, MatrixRef B) {
    ++jac_calls;
    A << 0.0, 1.0, -2.0 * std::cos(x(0)), -0.15;
    B << 0.0, 1.0;
  };
  auto eval_fused = [&](double /*t*/, const ConstVectorRef& x,
                        const ConstVectorRef& u, VectorRef xdot, MatrixRef A,
                        MatrixRef B) {
    ++fused_calls;
    xdot(0) = x(1);
    xdot(1) = -2.0 * std::sin(x(0)) - 0.15 * x(1) + u(0);
    A << 0.0, 1.0, -2.0 * std::cos(x(0)), -0.15;
    B << 0.0, 1.0;
  };

  Vector x0(kNx), u0(kNu);
  x0 << 0.45, -0.35;
  u0 << 0.75;
  const double dt = 0.04;
  Vector xn_sep(kNx), xn_fused(kNx), xn_disc(kNx);
  Matrix A_sep(kNx, kNx), B_sep(kNx, kNu);
  Matrix A_fused(kNx, kNx), B_fused(kNx, kNu);
  Matrix A_disc(kNx, kNx), B_disc(kNx, kNu);

  auto reset_counts = [&]() {
    ode_calls = 0;
    jac_calls = 0;
    fused_calls = 0;
  };

  // 1. RK4Integrator (2 substeps): separate requires 8+8 ODE; fused requires 8.
  {
    RK4Integrator rk4(kNx, kNu, eval_ode, eval_jac);
    reset_counts();
    rk4.Step(0.0, dt, x0, u0, VectorRef(xn_sep), 2);
    EXPECT_EQ(ode_calls, 8);
    rk4.LinearizeStep(0.0, dt, x0, u0, MatrixRef(A_sep), MatrixRef(B_sep), 2);
    EXPECT_EQ(ode_calls, 15);
    EXPECT_EQ(jac_calls, 8);

    reset_counts();
    rk4.StepAndLinearize(0.0, dt, x0, u0, VectorRef(xn_fused),
                         MatrixRef(A_fused), MatrixRef(B_fused), 2);
    EXPECT_EQ(ode_calls, 8);
    EXPECT_EQ(jac_calls, 8);
    EXPECT_LT((xn_fused - xn_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((A_fused - A_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((B_fused - B_sep).cwiseAbs().maxCoeff(), 1e-12);

    RK4Integrator rk4_fused(kNx, kNu, eval_ode, eval_jac, eval_fused);
    DiscreteDynamics disc = rk4_fused.AsDiscreteDynamics(dt, 2);
    ASSERT_TRUE(disc.has_fused_eval_and_linearize());
    reset_counts();
    disc.EvaluateAndLinearize(0.0, x0, u0, VectorRef(xn_disc),
                              MatrixRef(A_disc), MatrixRef(B_disc));
    EXPECT_EQ(ode_calls, 0);
    EXPECT_EQ(jac_calls, 0);
    EXPECT_EQ(fused_calls, 8);
    EXPECT_LT((xn_disc - xn_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((A_disc - A_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((B_disc - B_sep).cwiseAbs().maxCoeff(), 1e-12);
  }

  // 2. SemiImplicitEulerIntegrator (velocity_is_qdot = true and false).
  for (const bool qdot_eq_v : {true, false}) {
    SemiImplicitEulerIntegrator sie(1, 1, kNu, eval_ode, eval_jac, qdot_eq_v,
                                    eval_fused);
    reset_counts();
    sie.Step(0.0, dt, x0, u0, VectorRef(xn_sep), 2);
    sie.LinearizeStep(0.0, dt, x0, u0, MatrixRef(A_sep), MatrixRef(B_sep), 2);
    const int expected_fused = qdot_eq_v ? 2 : 4;

    reset_counts();
    sie.StepAndLinearize(0.0, dt, x0, u0, VectorRef(xn_fused),
                         MatrixRef(A_fused), MatrixRef(B_fused), 2);
    EXPECT_EQ(ode_calls, 0);
    EXPECT_EQ(jac_calls, 0);
    EXPECT_EQ(fused_calls, expected_fused);
    EXPECT_LT((xn_fused - xn_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((A_fused - A_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((B_fused - B_sep).cwiseAbs().maxCoeff(), 1e-12);

    DiscreteDynamics disc = sie.AsDiscreteDynamics(dt, 2);
    ASSERT_TRUE(disc.has_fused_eval_and_linearize());
    reset_counts();
    disc.EvaluateAndLinearize(0.0, x0, u0, VectorRef(xn_disc),
                              MatrixRef(A_disc), MatrixRef(B_disc));
    EXPECT_EQ(ode_calls, 0);
    EXPECT_EQ(jac_calls, 0);
    EXPECT_EQ(fused_calls, expected_fused);
    EXPECT_LT((xn_disc - xn_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((A_disc - A_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((B_disc - B_sep).cwiseAbs().maxCoeff(), 1e-12);
  }

  // 3. ImplicitEulerIntegrator (analytic Jacobian AND FD-IFT modes).
  for (const bool use_analytic : {true, false}) {
    ImplicitEulerIntegrator ie(
        kNx, kNu, eval_ode,
        use_analytic ? LinearizeFn(eval_jac) : LinearizeFn(nullptr));
    reset_counts();
    ie.Step(0.0, dt, x0, u0, VectorRef(xn_sep), 2);
    const int ode_step = ode_calls;
    const int jac_step = jac_calls;
    reset_counts();
    ie.LinearizeStep(0.0, dt, x0, u0, MatrixRef(A_sep), MatrixRef(B_sep), 2);
    const int ode_lin = ode_calls;
    const int jac_lin = jac_calls;

    // Fused StepAndLinearize performs only ONE Newton solve (not Step + Lin).
    reset_counts();
    ie.StepAndLinearize(0.0, dt, x0, u0, VectorRef(xn_fused),
                        MatrixRef(A_fused), MatrixRef(B_fused), 2);
    EXPECT_EQ(ode_calls, ode_lin);
    EXPECT_EQ(jac_calls, jac_lin);
    EXPECT_LT(ode_calls, ode_step + ode_lin);
    if (use_analytic) {
      EXPECT_LT(jac_calls, jac_step + jac_lin);
    }
    EXPECT_LT((xn_fused - xn_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((A_fused - A_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((B_fused - B_sep).cwiseAbs().maxCoeff(), 1e-12);

    DiscreteDynamics disc = ie.AsDiscreteDynamics(dt, 2);
    ASSERT_TRUE(disc.has_fused_eval_and_linearize());
    reset_counts();
    disc.EvaluateAndLinearize(0.0, x0, u0, VectorRef(xn_disc),
                              MatrixRef(A_disc), MatrixRef(B_disc));
    EXPECT_EQ(ode_calls, ode_lin);
    EXPECT_EQ(jac_calls, jac_lin);
    EXPECT_LT((xn_disc - xn_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((A_disc - A_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((B_disc - B_sep).cwiseAbs().maxCoeff(), 1e-12);
  }

  // 4. ODE45Integrator: single adaptive integration pass for StepAndLinearize.
  {
    ODE45Integrator ode45(kNx, kNu, eval_ode, eval_jac);
    reset_counts();
    ode45.Step(0.0, dt, x0, u0, VectorRef(xn_sep));
    const int ode_only = ode_calls;
    ode45.LinearizeStep(0.0, dt, x0, u0, MatrixRef(A_sep), MatrixRef(B_sep));

    reset_counts();
    ode45.StepAndLinearize(0.0, dt, x0, u0, VectorRef(xn_fused),
                           MatrixRef(A_fused), MatrixRef(B_fused));
    EXPECT_EQ(ode_calls, ode_only);
    EXPECT_LT((xn_fused - xn_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((A_fused - A_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((B_fused - B_sep).cwiseAbs().maxCoeff(), 1e-12);

    ODE45Integrator ode45_fused(kNx, kNu, eval_ode, nullptr, eval_fused);
    DiscreteDynamics disc = ode45_fused.AsDiscreteDynamics(dt);
    ASSERT_TRUE(disc.has_fused_eval_and_linearize());
    reset_counts();
    disc.EvaluateAndLinearize(0.0, x0, u0, VectorRef(xn_disc),
                              MatrixRef(A_disc), MatrixRef(B_disc));
    EXPECT_EQ(ode_calls, ode_only);
    EXPECT_GT(fused_calls, 0);
    EXPECT_LT((xn_disc - xn_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((A_disc - A_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((B_disc - B_sep).cwiseAbs().maxCoeff(), 1e-12);
  }

  // 5. Switched dynamics propagates fused evaluation per mode.
  {
    SemiImplicitEulerIntegrator sie(1, 1, kNu, eval_ode, eval_jac, true,
                                    eval_fused);
    DiscreteDynamics m0 = sie.AsDiscreteDynamics(dt, 1);
    DiscreteDynamics m1 = DiscreteDynamics::FromLTI(
        Matrix::Identity(kNx, kNx), Matrix::Ones(kNx, kNu) * 0.05);
    PhaseSequence sched(0);
    sched.AddSwitch(0.1, 1);
    DiscreteDynamics sw =
        DiscreteDynamics::FromSwitched(kNx, kNu, {m0, m1}, sched);
    ASSERT_TRUE(sw.has_fused_eval_and_linearize());
    reset_counts();
    sw.EvaluateAndLinearize(0.02, x0, u0, VectorRef(xn_disc), MatrixRef(A_disc),
                            MatrixRef(B_disc));
    EXPECT_EQ(fused_calls, 1);
    EXPECT_EQ(ode_calls, 0);
  }
}

TEST(NumericsTest, GnmsAndIlqrRtiFuseInitialEvaluationAndLinearization) {
  constexpr int kNx = 2;
  constexpr int kNu = 1;
  constexpr int kHorizon = 8;
  constexpr double kDt = 0.02;

  int ode_calls = 0;
  int jac_calls = 0;
  auto eval_ode = [&](double /*t*/, const ConstVectorRef& x,
                      const ConstVectorRef& u, VectorRef xdot) {
    ++ode_calls;
    xdot(0) = x(1);
    xdot(1) = -2.0 * std::sin(x(0)) - 0.1 * x(1) + u(0);
  };
  auto eval_jac = [&](double /*t*/, const ConstVectorRef& x,
                      const ConstVectorRef& /*u*/, MatrixRef A, MatrixRef B) {
    ++jac_calls;
    A << 0.0, 1.0, -2.0 * std::cos(x(0)), -0.1;
    B << 0.0, 1.0;
  };

  RK4Integrator rk4(kNx, kNu, eval_ode, eval_jac);
  DiscreteDynamics dyn = rk4.AsDiscreteDynamics(kDt, 1);
  CostModel cost = CostModel::Quadratic(Matrix::Identity(kNx, kNx) * 5.0,
                                        Matrix::Identity(kNu, kNu) * 0.1,
                                        Matrix::Identity(kNx, kNx) * 10.0);

  Vector x0(kNx), u0(kNu);
  x0 << 0.4, -0.2;

  SolverOptions opts = SolverOptions::Mpc();
  opts.num_threads = 1;

  // GnmsMPC RTI: Step solves 1 SQP iteration -> 1 fused sweep (kHorizon * 4
  // ODE/Jac calls total, ZERO separate Evaluate trajectories pass).
  GnmsMPC gmpc(dyn, cost, kHorizon, kDt, opts);
  gmpc.Reset(Vector::Zero(kNu));
  for (int step = 0; step < 3; ++step) {
    ode_calls = 0;
    jac_calls = 0;
    gmpc.Step(static_cast<double>(step) * kDt, x0, VectorRef(u0));
    EXPECT_EQ(ode_calls, kHorizon * 4);
    EXPECT_EQ(jac_calls, kHorizon * 4);
  }

  // MPC (ILQR) RTI: RolloutNominal fuses EvaluateAndLinearize, Phase 1 skips
  // re-evaluating A/B, and the final RTI step skips candidate line-search ->
  // kHorizon * 4 ODE calls (vs 2 * kHorizon * 4 previously) and kHorizon * 4
  // Jacobian calls.
  MPC impc(dyn, cost, kHorizon, kDt, opts);
  impc.Reset(Vector::Zero(kNu));
  for (int step = 0; step < 3; ++step) {
    ode_calls = 0;
    jac_calls = 0;
    impc.Step(static_cast<double>(step) * kDt, x0, VectorRef(u0));
    EXPECT_EQ(ode_calls, kHorizon * 4);
    EXPECT_EQ(jac_calls, kHorizon * 4);
  }
}

TEST(NumericsTest, HpipmSelectiveGainsAndCostSkip) {
#ifndef CT_USE_HPIPM
  GTEST_SKIP() << "HPIPM support disabled";
#else
  constexpr int kNx = 4;
  constexpr int kNu = 2;
  constexpr int kN = 12;
  constexpr int kNg = 1;
  const double kInf = std::numeric_limits<double>::infinity();

  LQOCProblem prob;
  prob.Resize(kNx, kNu, kN, kNg);
  for (std::size_t k = 0; k < static_cast<std::size_t>(kN); ++k) {
    prob.Q[k] = Matrix::Identity(kNx, kNx) * 2.0;
    prob.R[k] = Matrix::Identity(kNu, kNu) * 0.25;
    prob.P[k] = Matrix::Zero(kNu, kNx);
    prob.A[k] = Matrix::Identity(kNx, kNx);
    prob.A[k](0, 2) = 0.04;
    prob.A[k](1, 3) = 0.04;
    prob.B[k] = Matrix::Zero(kNx, kNu);
    prob.B[k](2, 0) = 0.04;
    prob.B[k](3, 1) = 0.04;
    prob.b[k] << 0.01, -0.005, 0.02, -0.015;
    prob.q[k] << 0.4, -0.3, 0.1, -0.05;
    prob.r[k] << 0.02, -0.03;
    prob.du_lb[k].setConstant(-1.2);
    prob.du_ub[k].setConstant(1.2);
    prob.dx_lb[k + 1] << -0.35, -kInf, -0.6, -kInf;
    prob.dx_ub[k + 1] << 0.35, 0.45, kInf, 0.6;
    prob.C[k] << 1.0, 1.0, 0.0, 0.0;
    prob.D[k] << 0.1, -0.1;
    prob.d_lb[k](0) = -0.5;
    prob.d_ub[k](0) = 0.5;
  }
  prob.Q[static_cast<std::size_t>(kN)] = Matrix::Identity(kNx, kNx) * 6.0;
  prob.q[static_cast<std::size_t>(kN)] << 1.2, -0.8, 0.2, -0.1;
  prob.C[static_cast<std::size_t>(kN)] << 1.0, -1.0, 0.0, 0.0;
  prob.d_lb[static_cast<std::size_t>(kN)](0) = -0.4;
  prob.d_ub[static_cast<std::size_t>(kN)](0) = 0.4;
  prob.has_u_bounds = true;
  prob.has_x_bounds = true;
  prob.has_general_constraints = true;

  LQOCSolver::Options full_opts;
  full_opts.backend = LQOCSolver::Backend::kHpipm;
  full_opts.soft_x_bounds = true;
  full_opts.x_slack_l1 = 500.0;
  full_opts.x_slack_l2 = 100.0;
  full_opts.tolerance = 1e-10;
  LQOCSolver solver_full;
  solver_full.Resize(kNx, kNu, kN, kNg);
  solver_full.SetOptions(full_opts);
  LQOCProblem::Solution sol_full;
  sol_full.Resize(kNx, kNu, kN);
  ASSERT_TRUE(solver_full.Solve(prob, sol_full));

  LQOCSolver::Options sel_opts = full_opts;
  sel_opts.extract_full_riccati_gains = false;
  sel_opts.compute_solution_cost = false;
  LQOCSolver solver_sel;
  solver_sel.Resize(kNx, kNu, kN, kNg);
  solver_sel.SetOptions(sel_opts);
  LQOCProblem::Solution sol_sel;
  sol_sel.Resize(kNx, kNu, kN);
  sol_sel.cost = 123.45;
  ASSERT_TRUE(solver_sel.Solve(prob, sol_sel));
  EXPECT_DOUBLE_EQ(sol_sel.cost, 0.0);
  EXPECT_LT((sol_sel.L[0] - sol_full.L[0]).cwiseAbs().maxCoeff(), 1e-9);
  for (std::size_t k = 0; k < static_cast<std::size_t>(kN); ++k) {
    EXPECT_LT((sol_sel.du[k] - sol_full.du[k]).cwiseAbs().maxCoeff(), 1e-8);
    EXPECT_LT((sol_sel.dx[k + 1] - sol_full.dx[k + 1]).cwiseAbs().maxCoeff(),
              1e-8);
    EXPECT_LT((sol_sel.lam[k + 1] - sol_full.lam[k + 1]).cwiseAbs().maxCoeff(),
              1e-7);
  }
#endif
}

TEST(OfflineInequalityGlobalizationTest,
     SolverOptionsValidationAndMpcPresetDefaults) {
  const SolverOptions off = SolverOptions::Offline();
  EXPECT_EQ(off.inequality_globalization,
            InequalityGlobalization::kSmoothL1ThenHard);
  EXPECT_NO_THROW(off.Validate());

  const SolverOptions mpc = SolverOptions::Mpc();
  EXPECT_EQ(mpc.inequality_globalization, InequalityGlobalization::kOff);
  EXPECT_EQ(SolverOptions::MpcBox().inequality_globalization,
            InequalityGlobalization::kOff);
  EXPECT_EQ(SolverOptions::MpcGlobalized().inequality_globalization,
            InequalityGlobalization::kOff);

  SolverOptions bad = off;
  bad.inequality_push_weight = 0.0;
  EXPECT_THROW(bad.Validate(), std::invalid_argument);
  bad = off;
  bad.inequality_push_margin = -0.1;
  EXPECT_THROW(bad.Validate(), std::invalid_argument);
  bad = off;
  bad.inequality_push_eps = 0.0;
  EXPECT_THROW(bad.Validate(), std::invalid_argument);
  bad = off;
  bad.inequality_push_max_iterations = 0;
  EXPECT_THROW(bad.Validate(), std::invalid_argument);
  bad = off;
  bad.inequality_push_trust_radius = 0.0;
  EXPECT_THROW(bad.Validate(), std::invalid_argument);
  bad = off;
  bad.inequality_push_trust_radius = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(bad.Validate(), std::invalid_argument);
}

TEST(OfflineInequalityGlobalizationTest,
     ConstraintSetSmoothL1HelpersSkipEqualitiesAndClampNarrowBands) {
  ConstraintSet cs;
  // Row 0: equality g(0) == 1.0 (must be ignored by inequality helpers).
  // Row 1: narrow band g(1) in [-0.04, 0.04] (width 0.08 < 2*margin -> clamp).
  // Row 2: one-sided lower bound g(2) >= 0.5.
  Vector lb(3), ub(3);
  lb << 1.0, -0.04, 0.5;
  ub << 1.0, 0.04, std::numeric_limits<double>::infinity();
  cs.AddPathConstraint(
      3,
      [](double, const ConstVectorRef& x, const ConstVectorRef& /*u*/,
         VectorRef g) { g = x; },
      lb, ub,
      [](double, const ConstVectorRef& /*x*/, const ConstVectorRef& /*u*/,
         MatrixRef C, MatrixRef D) {
        C.setIdentity();
        D.setZero();
      });
  cs.AddTerminalConstraint(
      1, [](double, const ConstVectorRef& x, VectorRef g) { g(0) = x(2); },
      Vector::Constant(1, 0.5),
      Vector::Constant(1, std::numeric_limits<double>::infinity()),
      [](double, const ConstVectorRef& /*x*/, MatrixRef C) {
        C.setZero();
        C(0, 2) = 1.0;
      });
  cs.Resize(3, 1, 2);
  EXPECT_TRUE(cs.HasInequalities());

  std::vector<Vector> xs(3, Vector::Zero(3));
  std::vector<Vector> us(2, Vector::Zero(1));
  // Equalities violated by 1.0 each stage, but inequalities satisfied at
  // (1,0,0.5).
  xs[0] << 0.0, 0.0, 0.5;
  xs[1] << 0.0, 0.0, 0.5;
  xs[2] << 0.0, 0.0, 0.5;
  EXPECT_DOUBLE_EQ(cs.ComputeInequalityViolation(0.0, 0.1, xs, us), 0.0);
  EXPECT_DOUBLE_EQ(cs.ComputeViolation(0.0, 0.1, xs, us), 2.0);
  EXPECT_GT(
      cs.EvaluateSmoothL1Inequalities(0.0, 0.1, 100.0, 0.05, 1e-3, xs, us),
      0.0);

  // At row 1 = 0.0 (exact center of [-0.04, 0.04]), a huge margin (1.0) must be
  // clamped to 0.25 * 0.08 = 0.02 so [-0.02, +0.02] gives zero gradient & zero
  // cost.
  Vector q = Vector::Zero(3);
  Vector r = Vector::Zero(1);
  cs.AddSmoothL1InequalityStageGradient(0.0, 100.0, 1.0, 1e-3, xs[1], us[0], q,
                                        r);
  EXPECT_DOUBLE_EQ(q(0), 0.0);  // equality row ignored
  EXPECT_DOUBLE_EQ(q(1),
                   0.0);  // narrow band clamped cleanly (center is zero push)
  EXPECT_LT(q(2), 0.0);   // pushed upward above lb + margin

  Vector qf = Vector::Zero(3);
  cs.AddSmoothL1InequalityTerminalGradient(0.2, 100.0, 1.0, 1e-3, xs[2], qf);
  EXPECT_LT(qf(2), 0.0);  // terminal lower bound pushed upward
}

TEST(OfflineInequalityGlobalizationTest,
     GnmsRescuesCollidingGuessInSingleAndMultiThread) {
  if (!LQOCSolver::HasHpipmSupport()) {
    GTEST_SKIP() << "HPIPM backend disabled";
  }
  const double dt = 0.05;
  const int horizon = 40;
  Matrix Ac = Matrix::Zero(4, 4);
  Ac(0, 2) = 1.0;
  Ac(1, 3) = 1.0;
  Matrix Bc = Matrix::Zero(4, 2);
  Bc(2, 0) = 1.0;
  Bc(3, 1) = 1.0;
  const DiscreteDynamics dyn = DiscreteDynamics::FromContinuousLTI(Ac, Bc, dt);

  Vector x_goal(4);
  x_goal << 2.0, 0.0, 0.0, 0.0;
  Matrix Q = Matrix::Zero(4, 4);
  Q.diagonal() << 10.0, 10.0, 0.5, 0.5;
  Matrix R_u = Matrix::Identity(2, 2) * 0.1;
  const CostModel cost = CostModel::Quadratic(Q, R_u, Q * 40.0, x_goal);

  // Straight-line initial guess piercing directly through obstacle center
  // (1,0).
  std::vector<Vector> x_init(static_cast<std::size_t>(horizon) + 1U,
                             Vector::Zero(4));
  std::vector<Vector> u_init(static_cast<std::size_t>(horizon),
                             Vector::Zero(2));
  for (int k = 0; k <= horizon; ++k) {
    const double s = static_cast<double>(k) / static_cast<double>(horizon);
    x_init[static_cast<std::size_t>(k)] << 2.0 * s, 0.0, 0.0, 0.0;
  }

  for (int threads : {1, 2}) {
    GNMS::Options opts = GNMS::Options::Offline().WithNumThreads(threads);
    opts.qp_backend = LQOCSolver::Backend::kHpipm;
    GNMS gnms(dyn, cost, horizon, dt, opts);
    gnms.AddPathConstraint(
        1,
        [](double /*t*/, const ConstVectorRef& x, const ConstVectorRef& /*u*/,
           VectorRef gv) {
          const double dx = x(0) - 1.0;
          const double dy = x(1) + 0.02;
          gv(0) = dx * dx + dy * dy;
        },
        Vector::Constant(1, 0.45 * 0.45),
        Vector::Constant(1, std::numeric_limits<double>::infinity()),
        [](double /*t*/, const ConstVectorRef& x, const ConstVectorRef& /*u*/,
           MatrixRef C, MatrixRef D) {
          C.setZero();
          D.setZero();
          C(0, 0) = 2.0 * (x(0) - 1.0);
          C(0, 1) = 2.0 * (x(1) + 0.02);
        });
    gnms.SetInitialGuess(x_init, u_init);

    StateFeedbackPolicy pol;
    const auto res = gnms.Solve(Vector::Zero(4), pol);
    EXPECT_TRUE(res.converged) << "threads=" << threads;
    EXPECT_LT(res.max_constraint_violation, 1e-4) << "threads=" << threads;
    EXPECT_LT(res.final_defect_l1, 1e-5) << "threads=" << threads;
    EXPECT_LT((gnms.x_trajectory().back().head<2>() - x_goal.head<2>()).norm(),
              0.05)
        << "threads=" << threads;
  }
}

}  // namespace
}  // namespace ct
