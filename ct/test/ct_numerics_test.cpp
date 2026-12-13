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
  for (int k = 0; k <= 4; ++k) {
    prob.Q[k] = Matrix::Identity(2, 2);
    prob.q[k].setZero();
  }
  for (int k = 0; k < 4; ++k) {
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
  for (int k = 0; k <= 5; ++k) bad_h.Q[k] = Matrix::Identity(2, 2);
  for (int k = 0; k < 5; ++k) {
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

}  // namespace
}  // namespace ct
