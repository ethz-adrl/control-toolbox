#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "ct/ct.hpp"
#include "ct/optcon/optcon.h"

namespace ct {
namespace {

TEST(EquivalenceTest, CareAndLqrMatchLegacy) {
  constexpr size_t nx = 4;
  constexpr size_t nu = 2;

  Matrix A(nx, nx);
  A << 0.0, 1.0, 0.0, 0.0, -2.0, -0.3, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0, 0.4, 0.0,
      -3.0, -0.2;
  Matrix B(nx, nu);
  B << 0.0, 0.0, 1.0, 0.2, 0.0, 0.0, -0.1, 1.2;
  Matrix Q = Matrix::Identity(nx, nx);
  Q(0, 0) = 10.0;
  Q(2, 2) = 8.0;
  Matrix R = Matrix::Identity(nu, nu) * 0.5;
  R(0, 1) = 0.05;
  R(1, 0) = 0.05;

  ct::optcon::CARE<nx, nu> legacy_care;
  ct::optcon::LQR<nx, nu> legacy_lqr;
  Eigen::Matrix<double, nx, nx> P_leg = Eigen::Matrix<double, nx, nx>::Zero();
  Eigen::Matrix<double, nu, nu> R_inv_leg;
  Eigen::Matrix<double, nu, nx> K_leg;
  ASSERT_TRUE(legacy_care.solve(Q, R, A, B, P_leg, false, R_inv_leg, false));
  ASSERT_TRUE(legacy_lqr.compute(Q, R, A, B, K_leg, false, false));

  LqrResult dyn_res = Lqr(A, B, Q, R);
  ASSERT_TRUE(dyn_res.converged);
  EXPECT_LT((dyn_res.P - P_leg).cwiseAbs().maxCoeff(), 1e-9);
  EXPECT_LT((dyn_res.K - K_leg).cwiseAbs().maxCoeff(), 1e-9);

  Matrix riccati_res =
      A.transpose() * dyn_res.P + dyn_res.P * A -
      dyn_res.P * B * R.llt().solve(B.transpose() * dyn_res.P) + Q;
  EXPECT_LT(riccati_res.cwiseAbs().maxCoeff(), 1e-10);

  Matrix N = Matrix::Zero(nx, nu);
  N(0, 0) = 0.2;
  N(2, 1) = -0.15;
  LqrResult cross_res = Lqr(A, B, Q, R, N);
  ASSERT_TRUE(cross_res.converged);
  Matrix BT_P_NT = B.transpose() * cross_res.P + N.transpose();
  Matrix res_cross = A.transpose() * cross_res.P + cross_res.P * A -
                     BT_P_NT.transpose() * R.llt().solve(BT_P_NT) + Q;
  EXPECT_LT(res_cross.cwiseAbs().maxCoeff(), 1e-9);
  Matrix expected_K = R.llt().solve(BT_P_NT);
  EXPECT_LT((cross_res.K - expected_K).cwiseAbs().maxCoeff(), 1e-9);
}

TEST(EquivalenceTest, DareAndDlqrMatchLegacy) {
  constexpr size_t nx = 3;
  constexpr size_t nu = 2;

  Matrix A(nx, nx);
  A << 1.0, 0.08, 0.01, -0.05, 0.96, 0.04, 0.0, -0.02, 0.98;
  Matrix B(nx, nu);
  B << 0.01, 0.0, 0.2, -0.05, 0.03, 0.25;
  Matrix Q = Matrix::Identity(nx, nx) * 2.5;
  Matrix R = Matrix::Identity(nu, nu) * 0.4;

  ct::optcon::DARE<nx, nu> legacy_dare;
  Eigen::Matrix<double, nu, nx> K_leg;
  Eigen::Matrix<double, nx, nx> P_leg =
      legacy_dare.computeSteadyStateRiccatiMatrix(Q, R, A, B, K_leg, false,
                                                  1e-11, 1000);

  LqrResult dyn_sda = Dlqr(A, B, Q, R);
  ASSERT_TRUE(dyn_sda.converged);
  Matrix H_ex = R + B.transpose() * dyn_sda.P * B;
  Matrix BT_P_A = B.transpose() * dyn_sda.P * A;
  Matrix dare_res = Q + A.transpose() * dyn_sda.P * A -
                    BT_P_A.transpose() * H_ex.llt().solve(BT_P_A) - dyn_sda.P;
  EXPECT_LT(dare_res.cwiseAbs().maxCoeff(), 1e-11);

  DARE dare_vi(nx, nu);
  DARE::Options vi_opts;
  vi_opts.method = DARE::Method::kValueIteration;
  vi_opts.max_iterations = 2000;
  vi_opts.tolerance = 1e-12;
  Matrix K_vi(nu, nx);
  Matrix P_vi(nx, nx);
  ASSERT_TRUE(dare_vi.Solve(A, B, Q, R, K_vi, P_vi, vi_opts));
  EXPECT_LT((P_vi - dyn_sda.P).cwiseAbs().maxCoeff(), 1e-9);
  EXPECT_LT((K_vi - dyn_sda.K).cwiseAbs().maxCoeff(), 1e-9);

  // Legacy DynamicRiccatiEquation::iterateRobust hardcodes epsilon = 1e-5 added
  // to eigenvalues of R + B^T P B; verify matching with r_regularization =
  // 1e-5.
  DARE::Options leg_reg_opts;
  leg_reg_opts.method = DARE::Method::kValueIteration;
  leg_reg_opts.max_iterations = 2000;
  leg_reg_opts.tolerance = 1e-11;
  leg_reg_opts.r_regularization = 1e-5;
  ASSERT_TRUE(dare_vi.Solve(A, B, Q, R, K_vi, P_vi, leg_reg_opts));
  // Verify legacy DARE matches within its own ~4e-5 iterateRobust residual.
  EXPECT_LT((P_vi - P_leg).cwiseAbs().maxCoeff(), 1e-4);
  EXPECT_LT((K_vi + K_leg).cwiseAbs().maxCoeff(), 1e-4);
}

TEST(EquivalenceTest, LqocRiccatiAndHpipmMatchLegacy) {
  constexpr size_t nx = 4;
  constexpr size_t nu = 2;
  const int N = 10;

  auto legacy_prob = std::make_shared<ct::optcon::LQOCProblem<nx, nu>>(N);
  legacy_prob->setZero();

  LQOCProblem dyn_prob;
  dyn_prob.Resize(nx, nu, N);

  Matrix A(nx, nx);
  A << 1.0, 0.05, 0.0, 0.0, -0.02, 0.98, 0.01, 0.0, 0.0, 0.0, 1.0, 0.05, 0.0,
      0.01, -0.03, 0.99;
  Matrix B(nx, nu);
  B << 0.0, 0.0, 0.1, 0.02, 0.0, 0.0, -0.01, 0.12;
  Matrix Q = Matrix::Identity(nx, nx) * 2.0;
  Matrix R = Matrix::Identity(nu, nu) * 0.3;
  Matrix P = Matrix::Zero(nu, nx);
  P(0, 0) = 0.05;

  for (int k = 0; k < N; ++k) {
    Vector qk = Vector::LinSpaced(nx, -0.3, 0.5) * (1.0 + 0.05 * k);
    Vector rk = Vector::LinSpaced(nu, -0.2, 0.25);
    Vector bk = Vector::Constant(nx, 0.02 * (k % 3 - 1));

    dyn_prob.A[k] = A;
    dyn_prob.B[k] = B;
    dyn_prob.b[k] = bk;
    dyn_prob.Q[k] = Q;
    dyn_prob.R[k] = R;
    dyn_prob.P[k] = P;
    dyn_prob.q[k] = qk;
    dyn_prob.r[k] = rk;

    legacy_prob->A_[k] = A;
    legacy_prob->B_[k] = B;
    legacy_prob->b_[k] = bk;
    legacy_prob->Q_[k] = Q;
    legacy_prob->R_[k] = R;
    legacy_prob->P_[k] = P;
    legacy_prob->qv_[k] = qk;
    legacy_prob->rv_[k] = rk;
  }
  Vector qN = Vector::LinSpaced(nx, 0.2, -0.4);
  dyn_prob.Q[N] = Q * 3.0;
  dyn_prob.q[N] = qN;
  legacy_prob->Q_[N] = Q * 3.0;
  legacy_prob->qv_[N] = qN;

  ct::optcon::GNRiccatiSolver<nx, nu> legacy_riccati;
  legacy_riccati.configure(ct::optcon::NLOptConSettings());
  legacy_riccati.setProblem(legacy_prob);
  legacy_riccati.initializeAndAllocate();
  legacy_riccati.solve();
  legacy_riccati.computeStatesAndControls();
  legacy_riccati.computeFeedbackMatrices();
  legacy_riccati.compute_lv();

  LQOCSolver dyn_solver;
  LQOCProblem::Solution ric_sol;
  ASSERT_TRUE(dyn_solver.Solve(dyn_prob, ric_sol));

  for (int k = 0; k <= N; ++k) {
    EXPECT_LT((ric_sol.dx[k] - legacy_riccati.getSolutionState()[k])
                  .cwiseAbs()
                  .maxCoeff(),
              1e-10);
  }
  for (int k = 0; k < N; ++k) {
    EXPECT_LT((ric_sol.du[k] - legacy_riccati.getSolutionControl()[k])
                  .cwiseAbs()
                  .maxCoeff(),
              1e-10);
    EXPECT_LT(
        (ric_sol.lv[k] - legacy_riccati.get_lv()[k]).cwiseAbs().maxCoeff(),
        1e-10);
    EXPECT_LT((ric_sol.L[k] - legacy_riccati.getSolutionFeedback()[k])
                  .cwiseAbs()
                  .maxCoeff(),
              1e-10);
  }

#ifdef CT_USE_HPIPM
  LQOCSolver::Options hpipm_opts;
  hpipm_opts.backend = LQOCSolver::Backend::kHpipm;
  dyn_solver.SetOptions(hpipm_opts);
  LQOCProblem::Solution hpipm_sol;
  ASSERT_TRUE(dyn_solver.Solve(dyn_prob, hpipm_sol));
  for (int k = 0; k < N; ++k) {
    EXPECT_LT((hpipm_sol.du[k] - ric_sol.du[k]).cwiseAbs().maxCoeff(), 1e-7);
    EXPECT_LT((hpipm_sol.dx[k + 1] - ric_sol.dx[k + 1]).cwiseAbs().maxCoeff(),
              1e-7);
    EXPECT_LT((hpipm_sol.L[k] - ric_sol.L[k]).cwiseAbs().maxCoeff(), 1e-7);
  }

  Eigen::Matrix<double, nu, 1> u_lb =
      Eigen::Matrix<double, nu, 1>::Constant(-0.08);
  Eigen::Matrix<double, nu, 1> u_ub =
      Eigen::Matrix<double, nu, 1>::Constant(0.08);
  Eigen::Matrix<int, nu, 1> u_idx;
  u_idx << 0, 1;
  for (int k = 0; k < N; ++k) {
    legacy_prob->u_lb_[k].resize(nu);
    legacy_prob->u_ub_[k].resize(nu);
    legacy_prob->u_I_[k].resize(nu);
  }
  ct::core::ControlVectorArray<nu> u_nom_leg(
      N, Eigen::Matrix<double, nu, 1>::Zero());
  legacy_prob->setInputBoxConstraints(static_cast<int>(nu), u_lb, u_ub, u_idx,
                                      u_nom_leg);

  dyn_prob.has_u_bounds = true;
  for (int k = 0; k < N; ++k) {
    dyn_prob.du_lb[k] = u_lb;
    dyn_prob.du_ub[k] = u_ub;
  }

  ct::optcon::HPIPMInterface<nx, nu> legacy_hpipm;
  legacy_hpipm.configure(ct::optcon::NLOptConSettings());
  legacy_hpipm.configureInputBoxConstraints(legacy_prob);
  legacy_hpipm.setProblem(legacy_prob);
  legacy_hpipm.initializeAndAllocate();
  legacy_hpipm.solve();
  legacy_hpipm.computeStatesAndControls();
  legacy_hpipm.computeFeedbackMatrices();
  legacy_hpipm.compute_lv();

  ASSERT_TRUE(dyn_solver.Solve(dyn_prob, hpipm_sol));
  for (int k = 0; k < N; ++k) {
    EXPECT_GE(hpipm_sol.du[k].minCoeff(), -0.08 - 1e-7);
    EXPECT_LE(hpipm_sol.du[k].maxCoeff(), 0.08 + 1e-7);
    EXPECT_LT((hpipm_sol.du[k] - legacy_hpipm.getSolutionControl()[k])
                  .cwiseAbs()
                  .maxCoeff(),
              1e-6);
    // Legacy HPIPM uses HPIPM SPEED default tol (1e-4) vs ct's 1e-8.
    EXPECT_LT((hpipm_sol.L[k] - legacy_hpipm.getSolutionFeedback()[k])
                  .cwiseAbs()
                  .maxCoeff(),
              5e-5);
  }
#endif
}

TEST(EquivalenceTest, EkfMatchesLegacyStepByStep) {
  constexpr size_t nx = 2;
  constexpr size_t nu = 1;
  constexpr size_t ny = 1;
  const double dt = 0.05;

  Eigen::Matrix<double, nx, nx> Ac;
  Ac << 0.0, 1.0, -0.5, -0.1;
  Eigen::Matrix<double, nx, nu> Bc;
  Bc << 0.0, 1.0;
  Matrix A = Matrix::Identity(nx, nx) + dt * Ac;
  Matrix B = dt * Bc;
  Eigen::Matrix<double, ny, nx> C_leg;
  C_leg << 1.0, 0.0;
  Matrix C = C_leg;

  Eigen::Matrix<double, nx, nx> Q_rate =
      Eigen::Matrix<double, nx, nx>::Identity() * (0.02 / dt);
  Matrix Q = Q_rate * dt;
  Eigen::Matrix<double, ny, ny> R_leg =
      Eigen::Matrix<double, ny, ny>::Identity() * 0.05;
  Matrix R = R_leg;
  Eigen::Matrix<double, nx, nx> P0 =
      Eigen::Matrix<double, nx, nx>::Identity() * 0.5;
  Eigen::Matrix<double, nx, 1> x0;
  x0 << 0.6, -0.3;

  auto dyn_sys = std::make_shared<ct::core::LTISystem<nx, nu>>(Ac, Bc);
  auto linearizer =
      std::make_shared<ct::core::SystemLinearizer<nx, nu>>(dyn_sys);
  auto sens = std::make_shared<ct::core::SensitivityApproximation<nx, nu>>(
      dt, linearizer);
  auto sys_model = std::make_shared<ct::optcon::CTSystemModel<nx, nu>>(
      dyn_sys, sens, ct::core::StateMatrix<nx>::Identity(),
      ct::core::IntegrationType::EULER);
  auto meas_model = std::make_shared<ct::optcon::LTIMeasurementModel<ny, nx>>(
      C_leg, ct::core::OutputMatrix<ny>::Identity());
  ct::optcon::ExtendedKalmanFilter<nx, nu, ny> legacy_ekf(
      sys_model, meas_model, Q_rate, R_leg, x0, P0);

  DiscreteDynamics dyn(
      nx, nu,
      [A, B](double, const ConstVectorRef& x, const ConstVectorRef& u,
             VectorRef x_next) { x_next = A * x + B * u; },
      [A, B](double, const ConstVectorRef&, const ConstVectorRef&, MatrixRef Ao,
             MatrixRef Bo) {
        Ao = A;
        Bo = B;
      });
  ExtendedKalmanFilter dyn_ekf(
      dyn, ny, [C](double, const ConstVectorRef& x, VectorRef y) { y = C * x; },
      Q, R, x0, P0, [C](double, const ConstVectorRef&, MatrixRef H) { H = C; });

  for (int k = 0; k < 10; ++k) {
    Eigen::Matrix<double, nu, 1> u_leg =
        Eigen::Matrix<double, nu, 1>::Constant(0.2 * std::sin(0.3 * k));
    Eigen::Matrix<double, ny, 1> y_leg =
        Eigen::Matrix<double, ny, 1>::Constant(0.4 * std::cos(0.2 * k));
    Vector u = u_leg;
    Vector y = y_leg;

    auto x_leg_pred = legacy_ekf.predict(u_leg, dt, k * dt);
    auto x_dyn_pred = dyn_ekf.Predict(k * dt, u);
    EXPECT_LT((x_dyn_pred - x_leg_pred).cwiseAbs().maxCoeff(), 1e-10);
    EXPECT_LT((dyn_ekf.covariance() - legacy_ekf.getCovarianceMatrix())
                  .cwiseAbs()
                  .maxCoeff(),
              1e-10);

    auto x_leg_upd = legacy_ekf.update(y_leg, dt, k * dt);
    auto x_dyn_upd = dyn_ekf.Update(k * dt, y);
    EXPECT_LT((x_dyn_upd - x_leg_upd).cwiseAbs().maxCoeff(), 1e-10);
    EXPECT_LT((dyn_ekf.covariance() - legacy_ekf.getCovarianceMatrix())
                  .cwiseAbs()
                  .maxCoeff(),
              1e-10);
  }
}

TEST(EquivalenceTest, IlqrAndMpcStabilizePendulumAndRespectBounds) {
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef x_dot) {
                      x_dot(0) = x(1);
                      x_dot(1) = -9.81 * std::sin(x(0)) - 0.1 * x(1) + u(0);
                    });
  const double dt = 0.04;
  const int N = 60;
  auto dyn = rk4.AsDiscreteDynamics(dt, 2);

  Matrix Q = Matrix::Zero(2, 2);
  Q.diagonal() << 10.0, 1.0;
  Matrix R = Matrix::Identity(1, 1) * 0.05;
  Matrix Qf = Q * 100.0;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);

  ILQR ilqr(dyn, cost, N, dt);
  Vector x0(2);
  x0 << 1.0, 0.0;
  StateFeedbackPolicy policy;
  auto res = ilqr.Solve(x0, policy, 0.0);
  EXPECT_TRUE(res.converged);
  EXPECT_LT(ilqr.x_trajectory().back().norm(), 0.05);

#ifdef CT_USE_HPIPM
  ILQR::Options box_opts;
  box_opts.qp_backend = LQOCSolver::Backend::kHpipm;
  box_opts.max_iterations = 40;
  ILQR ilqr_box(dyn, cost, N, dt, box_opts);
  ilqr_box.SetInputBounds(Vector::Constant(1, -2.5), Vector::Constant(1, 2.5));
  auto res_box = ilqr_box.Solve(x0, policy, 0.0);
  EXPECT_LT(res_box.final_cost, res_box.initial_cost);
  for (const auto& u : ilqr_box.u_trajectory()) {
    EXPECT_GE(u(0), -2.5 - 1e-6);
    EXPECT_LE(u(0), 2.5 + 1e-6);
  }
#endif

  MPC mpc(dyn, cost, 25, dt);
  Vector x = x0;
  Vector u0 = Vector::Zero(1);
  Vector x_next = Vector::Zero(2);
  for (int step = 0; step < 60; ++step) {
    mpc.Step(step * dt, x, u0);
    dyn.Evaluate(step * dt, x, u0, x_next);
    x = x_next;
  }
  EXPECT_LT(x.norm(), 0.05);
}

TEST(EquivalenceTest, UkfAndSskfAndValidation) {
  const Matrix A = (Matrix(2, 2) << 1.0, 0.05, -0.1, 0.98).finished();
  const Matrix B = (Matrix(2, 1) << 0.0, 0.05).finished();
  const Matrix C = (Matrix(1, 2) << 1.0, 0.0).finished();
  const Matrix Q = Matrix::Identity(2, 2) * 1e-3;
  const Matrix R = Matrix::Identity(1, 1) * 1e-2;

  Vector x0(2);
  x0 << 0.5, -0.2;
  SteadyStateKalmanFilter sskf(A, B, C, Q, R, x0);

  const Matrix& P = sskf.covariance();
  Matrix S = C * P * C.transpose() + R;
  Matrix P_rhs = A * P * A.transpose() + Q -
                 A * P * C.transpose() * S.inverse() * C * P * A.transpose();
  EXPECT_LT((P - P_rhs).cwiseAbs().maxCoeff(), 1e-9);

  DiscreteDynamics lin_dyn(
      2, 1,
      [A, B](double, const ConstVectorRef& x, const ConstVectorRef& u,
             VectorRef xn) { xn = A * x + B * u; });
  UnscentedKalmanFilter ukf(
      lin_dyn, 1,
      [C](double, const ConstVectorRef& x, VectorRef y) { y = C * x; }, Q, R,
      x0, Matrix::Identity(2, 2) * 0.2);
  ExtendedKalmanFilter ekf(
      lin_dyn, 1,
      [C](double, const ConstVectorRef& x, VectorRef y) { y = C * x; }, Q, R,
      x0, Matrix::Identity(2, 2) * 0.2);

  for (int k = 0; k < 5; ++k) {
    Vector u = Vector::Constant(1, 0.1 * k);
    Vector y = Vector::Constant(1, 0.3);
    EXPECT_LT((ukf.Predict(k * 0.05, u) - ekf.Predict(k * 0.05, u))
                  .cwiseAbs()
                  .maxCoeff(),
              1e-6);
    EXPECT_LT((ukf.Update(k * 0.05, y) - ekf.Update(k * 0.05, y))
                  .cwiseAbs()
                  .maxCoeff(),
              1e-6);
  }

  EXPECT_THROW(CARE(0, 1), std::invalid_argument);
  EXPECT_THROW(DARE(2, 0), std::invalid_argument);
  Matrix bad_A(2, 3);
  EXPECT_THROW((void)Lqr(bad_A, B, Q, R), std::invalid_argument);
}

TEST(EquivalenceTest, PidAndPolicyTrackAndInterpolate) {
  PID::Parameters params;
  params.kp = 6.0;
  params.ki = 2.0;
  params.kd = 2.5;
  params.dt = 0.01;
  params.u_min = -10.0;
  params.u_max = 10.0;
  PID pid(params);
  pid.SetSetpoint(1.0, 0.0);

  double pos = 0.0;
  double vel = 0.0;
  for (int k = 0; k < 1200; ++k) {
    const double u = pid.Compute(pos, vel);
    EXPECT_GE(u, -10.0);
    EXPECT_LE(u, 10.0);
    vel += (u - 0.5 * vel) * params.dt;
    pos += vel * params.dt;
  }
  EXPECT_NEAR(pos, 1.0, 1e-2);

  StateFeedbackPolicy zoh(2, 1, 2, InterpolationType::kZeroOrderHold);
  zoh.SetTimeStep(0, 0.0, (Vector(2) << 0.0, 0.0).finished(),
                  (Vector(1) << 1.0).finished(),
                  (Matrix(1, 2) << -2.0, 0.0).finished());
  zoh.SetTimeStep(1, 1.0, (Vector(2) << 2.0, 0.0).finished(),
                  (Vector(1) << 3.0).finished(),
                  (Matrix(1, 2) << -4.0, 0.0).finished());
  Vector u_out(1);
  zoh.Evaluate(0.5, (Vector(2) << 1.0, 0.0).finished(), u_out);
  EXPECT_NEAR(u_out(0), -1.0, 1e-12);

  zoh.set_interpolation(InterpolationType::kLinear);
  zoh.Evaluate(0.5, (Vector(2) << 1.0, 0.0).finished(), u_out);
  EXPECT_NEAR(u_out(0), 2.0, 1e-12);
}

TEST(EquivalenceTest, LegacyBugFixesVerified) {
  // 1. LQOCProblem fresh box constraint setters resize internal buffers safely.
  auto lq = std::make_shared<ct::optcon::LQOCProblem<2, 1>>(4);
  lq->setZero();
  Eigen::VectorXd ulb = Eigen::VectorXd::Constant(1, -0.5);
  Eigen::VectorXd uub = Eigen::VectorXd::Constant(1, 0.5);
  Eigen::VectorXi sp(1);
  sp << 0;
  ct::core::ControlVectorArray<1> u_nom(4, ct::core::ControlVector<1>::Zero());
  EXPECT_NO_THROW(lq->setInputBoxConstraints(1, ulb, uub, sp, u_nom));

  // 2. GNRiccatiSolver(lqocProblem) constructor initializes stage count
  // cleanly.
  for (int k = 0; k < 4; ++k) {
    lq->A_[k] = ct::core::StateMatrix<2>::Identity();
    lq->B_[k] << 0.0, 0.1;
    lq->Q_[k] = ct::core::StateMatrix<2>::Identity();
    lq->R_[k] = ct::core::ControlMatrix<1>::Identity();
  }
  lq->Q_[4] = ct::core::StateMatrix<2>::Identity();
  lq->qv_[4] << 1.0, 0.0;
  ct::optcon::GNRiccatiSolver<2, 1> gn_ctor(lq);
  gn_ctor.configure(ct::optcon::NLOptConSettings());
  gn_ctor.initializeAndAllocate();
  EXPECT_NO_THROW(gn_ctor.solve());

  // 3. SensitivityApproximation MATRIX_EXPONENTIAL works on singular Ac.
  Eigen::Matrix<double, 2, 2> Ac_sing;
  Ac_sing << 0.0, 1.0, 0.0, 0.0;
  Eigen::Matrix<double, 2, 1> Bc_sing;
  Bc_sing << 0.0, 1.0;
  auto lin_sys = std::make_shared<ct::core::LTISystem<2, 1>>(Ac_sing, Bc_sing);
  const double dt = 0.1;
  ct::core::SensitivityApproximation<2, 1> sens(
      dt, lin_sys,
      ct::core::SensitivityApproximationSettings::APPROXIMATION::
          MATRIX_EXPONENTIAL);
  ct::core::StateMatrix<2> Ad;
  ct::core::StateControlMatrix<2, 1> Bd;
  sens.getAandB(ct::core::StateVector<2>::Zero(),
                ct::core::ControlVector<1>::Zero(),
                ct::core::StateVector<2>::Zero(), 0, 1, Ad, Bd);
  EXPECT_TRUE(Ad.allFinite());
  EXPECT_TRUE(Bd.allFinite());
  EXPECT_NEAR(Bd(0, 0), 0.5 * dt * dt, 1e-12);
  EXPECT_NEAR(Bd(1, 0), dt, 1e-12);

  // 4. DmsSolver::changeInitialState updates InitStateConstraint (Issue #216).
  auto osc = std::make_shared<ct::core::SecondOrderSystem>(1.0, 0.1);
  auto cf = std::make_shared<ct::optcon::CostFunctionQuadraticSimple<2, 1>>(
      ct::core::StateMatrix<2>::Identity(),
      ct::core::ControlMatrix<1>::Identity(), ct::core::StateVector<2>::Zero(),
      ct::core::ControlVector<1>::Zero(), ct::core::StateVector<2>::Zero(),
      ct::core::StateMatrix<2>::Identity());
  ct::optcon::ContinuousOptConProblem<2, 1> dms_prob(osc, cf);
  ct::core::StateVector<2> x0_init;
  x0_init << 0.5, 0.0;
  dms_prob.setInitialState(x0_init);
  dms_prob.setTimeHorizon(1.0);
  ct::optcon::DmsSettings dms_set;
  dms_set.N_ = 6;
  dms_set.T_ = 1.0;
  dms_set.solverSettings_.solverType_ = ct::optcon::NlpSolverType::IPOPT;
  ct::optcon::DmsSolver<2, 1> dms(dms_prob, dms_set);
  ct::core::StateVector<2> x0_new;
  x0_new << -0.8, 0.3;
  dms.changeInitialState(x0_new);
  ASSERT_TRUE(dms.solve());
  auto sol_x = dms.getStateTrajectory().getDataArray();
  EXPECT_LT((sol_x.front() - x0_new).norm(), 1e-6);
}

TEST(EquivalenceTest, LegacyGnmsEnforcesProblemInitialState) {
  auto osc = std::make_shared<ct::core::SecondOrderSystem>(2.0, 0.05);
  ct::core::StateMatrix<2> Q = ct::core::StateMatrix<2>::Identity();
  ct::core::ControlMatrix<1> R = ct::core::ControlMatrix<1>::Identity() * 0.1;
  auto cf = std::make_shared<ct::optcon::CostFunctionQuadraticSimple<2, 1>>(
      Q, R, ct::core::StateVector<2>::Zero(),
      ct::core::ControlVector<1>::Zero(), ct::core::StateVector<2>::Zero(), Q);
  ct::core::StateVector<2> x0;
  x0 << 0.5, 0.0;
  ct::optcon::ContinuousOptConProblem<2, 1> ocp(1.0, x0, osc, cf);

  ct::optcon::NLOptConSettings settings;
  settings.dt = 0.05;
  settings.nlocp_algorithm = ct::optcon::NLOptConSettings::GNMS;
  settings.lqocp_solver = ct::optcon::NLOptConSettings::GNRICCATI_SOLVER;
  settings.printSummary = false;

  ct::optcon::NLOptConSolver<2, 1> solver(ocp, settings);
  const int K = 20;
  ct::core::StateVector<2> bogus_x0;
  bogus_x0 << -9.9, 5.0;
  ct::core::StateVectorArray<2> x_init(K + 1, bogus_x0);
  ct::core::ControlVectorArray<1> u_init(K, ct::core::ControlVector<1>::Zero());
  ct::core::FeedbackArray<2, 1> K_init(K,
                                       ct::core::FeedbackMatrix<2, 1>::Zero());
  solver.setInitialGuess(
      ct::optcon::NLOptConSolver<2, 1>::Policy_t(x_init, u_init, K_init, 0.05));

  ASSERT_TRUE(solver.solve());
  EXPECT_LT((solver.getStateTrajectory().front() - x0).norm(), 1e-12);
}

}  // namespace
}  // namespace ct
