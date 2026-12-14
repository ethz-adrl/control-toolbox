#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include <ct/core/core.h>
#include <ct/core/examples/Quadrotor.h>

TEST(QuadrotorTest, HoverEquilibriumAndAnalyticJacobians) {
  using ct::core::examples::Quadrotor;
  using ct::core::examples::QuadrotorLinear;
  namespace qr = ct::core::examples::quadrotor;

  qr::state_vector_t x0 = qr::state_vector_t::Zero();
  ct::core::ControlVector<qr::nControls> u_hover;
  u_hover << qr::f_hover, 0.0, 0.0, 0.0;

  // Stationary hover produces zero acceleration.
  EXPECT_LT(qr::quadrotorOde(x0, u_hover).norm(), 1e-14);

  // Zero thrust produces pure downward gravitational acceleration (-g along z).
  qr::control_vector_t u_zero = qr::control_vector_t::Zero();
  qr::state_vector_t dx_freefall = qr::quadrotorOde(x0, u_zero);
  EXPECT_NEAR(dx_freefall(8), -qr::grav_const, 1e-12);

  // Analytic Jacobians match central finite differences away from hover.
  qr::state_vector_t x;
  x << 1.2, -0.5, 2.0, 0.15, -0.22, 0.85, 0.4, -0.3, 0.2, 0.5, -0.6, 0.7;
  qr::control_vector_t u;
  u << 6.5, 0.08, -0.05, 0.03;

  QuadrotorLinear lin;
  const qr::state_matrix_t& A = lin.getDerivativeState(x, u);
  const qr::control_gain_matrix_t& B = lin.getDerivativeControl(x, u);

  constexpr double eps = 1e-6;
  for (int j = 0; j < static_cast<int>(qr::nStates); ++j) {
    qr::state_vector_t xp = x;
    qr::state_vector_t xm = x;
    xp(j) += eps;
    xm(j) -= eps;
    qr::state_vector_t col_fd =
        (qr::quadrotorOde(xp, u) - qr::quadrotorOde(xm, u)) / (2.0 * eps);
    EXPECT_LT((A.col(j) - col_fd).cwiseAbs().maxCoeff(), 1e-7);
  }
  for (int j = 0; j < static_cast<int>(qr::nControls); ++j) {
    qr::control_vector_t up = u;
    qr::control_vector_t um = u;
    up(j) += eps;
    um(j) -= eps;
    qr::state_vector_t col_fd =
        (qr::quadrotorOde(x, up) - qr::quadrotorOde(x, um)) / (2.0 * eps);
    EXPECT_LT((B.col(j) - col_fd).cwiseAbs().maxCoeff(), 1e-7);
  }

  // Integrating Quadrotor at hover equilibrium stays at origin.
  auto sys = std::make_shared<Quadrotor>();
  auto ctrl = std::make_shared<
      ct::core::ConstantController<qr::nStates, qr::nControls>>(u_hover);
  sys->setController(ctrl);
  ct::core::Integrator<qr::nStates> integrator(sys,
                                               ct::core::IntegrationType::RK4);
  ct::core::StateVector<qr::nStates> x_sim(x0);
  integrator.integrate_n_steps(x_sim, 0.0, 50, 0.01);
  EXPECT_LT(x_sim.norm(), 1e-13);
}
