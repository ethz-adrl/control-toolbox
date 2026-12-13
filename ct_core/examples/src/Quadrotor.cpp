/*!
 * \example Quadrotor.cpp
 * Demonstrates simulating and linearizing the ct_core example Quadrotor model
 * around stationary hover.
 */

#include <iostream>
#include <memory>

#include <ct/core/core.h>
#include <ct/core/examples/Quadrotor.h>

int main() {
  using ct::core::examples::Quadrotor;
  using ct::core::examples::QuadrotorLinear;
  namespace qr = ct::core::examples::quadrotor;

  auto quadrotor = std::make_shared<Quadrotor>();
  ct::core::ControlVector<qr::nControls> u_hover;
  u_hover << qr::f_hover, 0.0, 0.0, 0.0;
  auto controller = std::make_shared<
      ct::core::ConstantController<qr::nStates, qr::nControls>>(u_hover);
  quadrotor->setController(controller);

  ct::core::StateVector<qr::nStates> x =
      ct::core::StateVector<qr::nStates>::Zero();
  ct::core::Integrator<qr::nStates> integrator(quadrotor,
                                               ct::core::IntegrationType::RK4);
  integrator.integrate_n_steps(x, 0.0, 100, 0.01);

  QuadrotorLinear lin;
  const auto& A = lin.getDerivativeState(x, u_hover);
  const auto& B = lin.getDerivativeControl(x, u_hover);
  std::cout << "Quadrotor state after 1.0 s hover: " << x.transpose() << "\n"
            << "A norm: " << A.norm() << ", B norm: " << B.norm() << std::endl;
  return 0;
}
