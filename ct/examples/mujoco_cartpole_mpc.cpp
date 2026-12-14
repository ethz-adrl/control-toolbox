/// @file mujoco_cartpole_mpc.cpp
/// @brief Minimal example: Closed-loop MPC on a MuJoCo XML cart-pole via
///        ct::MuJoCoDynamics (mj_step + mjd_transitionFD).
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_mujoco_cartpole_mpc
///   ./build/ct/ct/ct_ex_mujoco_cartpole_mpc

#include <cmath>
#include <iostream>

#include "ct/ct.hpp"
#include "ct/mujoco.hpp"

int main() {
  const char* xml = R"(
    <mujoco>
      <option timestep="0.02"/>
      <worldbody>
        <body name="cart" pos="0 0 0">
          <joint name="slider" type="slide" axis="1 0 0"/>
          <geom type="box" size="0.15 0.1 0.05" mass="1.0"/>
          <body name="pole" pos="0 0 0">
            <joint name="hinge" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 0.5" size="0.03" mass="0.2"/>
          </body>
        </body>
      </worldbody>
      <actuator>
        <motor joint="slider" gear="10"/>
      </actuator>
    </mujoco>
  )";

  auto mj = ct::MuJoCoDynamics::FromXmlString(xml);
  auto dyn = mj.AsDiscreteDynamics();
  ct::Matrix Q = ct::Matrix::Zero(mj.nx(), mj.nx());
  Q.diagonal() << 1.0, 15.0, 0.2, 1.0;
  ct::Matrix R = ct::Matrix::Constant(mj.nu(), mj.nu(), 0.05);
  ct::CostModel cost = ct::CostModel::Quadratic(Q, R, Q * 50.0);

  ct::MPC mpc(dyn, cost, 30, mj.timestep());
  ct::Vector x(mj.nx());
  x << 0.0, 0.25, 0.0, 0.0;
  ct::Vector u0(mj.nu());
  ct::Vector x_next(mj.nx());
  for (int k = 0; k < 90; ++k) {
    mpc.Step(k * mj.timestep(), x, u0);
    mj.Step(k * mj.timestep(), x, u0, x_next);
    x = x_next;
  }
  std::cout << "MuJoCo cartpole final state: " << x.transpose() << "\n";
  return std::abs(x(1)) < 0.05 ? 0 : 1;
}
