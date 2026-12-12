#include <gtest/gtest.h>

#include <cmath>

#include "ct/ct.hpp"
#include "ct/mujoco.hpp"

namespace ct {
namespace {

const char* kCartpoleXml = R"(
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

TEST(MuJoCoBridgeTest, TransitionFdMatchesCentralFiniteDiff) {
  auto mj = MuJoCoDynamics::FromXmlString(kCartpoleXml);
  ASSERT_EQ(mj.nx(), 4);
  ASSERT_EQ(mj.nu(), 1);

  Vector x(4);
  x << 0.1, 0.2, -0.3, 0.4;
  Vector u(1);
  u << 0.7;

  Matrix A_mj(4, 4), B_mj(4, 1);
  mj.Linearize(0.0, x, u, A_mj, B_mj, 1e-6, true, 1);

  Matrix A_fd(4, 4), B_fd(4, 1);
  FiniteDiffLinearizer fd(4, 1, 4, 1e-6);
  fd.Linearize(
      [&mj](double t, const ConstVectorRef& xx, const ConstVectorRef& uu,
            VectorRef xn) { mj.Step(t, xx, uu, xn, 1); },
      0.0, x, u, A_fd, B_fd);

  EXPECT_LT((A_mj - A_fd).cwiseAbs().maxCoeff(), 1e-5);
  EXPECT_LT((B_mj - B_fd).cwiseAbs().maxCoeff(), 1e-5);
}

TEST(MuJoCoBridgeTest, CartpoleMpcStabilizesUpright) {
  auto mj = MuJoCoDynamics::FromXmlString(kCartpoleXml);
  auto dyn = mj.AsDiscreteDynamics();

  Matrix Q = Matrix::Zero(mj.nx(), mj.nx());
  Q.diagonal() << 1.0, 15.0, 0.2, 1.0;
  Matrix R = Matrix::Constant(mj.nu(), mj.nu(), 0.05);
  CostModel cost = CostModel::Quadratic(Q, R, Q * 50.0);

  MPC mpc(dyn, cost, 30, mj.timestep());
  Vector x(4);
  x << 0.0, 0.25, 0.0, 0.0;
  Vector u0(1), x_next(4);
  for (int k = 0; k < 90; ++k) {
    mpc.Step(k * mj.timestep(), x, u0);
    mj.Step(k * mj.timestep(), x, u0, x_next);
    x = x_next;
  }
  EXPECT_LT(std::abs(x(1)), 0.03);
}

}  // namespace
}  // namespace ct
