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
          <body name="tip" pos="0 0 0.5"/>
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

TEST(MuJoCoBridgeTest, BodyPositionJacobianAndMultiThreadGnms) {
  auto mj = MuJoCoDynamics::FromXmlString(kCartpoleXml);
  const int tip_id = mj.BodyId("tip");
  Vector x(4);
  x << 0.2, 0.35, -0.1, 0.2;

  Vector p(3);
  Matrix J(3, 4);
  mj.BodyPositionAndJacobian(x, tip_id, VectorRef(p), MatrixRef(J));
  for (int i = 0; i < 2; ++i) {
    Vector xp = x, xm = x;
    xp(i) += 1e-6;
    xm(i) -= 1e-6;
    const Vector col_fd = (mj.BodyPosition(xp.head(2), tip_id) -
                           mj.BodyPosition(xm.head(2), tip_id)) /
                          2e-6;
    EXPECT_LT((J.col(i) - col_fd).cwiseAbs().maxCoeff(), 1e-8);
  }
  EXPECT_LT(J.rightCols(2).cwiseAbs().maxCoeff(), 1e-12);

  // Exercise thread-local mjData workspaces under multi-threaded GNMS.
  auto dyn = mj.AsDiscreteDynamics();
  CostModel cost = CostModel::Composite(4, 1);
  Vector p_goal(3);
  p_goal << 0.25, 0.0, 0.50;
  cost.AddStageTerm(
      mj.CreateBodyPositionCost("tip", Matrix::Identity(3, 3) * 40.0, p_goal));
  cost.AddTerminalTerm(
      mj.CreateBodyPositionCost("tip", Matrix::Identity(3, 3) * 200.0, p_goal));
  Matrix Q_reg = Matrix::Zero(4, 4);
  Q_reg.diagonal() << 0.0, 2.0, 0.2, 0.4;
  cost.AddStageTerm(CostTerm::Quadratic(Q_reg, Matrix::Constant(1, 1, 0.02)));

  GNMS::Options opts;
  opts.max_iterations = 25;
  opts.num_threads = 4;
  GNMS gnms(dyn, cost, 60, mj.timestep(), opts);
  StateFeedbackPolicy pol;
  Vector x0(4);
  x0 << 0.0, 0.20, 0.0, 0.0;
  const auto res = gnms.Solve(x0, pol);
  EXPECT_TRUE(res.converged);
  const Vector p_final =
      mj.BodyPosition(gnms.x_trajectory().back().head(2), tip_id);
  EXPECT_LT((p_final - p_goal).norm(), 0.05);
}

}  // namespace
}  // namespace ct
