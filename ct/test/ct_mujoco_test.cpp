#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <thread>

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

TEST(MuJoCoBridgeTest, Issue226SafetyRk4QueryDataZeroActuatorAndThreadGc) {
  // #35: Step() validates x_next size cleanly instead of dereferencing null.
  {
    auto mj = MuJoCoDynamics::FromXmlString(kCartpoleXml);
    Vector x = Vector::Zero(mj.nx());
    Vector u = Vector::Zero(mj.nu());
    Vector bad_x_next;
    EXPECT_THROW(mj.Step(0.0, x, u, bad_x_next), std::invalid_argument);
  }

  // #36 & #74: RK4 integrator falls back cleanly without mjERROR;
  // centered=false is honored and invalid eps is rejected.
  {
    const char* kRk4Xml = R"(
      <mujoco>
        <option timestep="0.02" integrator="RK4"/>
        <worldbody>
          <body name="pend" pos="0 0 0">
            <joint name="hinge" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 0.5" size="0.03" mass="1.0"/>
          </body>
        </worldbody>
        <actuator><motor joint="hinge" gear="5"/></actuator>
      </mujoco>
    )";
    auto mj = MuJoCoDynamics::FromXmlString(kRk4Xml);
    Vector x(2), u(1);
    x << 0.4, -0.3;
    u << 0.5;
    Matrix Ac(2, 2), Bc(2, 1), Af(2, 2), Bf(2, 1);
    EXPECT_NO_THROW(mj.Linearize(0.0, x, u, Ac, Bc, 1e-6, true, 1));
    mj.Linearize(0.0, x, u, Af, Bf, 1e-2, false, 1);
    Matrix Ac_coarse(2, 2), Bc_coarse(2, 1);
    mj.Linearize(0.0, x, u, Ac_coarse, Bc_coarse, 1e-2, true, 1);
    // Forward vs central FD at coarse eps must differ measurably on nonlinear
    // ODE.
    EXPECT_GT((Af - Ac_coarse).cwiseAbs().maxCoeff(), 1e-5);
    EXPECT_THROW(mj.Linearize(0.0, x, u, Ac, Bc, 0.0, true, 1),
                 std::invalid_argument);
    EXPECT_THROW(
        mj.Linearize(0.0, x, u, Ac, Bc,
                     std::numeric_limits<double>::quiet_NaN(), true, 1),
        std::invalid_argument);
  }

  // #75: Moved-from & null-copied MuJoCoDynamics zero dims & throw cleanly.
  {
    auto mj = MuJoCoDynamics::FromXmlString(kCartpoleXml);
    MuJoCoDynamics moved(std::move(mj));
    EXPECT_EQ(mj.nx(), 0);
    EXPECT_EQ(mj.nu(), 0);
    Vector x, u, xn;
    EXPECT_THROW(mj.SetState(x, u), std::logic_error);
    EXPECT_THROW(mj.GetState(x), std::logic_error);
    EXPECT_THROW(mj.Step(0.0, x, u, xn), std::logic_error);
    MuJoCoDynamics copied_empty = mj;
    EXPECT_EQ(copied_empty.nx(), 0);
    EXPECT_THROW((void)copied_empty.BodyPosition(x, 0), std::logic_error);
  }

  // #76: Const query calls do not clobber live simulation state in ws.data.
  {
    auto mj = MuJoCoDynamics::FromXmlString(kCartpoleXml);
    const int tip_id = mj.BodyId("tip");
    Vector x0(4), u0(1), x_read(4);
    x0 << 0.15, 0.45, -0.2, 0.3;
    u0 << 0.1;
    mj.SetState(x0, u0);

    Vector q_other(2);
    q_other << -0.9, -1.2;
    (void)mj.BodyPosition(q_other, tip_id);
    Vector x_other(4), p(3);
    x_other << -0.9, -1.2, 0.0, 0.0;
    Matrix J(3, 4);
    mj.BodyPositionAndJacobian(x_other, tip_id, p, J);
    (void)mj.GravityBias(q_other);

    mj.GetState(x_read);
    EXPECT_LT((x_read - x0).norm(), 1e-12);
  }

  // #90: Unactuated nu == 0 model loads, steps, and linearizes cleanly.
  {
    const char* kPassiveXml = R"(
      <mujoco>
        <option timestep="0.01"/>
        <worldbody>
          <body name="pend" pos="0 0 0">
            <joint name="hinge" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 0.5" size="0.03" mass="1.0"/>
          </body>
        </worldbody>
      </mujoco>
    )";
    auto mj = MuJoCoDynamics::FromXmlString(kPassiveXml);
    EXPECT_EQ(mj.nu(), 0);
    Vector x(2), xn(2), u(0);
    x << 0.3, 0.1;
    EXPECT_NO_THROW(mj.Step(0.0, x, u, xn));
    Matrix A(2, 2), B(2, 0);
    EXPECT_NO_THROW(mj.Linearize(0.0, x, u, A, B, 1e-6, true, 1));
    EXPECT_TRUE(A.allFinite());
  }

  // #37: Ephemeral worker threads clean up thread workspaces without error.
  {
    auto mj = MuJoCoDynamics::FromXmlString(kCartpoleXml);
    for (int iter = 0; iter < 8; ++iter) {
      std::thread t([&mj]() {
        Vector x = Vector::Zero(mj.nx());
        Vector u = Vector::Zero(mj.nu());
        Vector xn = Vector::Zero(mj.nx());
        mj.Step(0.0, x, u, xn);
      });
      t.join();
    }
    Vector x = Vector::Zero(mj.nx()), u = Vector::Zero(mj.nu()),
           xn = Vector::Zero(mj.nx());
    EXPECT_NO_THROW(mj.Step(0.0, x, u, xn));
  }
}

TEST(MuJoCoBridgeTest, FreeJointAndBallJointTaskSpaceJacobiansAndStepSafety) {
  const char* kFreeAndBallXml = R"(
    <mujoco>
      <option timestep="0.02"/>
      <worldbody>
        <body name="base" pos="0 0 0.5">
          <freejoint name="root"/>
          <geom type="box" size="0.1 0.1 0.05" mass="2.0"/>
          <body name="arm" pos="0.12 0 -0.04">
            <joint name="shoulder" type="ball"/>
            <geom type="capsule" fromto="0 0 0 0 0 -0.35" size="0.02" mass="0.4"/>
            <site name="ee_site" pos="0 0 -0.35" size="0.02"/>
          </body>
        </body>
      </worldbody>
      <actuator>
        <motor name="fz" joint="root" gear="0 0 1 0 0 0"/>
        <motor name="rx" joint="root" gear="0 0 0 1 0 0"/>
        <motor name="ry" joint="root" gear="0 0 0 0 1 0"/>
        <motor name="tx" joint="shoulder" gear="1 0 0"/>
        <motor name="ty" joint="shoulder" gear="0 1 0"/>
        <motor name="tz" joint="shoulder" gear="0 0 1"/>
      </actuator>
    </mujoco>
  )";

  auto mj = MuJoCoDynamics::FromXmlString(kFreeAndBallXml);
  ASSERT_EQ(mj.nq(), 11);
  ASSERT_EQ(mj.nv(), 9);
  ASSERT_EQ(mj.nx(), 20);
  ASSERT_EQ(mj.nu(), 6);
  EXPECT_NEAR(mj.TotalMass(), 2.4, 1e-9);

  // Test with deliberately non-unit quaternions to verify projection factor.
  Vector x = Vector::Zero(mj.nx());
  x << 0.1, -0.2, 0.65, 0.9, 0.25, -0.15, 0.3, 0.85, -0.2, 0.35, -0.1;
  const int arm_id = mj.BodyId("arm");
  const int ee_sid = mj.SiteId("ee_site");

  Vector p_body(3), p_pose(3), p_site(3);
  Matrix R_body(3, 3), J_body(3, mj.nx()), J_pose_p(3, mj.nx()),
      J_pose_r(3, mj.nx()), J_site(3, mj.nx());
  mj.BodyPositionAndJacobian(x, arm_id, VectorRef(p_body), MatrixRef(J_body));
  mj.BodyPoseAndJacobian(x, arm_id, VectorRef(p_pose), MatrixRef(R_body),
                         MatrixRef(J_pose_p), MatrixRef(J_pose_r));
  mj.SitePositionAndJacobian(x, ee_sid, VectorRef(p_site), MatrixRef(J_site));

  EXPECT_LT((p_body - p_pose).norm(), 1e-12);
  EXPECT_LT((J_body - J_pose_p).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_LT((p_site - mj.SitePosition(x.head(mj.nq()), ee_sid)).norm(), 1e-12);

  constexpr double kEps = 1e-6;
  for (int i = 0; i < mj.nq(); ++i) {
    Vector xp = x, xm = x;
    xp(i) += kEps;
    xm(i) -= kEps;
    const Vector dp_body = (mj.BodyPosition(xp.head(mj.nq()), arm_id) -
                            mj.BodyPosition(xm.head(mj.nq()), arm_id)) /
                           (2.0 * kEps);
    const Vector dp_site = (mj.SitePosition(xp.head(mj.nq()), ee_sid) -
                            mj.SitePosition(xm.head(mj.nq()), ee_sid)) /
                           (2.0 * kEps);
    EXPECT_LT((J_body.col(i) - dp_body).norm(), 1e-6);
    EXPECT_LT((J_site.col(i) - dp_site).norm(), 1e-6);

    Vector p_plus(3), p_minus(3);
    Matrix R_plus(3, 3), R_minus(3, 3);
    mj.BodyPose(xp.head(mj.nq()), arm_id, VectorRef(p_plus), MatrixRef(R_plus));
    mj.BodyPose(xm.head(mj.nq()), arm_id, VectorRef(p_minus),
                MatrixRef(R_minus));
    const Matrix dR_skew =
        ((R_plus - R_minus) / (2.0 * kEps)) * R_body.transpose();
    const Vector w_fd =
        (Vector(3) << dR_skew(2, 1), dR_skew(0, 2), dR_skew(1, 0)).finished();
    EXPECT_LT((J_pose_r.col(i) - w_fd).norm(), 1e-6);
  }
  EXPECT_LT(J_body.rightCols(mj.nv()).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_LT(J_site.rightCols(mj.nv()).cwiseAbs().maxCoeff(), 1e-12);

  // Step safety: non-finite or diverging inputs yield NaN cleanly, while normal
  // step normalizes quaternion length cleanly.
  Vector xn(mj.nx());
  Vector u_zero = Vector::Zero(mj.nu());
  mj.Step(0.0, x, u_zero, xn);
  EXPECT_TRUE(xn.allFinite());
  EXPECT_NEAR(xn.segment<4>(3).norm(), 1.0, 1e-6);

  Vector x_bad = x;
  x_bad(0) = std::numeric_limits<double>::quiet_NaN();
  mj.Step(0.0, x_bad, u_zero, xn);
  EXPECT_FALSE(xn.allFinite());

  Vector u_huge = Vector::Constant(mj.nu(), 1e10);
  mj.Step(0.0, x, u_huge, xn);
  EXPECT_FALSE(xn.allFinite());

  // Multi-threaded GNMS solves freejoint + pose + site tracking end-to-end.
  auto dyn = mj.AsDiscreteDynamics();
  CostModel cost = CostModel::Composite(mj.nx(), mj.nu());
  Vector p_goal(3);
  p_goal << 0.27, 0.05, 0.198;
  Vector p_base_ref(3);
  p_base_ref << 0.0, 0.0, 0.55;
  cost.AddStageTerm(mj.CreateBodyPoseCost(
      "base", Matrix::Identity(3, 3) * 15.0, Matrix::Identity(3, 3) * 20.0,
      p_base_ref, Matrix::Identity(3, 3), Matrix::Identity(3, 3) * 60.0,
      Matrix::Identity(3, 3) * 60.0));
  cost.AddStageTerm(
      mj.CreateSitePositionCost("ee_site", Matrix::Identity(3, 3) * 40.0,
                                p_goal, Matrix::Identity(3, 3) * 200.0));
  Matrix Q_reg = Matrix::Zero(mj.nx(), mj.nx());
  Q_reg.diagonal().tail(mj.nv()).setConstant(0.4);
  Vector u_hover = Vector::Zero(mj.nu());
  u_hover(0) = mj.TotalMass() * 9.81;
  cost.AddStageTerm(
      CostTerm::Quadratic(Q_reg, Matrix::Identity(mj.nu(), mj.nu()) * 0.01,
                          Vector::Zero(mj.nx()), u_hover));

  Vector x_init = Vector::Zero(mj.nx());
  x_init(2) = 0.55;
  x_init(3) = 1.0;
  x_init(7) = 1.0;
  GNMS::Options opts;
  opts.max_iterations = 25;
  opts.num_threads = 2;
  GNMS gnms(dyn, cost, 30, mj.timestep(), opts);
  StateFeedbackPolicy pol;
  const std::vector<Vector> x_warm(31, x_init);
  const std::vector<Vector> u_warm(30, u_hover);
  gnms.SetInitialGuess(x_warm, u_warm);
  const auto res = gnms.Solve(x_init, pol);
  EXPECT_TRUE(res.converged);
  const Vector p_ee_end =
      mj.SitePosition(gnms.x_trajectory().back().head(mj.nq()), ee_sid);
  EXPECT_LT((p_ee_end - p_goal).norm(), 0.05);
}

TEST(MuJoCoBridgeTest, IntrospectionLimitsContactForceAndLinearizeSafety) {
  const char* kGroundHopperXml = R"(
    <mujoco>
      <option timestep="0.01"/>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1"/>
        <body name="body" pos="0 0 0.5">
          <freejoint name="root"/>
          <geom name="torso_g" type="box" size="0.1 0.1 0.05" mass="2.0"/>
          <body name="leg" pos="0 0 -0.25">
            <joint name="knee" type="slide" axis="0 0 -1" limited="true" range="-0.15 0.2"/>
            <geom name="foot_g" type="sphere" pos="0 0 -0.22" size="0.03" mass="0.5"/>
          </body>
        </body>
      </worldbody>
      <actuator>
        <motor name="leg_motor" joint="knee" gear="1" ctrllimited="false"/>
      </actuator>
    </mujoco>
  )";

  auto mj = MuJoCoDynamics::FromXmlString(kGroundHopperXml);
  EXPECT_EQ(mj.BodyNames().size(), 3u);
  EXPECT_EQ(mj.ActuatorNames(), std::vector<std::string>{"leg_motor"});

  const Matrix ctrl_rng = mj.ActuatorCtrlRanges();
  ASSERT_EQ(ctrl_rng.rows(), 1);
  EXPECT_TRUE(std::isinf(ctrl_rng(0, 0)) && ctrl_rng(0, 0) < 0.0);
  EXPECT_TRUE(std::isinf(ctrl_rng(0, 1)) && ctrl_rng(0, 1) > 0.0);

  const Vector qlb = mj.LowerPositionLimits();
  const Vector qub = mj.UpperPositionLimits();
  EXPECT_TRUE(std::isinf(qlb(0)));
  EXPECT_NEAR(qlb(7), -0.15, 1e-12);
  EXPECT_NEAR(qub(7), 0.20, 1e-12);

  const Vector q0 = mj.Qpos0();
  const Matrix M_act = mj.ActuatorMomentMatrix(q0);
  ASSERT_EQ(M_act.rows(), 1);
  ASSERT_EQ(M_act.cols(), mj.nv());
  EXPECT_NEAR(M_act(0, 6), 1.0, 1e-12);

  // Drop slightly onto floor so ContactDetails() reports non-zero upward force.
  Vector x = Vector::Zero(mj.nx());
  x.head(mj.nq()) = q0;
  Vector u = Vector::Zero(mj.nu());
  Vector xn(mj.nx());
  for (int k = 0; k < 12; ++k) {
    mj.Step(k * mj.timestep(), x, u, xn);
    x = xn;
  }
  const auto contacts = mj.ContactDetails();
  ASSERT_GE(contacts.size(), 1u);
  EXPECT_GT(contacts[0].force_world[2], 1.0);
  EXPECT_EQ(contacts[0].geom1, "floor");
  EXPECT_EQ(contacts[0].geom2, "foot_g");

  // Linearize returns NaN cleanly when given non-finite state.
  Matrix A(mj.nx(), mj.nx()), B(mj.nx(), mj.nu());
  Vector x_nan = x;
  x_nan(0) = std::numeric_limits<double>::quiet_NaN();
  mj.Linearize(0.0, x_nan, u, MatrixRef(A), MatrixRef(B));
  EXPECT_FALSE(A.allFinite());
}

}  // namespace
}  // namespace ct
