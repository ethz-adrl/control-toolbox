#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "ct/ct.hpp"
#include "ct/models/models.hpp"
#ifdef CT_USE_PINOCCHIO
#include "ct/pinocchio.hpp"
#endif
#ifdef CT_USE_MUJOCO
#include <mujoco/mujoco.h>

#include "ct/mujoco.hpp"
#endif

namespace ct::models {
namespace {

TEST(CtModelsTest, AllSevenAssetFilesResolve) {
  const auto names = ListModels();
  EXPECT_EQ(names.size(), 7u);
  for (const auto& name : names) {
    EXPECT_FALSE(UrdfPath(name).empty()) << name;
    EXPECT_FALSE(MjcfPath(name).empty()) << name;
  }
}

TEST(CtModelsTest, StandaloneAnalyticalModelsEquilibriaAndEnergy) {
  // Pendulum upright & hanging equilibria + Jacobian check
  {
    Vector x = Vector::Zero(pendulum::kStateDim);
    Vector u = Vector::Zero(pendulum::kControlDim);
    Vector dx(2);
    pendulum::Ode(0.0, x, u, VectorRef(dx));
    EXPECT_NEAR(dx.norm(), 0.0, 1e-12);
    Matrix A(2, 2), B(2, 1);
    pendulum::Jacobian(0.0, x, u, MatrixRef(A), MatrixRef(B));
    EXPECT_LT(A(1, 0), 0.0);
  }

  // Double pendulum hanging equilibrium + discrete dynamics
  {
    Vector x = Vector::Zero(double_pendulum::kStateDim);
    Vector u = Vector::Zero(double_pendulum::kControlDim);
    Vector xn(4);
    const DiscreteDynamics d = double_pendulum::CreateDiscreteDynamics(0.01);
    d.Evaluate(0.0, x, u, VectorRef(xn));
    EXPECT_NEAR(xn.norm(), 0.0, 1e-12);
  }

  // Quadrotor hover equilibrium
  {
    Vector x = Vector::Zero(quadrotor::kStateDim);
    Vector u(4);
    u << quadrotor::kFHover, 0.0, 0.0, 0.0;
    Vector dx(12);
    quadrotor::QuadrotorOde(0.0, x, u, VectorRef(dx));
    EXPECT_NEAR(dx.norm(), 0.0, 1e-12);
  }

  // QuadrotorWithLoad hover equilibrium & coupled energy conservation
  {
    const quadrotor_with_load::Parameters params;
    Vector x = Vector::Zero(quadrotor_with_load::kStateDim);
    Vector u(4);
    u << params.hover_thrust(), 0.0, 0.0, 0.0;
    Vector dx(16);
    quadrotor_with_load::Ode(0.0, x, u, VectorRef(dx), params);
    EXPECT_NEAR(dx.norm(), 0.0, 1e-12);

    // Undamped coupled pendulum-quadrotor free fall/swing energy conservation
    quadrotor_with_load::Parameters undamped = params;
    undamped.cable_damping = 0.0;
    x(6) = 0.35;
    x(7) = -0.25;
    x(8) = 0.4;
    const auto energy = [&](const Vector& s) {
      const double ax = s(6), ay = s(7);
      const double dax = s(14), day = s(15);
      const Eigen::Vector3d v_q = s.segment<3>(8);
      const Eigen::Vector3d p_q = s.head<3>();
      const Eigen::Vector3d p_l =
          quadrotor_with_load::PayloadPosition(s, undamped);
      const double sax = std::sin(ax), cax = std::cos(ax);
      const double say = std::sin(ay), cay = std::cos(ay);
      Eigen::Matrix<double, 3, 2> Jq;
      Jq << 0.0, cay, -cax * cay, sax * say, sax * cay, cax * say;
      const Eigen::Vector3d v_l =
          v_q + undamped.cable_length * (Jq * Eigen::Vector2d(dax, day));
      return 0.5 * undamped.m_quad * v_q.squaredNorm() +
             0.5 * undamped.m_load * v_l.squaredNorm() +
             undamped.m_quad * undamped.gravity * p_q(2) +
             undamped.m_load * undamped.gravity * p_l(2);
    };
    const double e0 = energy(x);
    const DiscreteDynamics dyn =
        quadrotor_with_load::CreateDiscreteDynamics(0.005, 4, undamped);
    const Vector u_zero = Vector::Zero(4);
    Vector xn(16);
    for (int k = 0; k < 100; ++k) {
      dyn.Evaluate(0.0, x, u_zero, VectorRef(xn));
      x = xn;
    }
    EXPECT_NEAR(energy(x), e0, 1e-6);
  }
}

#ifdef CT_USE_PINOCCHIO
TEST(CtModelsTest, AllRobotsLoadInPinocchioFromUrdfAndMjcf) {
  // Pendulum & double pendulum
  {
    auto p_urdf = PinocchioDynamics::FromUrdf(UrdfPath("pendulum"));
    auto p_xml = PinocchioDynamics::FromMjcf(MjcfPath("pendulum"));
    EXPECT_EQ(p_urdf.nu(), 1);
    EXPECT_EQ(p_xml.nu(), 1);
    (void)p_urdf.FrameId("tip");
    (void)p_xml.FrameId("tip");

    auto dp_urdf = PinocchioDynamics::FromUrdf(UrdfPath("double_pendulum"));
    auto dp_xml = PinocchioDynamics::FromMjcf(MjcfPath("double_pendulum"));
    EXPECT_EQ(dp_urdf.nu(), 2);
    EXPECT_EQ(dp_xml.nu(), 2);
  }

  // Quadrotor with swung load (positive-definite inertias!)
  {
    auto ql =
        PinocchioDynamics::FromUrdf(UrdfPath("quadrotor_with_load"), true);
    EXPECT_EQ(ql.nu(), 2);
    (void)ql.FrameId("load_center");
  }

  // Franka Emika Panda (7-DOF arm)
  {
    auto panda_u = PinocchioDynamics::FromUrdf(UrdfPath("panda"), false);
    auto panda_m = PinocchioDynamics::FromMjcf(MjcfPath("panda"), false);
    EXPECT_EQ(panda_u.nx(), 14);
    EXPECT_EQ(panda_u.nu(), 7);
    EXPECT_EQ(panda_m.nx(), 14);
    EXPECT_EQ(panda_m.nu(), 7);
    EXPECT_NEAR(panda_u.total_mass(), panda_m.total_mass(), 1e-4);
    const Vector p_u = panda_u.FramePosition(panda_u.NeutralConfiguration(),
                                             panda_u.FrameId("ee_frame"));
    const Vector p_m = panda_m.FramePosition(panda_m.NeutralConfiguration(),
                                             panda_m.FrameId("ee_frame"));
    EXPECT_LT((p_u - p_m).norm(), 1e-4);
  }

  // ANYmal C (12-DOF quadruped with 4 foot frames & canyon contact)
  {
    ContactParams cp;
    cp.terrain = TerrainKind::kCanyon;
    std::vector<std::string> feet = {"LF_FOOT", "RF_FOOT", "LH_FOOT",
                                     "RH_FOOT"};
    auto anymal_u =
        PinocchioDynamics::FromUrdf(UrdfPath("anymal_c"), true, cp, feet);
    auto anymal_m =
        PinocchioDynamics::FromMjcf(MjcfPath("anymal_c"), true, cp, feet);
    EXPECT_EQ(anymal_u.nx(), 37);
    EXPECT_EQ(anymal_u.nu(), 12);
    EXPECT_EQ(anymal_m.nx(), 37);
    EXPECT_EQ(anymal_m.nu(), 12);
    EXPECT_GT(anymal_u.total_mass(), 40.0);
    EXPECT_GT(anymal_m.total_mass(), 40.0);
    Vector q_u = anymal_u.NeutralConfiguration();
    Vector q_m = anymal_m.NeutralConfiguration();
    for (int i = 0; i < 4; ++i) {
      q_u(7 + 3 * i + 1) = 0.55;
      q_u(7 + 3 * i + 2) = -1.1;
    }
    // Check both have valid *_FOOT kinematics
    for (const auto& f : feet) {
      EXPECT_TRUE(anymal_u.FramePosition(q_u, anymal_u.FrameId(f)).allFinite());
      EXPECT_TRUE(anymal_m.FramePosition(q_m, anymal_m.FrameId(f)).allFinite());
    }
  }

  // Humanoid Dual Arm (Unitree G1 15-DOF upper body)
  {
    auto g1_u =
        PinocchioDynamics::FromUrdf(UrdfPath("humanoid_dual_arm"), false);
    auto g1_m =
        PinocchioDynamics::FromMjcf(MjcfPath("humanoid_dual_arm"), false);
    EXPECT_EQ(g1_u.nx(), 30);
    EXPECT_EQ(g1_u.nu(), 15);
    EXPECT_EQ(g1_m.nx(), 30);
    EXPECT_EQ(g1_m.nu(), 15);
    (void)g1_u.FrameId("left_rubber_hand");
    (void)g1_u.FrameId("right_rubber_hand");
    (void)g1_m.FrameId("left_rubber_hand");
    (void)g1_m.FrameId("right_rubber_hand");
  }
}
#endif

#ifdef CT_USE_MUJOCO
TEST(CtModelsTest, AllMjcfModelsLoadInMuJoCo) {
  for (const auto& name : ListModels()) {
    auto mj = MuJoCoDynamics::FromXmlPath(MjcfPath(name));
    EXPECT_GT(mj.nx(), 0) << name;
    EXPECT_GT(mj.nu(), 0) << name;
  }
}
#endif

TEST(CtModelsTest, Issue226UrdfMjcfAndQuadrotorWithLoadConsistency) {
  // #34 & #77: quadrotor_with_load angular acceleration at qth=0 matches
  // quadrotor::QuadrotorOde (sth -> cth fix), and PayloadPosition matches
  // URDF/MJCF right-hand-rule roll (+X) / pitch (+Y) signs.
  {
    quadrotor_with_load::Parameters p;
    p.cable_damping = 0.0;
    Vector x = Vector::Zero(quadrotor_with_load::kStateDim);
    x(3) = 0.25;
    x(4) = 0.0;
    x(11) = 1.4;
    x(12) = -0.8;
    x(13) = 2.1;
    Vector u = Vector::Zero(quadrotor_with_load::kControlDim);

    Vector x_quad = Vector::Zero(quadrotor::kStateDim);
    x_quad(3) = x(3);
    x_quad(4) = x(4);
    x_quad(5) = x(5);
    x_quad(9) = x(11);
    x_quad(10) = x(12);
    x_quad(11) = x(13);
    Vector dx_ql(quadrotor_with_load::kStateDim), dx_q(quadrotor::kStateDim);
    quadrotor_with_load::Ode(0.0, x, u, VectorRef(dx_ql), p);
    quadrotor::QuadrotorOde(0.0, x_quad, u, VectorRef(dx_q));
    EXPECT_NEAR(dx_ql(11), dx_q(9), 1e-12);
    EXPECT_NEAR(dx_ql(12), dx_q(10), 1e-12);
    EXPECT_NEAR(dx_ql(13), dx_q(11), 1e-12);

#ifdef CT_USE_PINOCCHIO
    auto pin_ql = PinocchioDynamics::FromUrdf(UrdfPath("quadrotor_with_load"),
                                              true);
    Vector q_urdf = Vector::Zero(pin_ql.nq());
    q_urdf(6) = 1.0;
    q_urdf(7) = 0.2;
    q_urdf(8) = -0.15;
    Vector x_hpp = Vector::Zero(quadrotor_with_load::kStateDim);
    x_hpp(6) = 0.2;
    x_hpp(7) = -0.15;
    const Vector p_urdf =
        pin_ql.FramePosition(q_urdf, pin_ql.FrameId("load_center"));
    const Eigen::Vector3d p_hpp =
        quadrotor_with_load::PayloadPosition(x_hpp, p);
    EXPECT_LT((p_urdf - p_hpp).norm(), 1e-6);
#endif
  }

#ifdef CT_USE_PINOCCHIO
  // #38: Panda URDF vs MJCF ee_frame orientation & position agreement.
  {
    auto panda_u = PinocchioDynamics::FromUrdf(UrdfPath("panda"), false);
    auto panda_m = PinocchioDynamics::FromMjcf(MjcfPath("panda"), false);
    Vector q = Vector::Zero(7);
    q << 0.1, -0.4, 0.2, -1.8, 0.3, 1.5, -0.7;
    Vector p_u(3), p_m(3);
    Matrix R_u(3, 3), R_m(3, 3);
    panda_u.FramePose(q, panda_u.FrameId("ee_frame"), VectorRef(p_u),
                      MatrixRef(R_u));
    panda_m.FramePose(q, panda_m.FrameId("ee_frame"), VectorRef(p_m),
                      MatrixRef(R_m));
    EXPECT_LT((p_u - p_m).norm(), 1e-5);
    EXPECT_LT((R_u - R_m).norm(), 1e-5);
  }

  // #39: Humanoid Dual Arm URDF vs MJCF mass & hand placement agreement.
  {
    auto g1_u =
        PinocchioDynamics::FromUrdf(UrdfPath("humanoid_dual_arm"), false);
    auto g1_m =
        PinocchioDynamics::FromMjcf(MjcfPath("humanoid_dual_arm"), false);
    EXPECT_NEAR(g1_u.total_mass(), g1_m.total_mass(), 1e-3);
    const Vector q = Vector::Zero(g1_u.nu());
    const Vector pl_u = g1_u.FramePosition(q, g1_u.FrameId("left_rubber_hand"));
    const Vector pl_m = g1_m.FramePosition(q, g1_m.FrameId("left_rubber_hand"));
    EXPECT_LT((pl_u - pl_m).norm(), 1e-3);
  }
#endif

#if defined(CT_USE_PINOCCHIO) && defined(CT_USE_MUJOCO)
  // #40: No phantom geom masses inferred by MuJoCo in Panda / Humanoid / ANYmal.
  auto mj_total_mass = [](const MuJoCoDynamics& mj) {
    const mjModel* m = mj.model();
    double sum = 0.0;
    for (int i = 0; i < m->nbody; ++i) {
      if (m->body_weldid[i] != 0) {
        sum += m->body_mass[i];
      }
    }
    return sum;
  };
  {
    auto panda_pin = PinocchioDynamics::FromMjcf(MjcfPath("panda"), false);
    auto panda_mj = MuJoCoDynamics::FromXmlPath(MjcfPath("panda"));
    EXPECT_NEAR(mj_total_mass(panda_mj), panda_pin.total_mass(), 1e-4);

    auto g1_pin =
        PinocchioDynamics::FromMjcf(MjcfPath("humanoid_dual_arm"), false);
    auto g1_mj = MuJoCoDynamics::FromXmlPath(MjcfPath("humanoid_dual_arm"));
    EXPECT_NEAR(mj_total_mass(g1_mj), g1_pin.total_mass(), 1e-3);

    auto anymal_pin = PinocchioDynamics::FromMjcf(MjcfPath("anymal_c"), true);
    auto anymal_mj = MuJoCoDynamics::FromXmlPath(MjcfPath("anymal_c"));
    EXPECT_NEAR(mj_total_mass(anymal_mj), anymal_pin.total_mass(), 1e-3);
  }
#endif
}

}  // namespace
}  // namespace ct::models
