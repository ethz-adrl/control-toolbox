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

}  // namespace
}  // namespace ct::models
