#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <new>
#include <string>
#include <vector>

#include "ct/ct.hpp"
#include "ct/pinocchio.hpp"

namespace {

thread_local bool g_forbid_cpp_alloc = false;
thread_local int g_cpp_alloc_count = 0;

struct RealtimeNoMallocGuard {
  RealtimeNoMallocGuard() {
    g_cpp_alloc_count = 0;
    g_forbid_cpp_alloc = true;
    Eigen::internal::set_is_malloc_allowed(false);
  }
  ~RealtimeNoMallocGuard() {
    Eigen::internal::set_is_malloc_allowed(true);
    g_forbid_cpp_alloc = false;
  }
};

}  // namespace

#if defined(__SANITIZE_ADDRESS__)
#define CT_UNDER_ASAN 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define CT_UNDER_ASAN 1
#endif
#endif

#if !defined(CT_UNDER_ASAN)
#if defined(__GNUC__) || defined(__clang__)
#define CT_NOINLINE __attribute__((noinline))
#else
#define CT_NOINLINE
#endif

CT_NOINLINE void* operator new(std::size_t size) {
  if (g_forbid_cpp_alloc) {
    ++g_cpp_alloc_count;
  }
  void* ptr = std::malloc(size == 0 ? 1 : size);
  if (!ptr) {
    throw std::bad_alloc();
  }
  return ptr;
}
void* operator new[](std::size_t size) { return ::operator new(size); }
CT_NOINLINE void operator delete(void* ptr) noexcept { std::free(ptr); }
CT_NOINLINE void operator delete(void* ptr, std::size_t) noexcept {
  std::free(ptr);
}
void operator delete[](void* ptr) noexcept { std::free(ptr); }
void operator delete[](void* ptr, std::size_t) noexcept { std::free(ptr); }
#endif

namespace ct {
namespace {

const char* kArm2Urdf = R"XML(
<robot name="arm2">
  <link name="base">
    <inertial><mass value="2.0"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="l1"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 1 0"/>
    <limit lower="-2.8" upper="2.8" effort="40" velocity="8"/>
  </joint>
  <link name="l1">
    <inertial><origin xyz="0 0 0.25"/><mass value="1.5"/><inertia ixx="0.03" ixy="0" ixz="0" iyy="0.03" iyz="0" izz="0.01"/></inertial>
  </link>
  <joint name="j2" type="revolute">
    <parent link="l1"/><child link="l2"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 1 0"/>
    <limit lower="-2.8" upper="2.8" effort="25" velocity="8"/>
  </joint>
  <link name="l2">
    <inertial><origin xyz="0 0 0.25"/><mass value="1.0"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.01"/></inertial>
  </link>
  <joint name="ee_joint" type="fixed">
    <parent link="l2"/><child link="ee"/><origin xyz="0 0 0.5"/>
  </joint>
  <link name="ee"/>
</robot>
)XML";

const char* kQuadrupedUrdf = R"XML(
<robot name="mini_quad">
  <link name="trunk">
    <inertial>
      <mass value="12.0"/>
      <inertia ixx="0.18" ixy="0.0" ixz="0.0" iyy="0.35" iyz="0.0" izz="0.40"/>
    </inertial>
  </link>
  <joint name="LF_HFE" type="revolute">
    <parent link="trunk"/><child link="LF_THIGH"/>
    <origin xyz="0.25 0.15 0.0"/><axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="60" velocity="15"/>
  </joint>
  <link name="LF_THIGH"><inertial><origin xyz="0 0 -0.1"/><mass value="0.8"/><inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.002"/></inertial></link>
  <joint name="LF_KFE" type="revolute">
    <parent link="LF_THIGH"/><child link="LF_SHANK"/>
    <origin xyz="0 0 -0.22"/><axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5" effort="60" velocity="15"/>
  </joint>
  <link name="LF_SHANK"><inertial><origin xyz="0 0 -0.1"/><mass value="0.4"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.003" iyz="0" izz="0.001"/></inertial></link>
  <joint name="LF_FOOT_J" type="fixed"><parent link="LF_SHANK"/><child link="LF_FOOT"/><origin xyz="0 0 -0.22"/></joint>
  <link name="LF_FOOT"/>

  <joint name="RF_HFE" type="revolute">
    <parent link="trunk"/><child link="RF_THIGH"/>
    <origin xyz="0.25 -0.15 0.0"/><axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="60" velocity="15"/>
  </joint>
  <link name="RF_THIGH"><inertial><origin xyz="0 0 -0.1"/><mass value="0.8"/><inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.002"/></inertial></link>
  <joint name="RF_KFE" type="revolute">
    <parent link="RF_THIGH"/><child link="RF_SHANK"/>
    <origin xyz="0 0 -0.22"/><axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5" effort="60" velocity="15"/>
  </joint>
  <link name="RF_SHANK"><inertial><origin xyz="0 0 -0.1"/><mass value="0.4"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.003" iyz="0" izz="0.001"/></inertial></link>
  <joint name="RF_FOOT_J" type="fixed"><parent link="RF_SHANK"/><child link="RF_FOOT"/><origin xyz="0 0 -0.22"/></joint>
  <link name="RF_FOOT"/>

  <joint name="LH_HFE" type="revolute">
    <parent link="trunk"/><child link="LH_THIGH"/>
    <origin xyz="-0.25 0.15 0.0"/><axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="60" velocity="15"/>
  </joint>
  <link name="LH_THIGH"><inertial><origin xyz="0 0 -0.1"/><mass value="0.8"/><inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.002"/></inertial></link>
  <joint name="LH_KFE" type="revolute">
    <parent link="LH_THIGH"/><child link="LH_SHANK"/>
    <origin xyz="0 0 -0.22"/><axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5" effort="60" velocity="15"/>
  </joint>
  <link name="LH_SHANK"><inertial><origin xyz="0 0 -0.1"/><mass value="0.4"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.003" iyz="0" izz="0.001"/></inertial></link>
  <joint name="LH_FOOT_J" type="fixed"><parent link="LH_SHANK"/><child link="LH_FOOT"/><origin xyz="0 0 -0.22"/></joint>
  <link name="LH_FOOT"/>

  <joint name="RH_HFE" type="revolute">
    <parent link="trunk"/><child link="RH_THIGH"/>
    <origin xyz="-0.25 -0.15 0.0"/><axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="60" velocity="15"/>
  </joint>
  <link name="RH_THIGH"><inertial><origin xyz="0 0 -0.1"/><mass value="0.8"/><inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.002"/></inertial></link>
  <joint name="RH_KFE" type="revolute">
    <parent link="RH_THIGH"/><child link="RH_SHANK"/>
    <origin xyz="0 0 -0.22"/><axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5" effort="60" velocity="15"/>
  </joint>
  <link name="RH_SHANK"><inertial><origin xyz="0 0 -0.1"/><mass value="0.4"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.003" iyz="0" izz="0.001"/></inertial></link>
  <joint name="RH_FOOT_J" type="fixed"><parent link="RH_SHANK"/><child link="RH_FOOT"/><origin xyz="0 0 -0.22"/></joint>
  <link name="RH_FOOT"/>
</robot>
)XML";

void CheckLinearizeMatchesCentralFD(const PinocchioDynamics& pin,
                                    const Vector& x, const Vector& u,
                                    double tol) {
  const int nx = pin.nx();
  const int nu = pin.nu();
  Matrix A(nx, nx), B(nx, nu);
  pin.Linearize(0.0, x, u, MatrixRef(A), MatrixRef(B));

  constexpr double kEps = 1e-6;
  Vector xp(nx), xm(nx), fp(nx), fm(nx);
  double max_a_err = 0.0;
  double max_a_mag = 1.0;
  for (int j = 0; j < nx; ++j) {
    xp = x;
    xm = x;
    xp(j) += kEps;
    xm(j) -= kEps;
    pin.Evaluate(0.0, xp, u, VectorRef(fp));
    pin.Evaluate(0.0, xm, u, VectorRef(fm));
    const Vector fd = (fp - fm) / (2.0 * kEps);
    max_a_err = std::max(max_a_err, (A.col(j) - fd).cwiseAbs().maxCoeff());
    max_a_mag = std::max(max_a_mag, fd.cwiseAbs().maxCoeff());
  }
  EXPECT_LT(max_a_err, std::max(tol, 1e-6 * max_a_mag))
      << "Analytical A mismatch vs central FD";

  Vector up(nu), um(nu);
  double max_b_err = 0.0;
  for (int j = 0; j < nu; ++j) {
    up = u;
    um = u;
    up(j) += kEps;
    um(j) -= kEps;
    pin.Evaluate(0.0, x, up, VectorRef(fp));
    pin.Evaluate(0.0, x, um, VectorRef(fm));
    const Vector fd = (fp - fm) / (2.0 * kEps);
    max_b_err = std::max(max_b_err, (B.col(j) - fd).cwiseAbs().maxCoeff());
  }
  EXPECT_LT(max_b_err, tol) << "Analytical B mismatch vs central FD";
}

TEST(PinocchioDynamicsTest, FixedBaseAbaDerivativesAndTaskSpaceControl) {
  PinocchioDynamics pin = PinocchioDynamics::FromUrdfString(kArm2Urdf, false);
  pin.set_joint_damping(0.25);
  EXPECT_EQ(pin.nq(), 2);
  EXPECT_EQ(pin.nv(), 2);
  EXPECT_EQ(pin.nx(), 4);
  EXPECT_EQ(pin.nu(), 2);
  EXPECT_FALSE(pin.is_floating_base());
  EXPECT_NEAR(pin.EffortLimits()(0), 40.0, 1e-12);
  EXPECT_NEAR(pin.EffortLimits()(1), 25.0, 1e-12);

  Vector x(4), u(2);
  x << 0.45, -0.7, 0.35, -0.4;
  u << 3.5, -1.2;
  CheckLinearizeMatchesCentralFD(pin, x, u, 1e-6);

  // Verify TaskSpacePoseCost analytical gradient against central FD.
  Vector p_ref(3);
  p_ref << 0.65, 0.0, 1.05;
  Eigen::AngleAxisd aa(0.5, Eigen::Vector3d::UnitY());
  const CostTerm ee_cost = pin.CreateTaskSpacePoseCost(
      "ee", Matrix::Identity(3, 3) * 20.0, Matrix::Identity(3, 3) * 4.0, p_ref,
      aa.toRotationMatrix(), Matrix::Identity(3, 3) * 80.0,
      Matrix::Identity(3, 3) * 10.0);

  Matrix Q(4, 4), R(2, 2), P(2, 4);
  Vector q(4), r(2);
  ee_cost.QuadraticizeStage(0.0, x, u, MatrixRef(Q), MatrixRef(R), MatrixRef(P),
                            VectorRef(q), VectorRef(r));
  for (int i = 0; i < 4; ++i) {
    Vector xp = x, xm = x;
    xp(i) += 1e-6;
    xm(i) -= 1e-6;
    const double fd = (ee_cost.EvaluateStage(0.0, xp, u) -
                       ee_cost.EvaluateStage(0.0, xm, u)) /
                      2e-6;
    EXPECT_NEAR(q(i), fd, 1e-5);
  }

  // Solve task-space reaching with GNMS using analytical RK4 sensitivities.
  const double dt = 0.02;
  const DiscreteDynamics dyn = pin.AsDiscreteDynamics(dt, 1);
  CostModel cost = CostModel::Composite(4, 2);
  cost.AddStageTerm(ee_cost);
  cost.AddTerminalTerm(ee_cost);
  const CostTerm reg = CostTerm::Quadratic(
      Matrix::Identity(4, 4) * 1e-2, Matrix::Identity(2, 2) * 1e-3, Vector(),
      Vector(), Matrix(), Matrix::Identity(4, 4) * 0.1);
  cost.AddStageTerm(reg);
  cost.AddTerminalTerm(reg);

  Vector x0 = Vector::Zero(4);
  x0.head(2) << -0.2, 0.4;
  GNMS gnms(dyn, cost, 40, dt, GNMS::Options::Offline());
  StateFeedbackPolicy pol(4, 2, 40);
  const auto res = gnms.Solve(x0, pol);
  EXPECT_TRUE(res.converged);
  EXPECT_LT(res.final_defect_l1, 1e-6);

  Vector p_end(3);
  Matrix R_end(3, 3);
  pin.FramePose(gnms.x_trajectory().back().head(2), pin.FrameId("ee"),
                VectorRef(p_end), MatrixRef(R_end));
  EXPECT_LT((p_end - p_ref).norm(), 0.08);
  EXPECT_LT((R_end - aa.toRotationMatrix()).norm(), 0.15);
}

TEST(PinocchioDynamicsTest, FloatingBaseContactDerivativesMatchCentralFD) {
  ContactParams cp;
  cp.terrain = TerrainKind::kCanyon;
  cp.canyon_x0 = 0.20;
  cp.canyon_x1 = 0.80;
  cp.canyon_depth = 0.6;
  cp.canyon_edge_k = 15.0;
  cp.k = 3000.0;
  cp.d_xy = 250.0;
  cp.d_z = 100.0;
  cp.alpha = 30.0;
  cp.alpha_n = 30.0;

  std::vector<std::string> feet = {"LF_FOOT", "RF_FOOT", "LH_FOOT", "RH_FOOT"};
  PinocchioDynamics pin =
      PinocchioDynamics::FromUrdfString(kQuadrupedUrdf, true, cp, feet);
  pin.set_joint_damping(0.2);

  cp.MatchEquilibriumHeight(pin.total_mass(), 4, 0.0);
  pin.set_contact_params(cp);

  EXPECT_EQ(pin.nq(), 15);
  EXPECT_EQ(pin.nv(), 14);
  EXPECT_EQ(pin.nx(), 29);
  EXPECT_EQ(pin.nu(), 8);
  EXPECT_TRUE(pin.is_floating_base());

  // Check arbitrary tilted + rotating state with non-unit raw quaternion
  // right over the canyon edge so terrain slope + contact + rotation + ABA
  // derivatives are all simultaneously active.
  Vector x = pin.NeutralState();
  x.segment<3>(0) << 0.22, -0.05, 0.34;
  Eigen::Quaterniond q(
      Eigen::AngleAxisd(0.35, Eigen::Vector3d(0.4, -0.7, 0.5).normalized()));
  // Intentionally scale raw quaternion to test norm chain rule!
  x.segment<4>(3) << q.x() * 1.07, q.y() * 1.07, q.z() * 1.07, q.w() * 1.07;
  for (int i = 0; i < 4; ++i) {
    x(7 + 2 * i) = 0.55;
    x(7 + 2 * i + 1) = -1.1;
  }
  // Base + joint velocities
  x.segment<6>(15) << 0.6, -0.2, 0.15, -0.3, 0.45, -0.25;
  x.tail(8) << 0.2, -0.3, 0.1, -0.15, 0.25, -0.2, -0.1, 0.3;

  Vector u(8);
  u << 3.0, -5.0, 2.5, -4.5, -1.5, 4.0, 2.0, -3.5;

  {
    PinocchioDynamics pin_nocontact =
        PinocchioDynamics::FromUrdfString(kQuadrupedUrdf, true);
    pin_nocontact.set_joint_damping(0.2);
    CheckLinearizeMatchesCentralFD(pin_nocontact, x, u, 1e-6);
  }
  {
    ContactParams cp_flat;
    cp_flat.terrain = TerrainKind::kFlat;
    cp_flat.MatchEquilibriumHeight(pin.total_mass(), 4, 0.0);
    PinocchioDynamics pflat =
        PinocchioDynamics::FromUrdfString(kQuadrupedUrdf, true, cp_flat, feet);
    Vector x0 = pflat.NeutralState();
    x0(2) = 0.34;
    for (int i = 0; i < 4; ++i) {
      x0(7 + 2 * i) = 0.55;
      x0(7 + 2 * i + 1) = -1.1;
    }
    CheckLinearizeMatchesCentralFD(pflat, x0, Vector::Zero(8), 2e-5);
  }
  {
    ContactParams cp_flat;
    cp_flat.terrain = TerrainKind::kFlat;
    cp_flat.MatchEquilibriumHeight(pin.total_mass(), 4, 0.0);
    PinocchioDynamics pflat =
        PinocchioDynamics::FromUrdfString(kQuadrupedUrdf, true, cp_flat, feet);
    Vector x0 = x;
    x0.tail(14).setZero();
    CheckLinearizeMatchesCentralFD(pflat, x0, u, 2e-5);
  }
  CheckLinearizeMatchesCentralFD(pin, x, u, 2e-5);

  // Also check GravityTorque and CreateGravityCompCost on floating-base robot!
  Vector g_q = pin.GravityTorque(x.head(pin.nq()));
  ASSERT_EQ(g_q.size(), pin.nu());
  Matrix R_grav = Matrix::Identity(pin.nu(), pin.nu()) * 0.5;
  CostTerm grav_cost = pin.CreateGravityCompCost(R_grav, true);
  Matrix Q_g(pin.nx(), pin.nx()), R_g(pin.nu(), pin.nu()),
      P_g(pin.nu(), pin.nx());
  Vector q_g(pin.nx()), r_g(pin.nu());
  grav_cost.QuadraticizeStage(0.0, x, u, MatrixRef(Q_g), MatrixRef(R_g),
                              MatrixRef(P_g), VectorRef(q_g), VectorRef(r_g));
  const double v_g0 = grav_cost.EvaluateStage(0.0, x, g_q);
  EXPECT_NEAR(v_g0, 0.0, 1e-12);
  constexpr double kGravEps = 1e-6;
  for (int j = 0; j < pin.nq(); ++j) {
    Vector xp = x, xm = x;
    xp(j) += kGravEps;
    xm(j) -= kGravEps;
    const double grad_fd = (grav_cost.EvaluateStage(0.0, xp, u) -
                            grav_cost.EvaluateStage(0.0, xm, u)) /
                           (2.0 * kGravEps);
    EXPECT_NEAR(q_g(j), grad_fd, 1e-5);
  }
  for (int j = 0; j < pin.nu(); ++j) {
    Vector up = u, um = u;
    up(j) += kGravEps;
    um(j) -= kGravEps;
    const double grad_fd = (grav_cost.EvaluateStage(0.0, x, up) -
                            grav_cost.EvaluateStage(0.0, x, um)) /
                           (2.0 * kGravEps);
    EXPECT_NEAR(r_g(j), grad_fd, 1e-5);
  }

  // Also check StateFramePoseAndJacobian vs central FD for floating base!
  const int fid = pin.FrameId("LF_FOOT");
  Vector p(3);
  Matrix R(3, 3), Jp(3, 29), Jr(3, 29);
  pin.StateFramePoseAndJacobian(x, fid, VectorRef(p), MatrixRef(R),
                                MatrixRef(Jp), MatrixRef(Jr));
  for (int j = 0; j < 15; ++j) {
    Vector xp = x, xm = x;
    xp(j) += 1e-6;
    xm(j) -= 1e-6;
    Vector pp = pin.FramePosition(xp.head(15), fid);
    Vector pm = pin.FramePosition(xm.head(15), fid);
    EXPECT_LT(((pp - pm) / 2e-6 - Jp.col(j)).norm(), 1e-5);
  }
}

TEST(PinocchioDynamicsTest, ZeroRuntimeAllocations) {
  std::vector<std::string> feet = {"LF_FOOT", "RF_FOOT", "LH_FOOT", "RH_FOOT"};
  ContactParams cp;
  PinocchioDynamics pin =
      PinocchioDynamics::FromUrdfString(kQuadrupedUrdf, true, cp, feet);
  DiscreteDynamics disc_rk4 = pin.AsDiscreteDynamics(0.01, 1, false);
  DiscreteDynamics disc_sie = pin.AsDiscreteDynamics(0.01, 1, true);
  CostTerm ts = pin.CreateTaskSpacePoseCost(
      "LF_FOOT", Matrix::Identity(3, 3), Matrix::Identity(3, 3),
      Vector::Zero(3), Matrix::Identity(3, 3));
  CostTerm grav =
      pin.CreateGravityCompCost(Matrix::Identity(pin.nu(), pin.nu()), true);

  Vector x = pin.NeutralState();
  x(2) = 0.36;
  Vector u = Vector::Zero(pin.nu());
  Vector xd(pin.nx()), xn(pin.nx()), qg(pin.nx());
  Matrix A(pin.nx(), pin.nx()), B(pin.nx(), pin.nu());
  Matrix Q(pin.nx(), pin.nx()), R(pin.nu(), pin.nu()), P(pin.nu(), pin.nx());
  Vector rg(pin.nu());

  // Warm calls outside guard (including StateFramePoseAndJacobian #89).
  const int lf_fid = pin.FrameId("LF_FOOT");
  Vector p_frame(3);
  Matrix R_frame(3, 3), Jp_frame(3, pin.nx()), Jr_frame(3, pin.nx());
  pin.StateFramePoseAndJacobian(x, lf_fid, VectorRef(p_frame),
                                MatrixRef(R_frame), MatrixRef(Jp_frame),
                                MatrixRef(Jr_frame));
  pin.Evaluate(0.0, x, u, VectorRef(xd));
  pin.Linearize(0.0, x, u, MatrixRef(A), MatrixRef(B));
  pin.EvaluateAndLinearize(0.0, x, u, VectorRef(xd), MatrixRef(A),
                           MatrixRef(B));
  disc_rk4.Evaluate(0.0, x, u, VectorRef(xn));
  disc_rk4.Linearize(0.0, x, u, MatrixRef(A), MatrixRef(B));
  disc_rk4.EvaluateAndLinearize(0.0, x, u, VectorRef(xn), MatrixRef(A),
                                MatrixRef(B));
  disc_sie.EvaluateAndLinearize(0.0, x, u, VectorRef(xn), MatrixRef(A),
                                MatrixRef(B));
  ts.QuadraticizeStage(0.0, x, u, MatrixRef(Q), MatrixRef(R), MatrixRef(P),
                       VectorRef(qg), VectorRef(rg));
  grav.QuadraticizeStage(0.0, x, u, MatrixRef(Q), MatrixRef(R), MatrixRef(P),
                         VectorRef(qg), VectorRef(rg));

  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 5; ++i) {
      pin.StateFramePoseAndJacobian(x, lf_fid, VectorRef(p_frame),
                                    MatrixRef(R_frame), MatrixRef(Jp_frame),
                                    MatrixRef(Jr_frame));
      pin.Evaluate(0.0, x, u, VectorRef(xd));
      pin.Linearize(0.0, x, u, MatrixRef(A), MatrixRef(B));
      pin.EvaluateAndLinearize(0.0, x, u, VectorRef(xd), MatrixRef(A),
                               MatrixRef(B));
      disc_rk4.Evaluate(0.0, x, u, VectorRef(xn));
      disc_rk4.Linearize(0.0, x, u, MatrixRef(A), MatrixRef(B));
      disc_rk4.EvaluateAndLinearize(0.0, x, u, VectorRef(xn), MatrixRef(A),
                                    MatrixRef(B));
      disc_sie.EvaluateAndLinearize(0.0, x, u, VectorRef(xn), MatrixRef(A),
                                    MatrixRef(B));
      volatile double v = ts.EvaluateStage(0.0, x, u);
      volatile double vg = grav.EvaluateStage(0.0, x, u);
      (void)v;
      (void)vg;
      ts.QuadraticizeStage(0.0, x, u, MatrixRef(Q), MatrixRef(R), MatrixRef(P),
                           VectorRef(qg), VectorRef(rg));
      grav.QuadraticizeStage(0.0, x, u, MatrixRef(Q), MatrixRef(R),
                             MatrixRef(P), VectorRef(qg), VectorRef(rg));
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}

TEST(PinocchioDynamicsTest, MovedFromAndUnconfiguredThrowSafely) {
  PinocchioDynamics uninit;
  Vector empty;
  Matrix empty_m;
  EXPECT_THROW((void)uninit.NeutralState(), std::logic_error);
  EXPECT_THROW((void)uninit.FrameId("LF_FOOT"), std::logic_error);
  EXPECT_THROW(uninit.Evaluate(0.0, empty, empty, empty), std::logic_error);
  EXPECT_THROW(uninit.Linearize(0.0, empty, empty, empty_m, empty_m),
               std::logic_error);
  EXPECT_THROW(
      uninit.EvaluateAndLinearize(0.0, empty, empty, empty, empty_m, empty_m),
      std::logic_error);

  PinocchioDynamics pin =
      PinocchioDynamics::FromUrdfString(kQuadrupedUrdf, true);
  PinocchioDynamics moved(std::move(pin));
  EXPECT_EQ(pin.nx(), 0);
  EXPECT_EQ(pin.nu(), 0);
  EXPECT_FALSE(pin.is_floating_base());
  EXPECT_THROW((void)pin.NeutralConfiguration(), std::logic_error);
  EXPECT_THROW(pin.Evaluate(0.0, empty, empty, empty), std::logic_error);
}

TEST(PinocchioDynamicsTest, EvaluateAndLinearizeMatchesSeparateAndIntegrates) {
  auto check_model = [](const PinocchioDynamics& model, const Vector& x,
                        const Vector& u) {
    Vector xd_sep(model.nx()), xd_fused(model.nx());
    Matrix A_sep(model.nx(), model.nx()), B_sep(model.nx(), model.nu());
    Matrix A_fused(model.nx(), model.nx()), B_fused(model.nx(), model.nu());

    model.Evaluate(0.0, x, u, VectorRef(xd_sep));
    model.Linearize(0.0, x, u, MatrixRef(A_sep), MatrixRef(B_sep));
    model.EvaluateAndLinearize(0.0, x, u, VectorRef(xd_fused),
                               MatrixRef(A_fused), MatrixRef(B_fused));
    const double xd_tol = 1e-12 * std::max(1.0, xd_sep.cwiseAbs().maxCoeff());
    EXPECT_LT((xd_fused - xd_sep).cwiseAbs().maxCoeff(), xd_tol);
    EXPECT_LT((A_fused - A_sep).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((B_fused - B_sep).cwiseAbs().maxCoeff(), 1e-12);

    for (const bool use_sie : {false, true}) {
      DiscreteDynamics disc = model.AsDiscreteDynamics(0.005, 2, use_sie);
      ASSERT_TRUE(disc.has_fused_eval_and_linearize());
      Vector xn_sep(model.nx()), xn_fused(model.nx());
      disc.Evaluate(0.0, x, u, VectorRef(xn_sep));
      disc.Linearize(0.0, x, u, MatrixRef(A_sep), MatrixRef(B_sep));
      disc.EvaluateAndLinearize(0.0, x, u, VectorRef(xn_fused),
                                MatrixRef(A_fused), MatrixRef(B_fused));
      const double xn_tol = 1e-12 * std::max(1.0, xn_sep.cwiseAbs().maxCoeff());
      EXPECT_LT((xn_fused - xn_sep).cwiseAbs().maxCoeff(), xn_tol);
      EXPECT_LT((A_fused - A_sep).cwiseAbs().maxCoeff(), 1e-12);
      EXPECT_LT((B_fused - B_sep).cwiseAbs().maxCoeff(), 1e-12);
    }
  };

  // Fixed-base arm with damping.
  PinocchioDynamics arm = PinocchioDynamics::FromUrdfString(kArm2Urdf, false);
  arm.set_joint_damping(0.25);
  Vector x_arm(arm.nx()), u_arm(arm.nu());
  x_arm << 0.4, -0.7, 0.8, -0.5;
  u_arm << 3.5, -2.1;
  check_model(arm, x_arm, u_arm);

  // Floating-base quadruped in ground contact with non-unit quaternion.
  std::vector<std::string> feet = {"LF_FOOT", "RF_FOOT", "LH_FOOT", "RH_FOOT"};
  ContactParams cp;
  PinocchioDynamics quad =
      PinocchioDynamics::FromUrdfString(kQuadrupedUrdf, true, cp, feet);
  quad.set_joint_damping(0.1);
  Vector x_quad = quad.NeutralState();
  x_quad(2) = 0.42;
  x_quad(3) = 0.12;
  x_quad(4) = -0.05;
  x_quad(5) = 0.08;
  x_quad(6) = 1.04;  // Deliberately unnormalized to exercise Baumgarte term.
  x_quad(quad.nq() + 2) = -0.4;
  x_quad(quad.nq() + 6) = 0.3;
  Vector u_quad = Vector::LinSpaced(quad.nu(), -4.0, 6.0);
  check_model(quad, x_quad, u_quad);
}

}  // namespace
}  // namespace ct
