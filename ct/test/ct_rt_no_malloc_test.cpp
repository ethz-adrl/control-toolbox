#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <new>

#include "ct/ct.hpp"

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

DiscreteDynamics MakePendulumDynamics(double dt) {
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef x_dot) {
                      constexpr double g = 9.81;
                      constexpr double l = 1.0;
                      constexpr double b = 0.1;
                      x_dot(0) = x(1);
                      x_dot(1) = -(g / l) * std::sin(x(0)) - b * x(1) + u(0);
                    });
  return rk4.AsDiscreteDynamics(dt, 2);
}

TEST(RealtimeNoMallocTest, PidAndPolicyEvaluate) {
  PID::Parameters params;
  params.kp = 4.0;
  params.ki = 1.0;
  params.kd = 0.5;
  params.u_min = -5.0;
  params.u_max = 5.0;
  PID pid(params);
  pid.SetSetpoint(1.0, 0.0);

  StateFeedbackPolicy policy(3, 2, 5, InterpolationType::kLinear);
  for (int k = 0; k < 5; ++k) {
    policy.SetTimeStep(k, 0.1 * k, Vector::Zero(3), Vector::Zero(2),
                       Matrix::Ones(2, 3));
  }
  Vector x = Vector::Ones(3);
  Vector u = Vector::Zero(2);

  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 10; ++i) {
      volatile double cmd = pid.Compute(0.2 * i, 0.1, 0.01);
      (void)cmd;
      volatile double cmd2 = pid.ComputeFromState(0.25 * i, 0.01);
      (void)cmd2;
      policy.Evaluate(0.15, x, u);
      policy.set_interpolation(InterpolationType::kZeroOrderHold);
      policy.Evaluate(0.15, x, u);
      policy.set_interpolation(InterpolationType::kLinear);
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}

TEST(RealtimeNoMallocTest, DynamicsAndLinearizer) {
  DiscreteDynamics dyn = MakePendulumDynamics(0.02);
  Vector x(2);
  x << 0.4, -0.2;
  Vector u(1);
  u << 0.3;
  Vector x_next = Vector::Zero(2);
  Matrix A = Matrix::Zero(2, 2);
  Matrix B = Matrix::Zero(2, 1);

  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 5; ++i) {
      dyn.Evaluate(0.0, x, u, x_next);
      dyn.Linearize(0.0, x, u, A, B);
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}

TEST(RealtimeNoMallocTest, CareAndDareZeroMalloc) {
  const int nx = 4;
  const int nu = 2;
  Matrix A = Matrix::Identity(nx, nx) * 0.95;
  A(0, 1) = 0.1;
  A(2, 3) = 0.1;
  Matrix B = Matrix::Zero(nx, nu);
  B(1, 0) = 1.0;
  B(3, 1) = 1.0;
  Matrix Q = Matrix::Identity(nx, nx);
  Matrix R = Matrix::Identity(nu, nu) * 0.5;
  Matrix K = Matrix::Zero(nu, nx);
  Matrix P = Matrix::Zero(nx, nx);

  CARE care(nx, nu);
  DARE dare(nx, nu);

  Matrix Ac = Matrix::Zero(nx, nx);
  Ac(0, 1) = 1.0;
  Ac(1, 0) = -1.0;
  Ac(2, 3) = 1.0;
  Ac(3, 2) = -2.0;

  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 3; ++i) {
      EXPECT_TRUE(care.Solve(Ac, B, Q, R, K, P));
      EXPECT_TRUE(dare.Solve(A, B, Q, R, K, P));
      DARE::Options vi_opts;
      vi_opts.method = DARE::Method::kValueIteration;
      EXPECT_TRUE(dare.Solve(A, B, Q, R, K, P, vi_opts));
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}

TEST(RealtimeNoMallocTest, LqocSolverRiccatiAndHpipmZeroMalloc) {
  const int nx = 3;
  const int nu = 1;
  const int N = 8;

  LQOCProblem prob;
  prob.Resize(nx, nu, N);
  for (int k = 0; k <= N; ++k) {
    prob.Q[k] = Matrix::Identity(nx, nx);
    prob.q[k].setConstant(0.1);
  }
  for (int k = 0; k < N; ++k) {
    prob.A[k] = Matrix::Identity(nx, nx);
    prob.A[k](0, 1) = 0.05;
    prob.B[k] = Vector::Unit(nx, 2);
    prob.R[k] = Matrix::Identity(nu, nu) * 0.2;
    prob.r[k].setZero();
  }

  LQOCProblem::Solution sol;
  sol.Resize(nx, nu, N);
  LQOCSolver solver;
  solver.Resize(nx, nu, N, 0);

  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 5; ++i) {
      EXPECT_TRUE(solver.Solve(prob, sol));
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }

#ifdef CT_USE_HPIPM
  prob.has_u_bounds = true;
  for (int k = 0; k < N; ++k) {
    prob.du_lb[k].setConstant(-0.3);
    prob.du_ub[k].setConstant(0.3);
  }
  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 3; ++i) {
      EXPECT_TRUE(solver.Solve(prob, sol));
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
#endif
}

TEST(RealtimeNoMallocTest, IlqrAndMpcZeroMalloc) {
  const int nx = 2;
  const int nu = 1;
  const int N = 15;
  const double dt = 0.05;

  Matrix Q = Matrix::Zero(nx, nx);
  Q.diagonal() << 5.0, 0.5;
  Matrix R = Matrix::Identity(nu, nu) * 0.1;
  Matrix Qf = Q * 10.0;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);

  ILQR::Options opts;
  opts.max_iterations = 8;
  opts.qp_backend = LQOCSolver::Backend::kRiccati;
  ILQR ilqr(MakePendulumDynamics(dt), cost, N, dt, opts);

  StateFeedbackPolicy policy(nx, nu, N);
  Vector x0(2);
  x0 << 0.4, 0.0;

  {
    RealtimeNoMallocGuard guard;
    auto res = ilqr.Solve(x0, policy, 0.0);
    EXPECT_LE(res.final_cost, res.initial_cost);
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }

  MPC mpc(MakePendulumDynamics(dt), cost, N, dt, opts);
  Vector u0 = Vector::Zero(nu);
  {
    RealtimeNoMallocGuard guard;
    for (int step = 0; step < 3; ++step) {
      auto res = mpc.Step(step * dt, x0, u0);
      EXPECT_TRUE(std::isfinite(res.final_cost));
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }

#ifdef CT_USE_HPIPM
  opts.qp_backend = LQOCSolver::Backend::kHpipm;
  ILQR ilqr_box(MakePendulumDynamics(dt), cost, N, dt, opts);
  ilqr_box.SetInputBounds(Vector::Constant(1, -2.0), Vector::Constant(1, 2.0));
  {
    RealtimeNoMallocGuard guard;
    auto res = ilqr_box.Solve(x0, policy, 0.0);
    EXPECT_LE(res.final_cost, res.initial_cost);
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
#endif
}

TEST(RealtimeNoMallocTest, FiltersZeroMalloc) {
  const int nx = 2;
  const int nu = 1;
  const int ny = 1;

  DiscreteDynamics dyn = MakePendulumDynamics(0.02);
  auto meas_fn = [](double, const ConstVectorRef& x, VectorRef y) {
    y(0) = x(0);
  };
  Matrix Q = Matrix::Identity(nx, nx) * 1e-3;
  Matrix R = Matrix::Identity(ny, ny) * 1e-2;
  Matrix P0 = Matrix::Identity(nx, nx) * 0.1;
  Vector x0(2);
  x0 << 0.2, 0.0;
  Vector u = Vector::Zero(nu);
  Vector y(ny);
  y << 0.18;

  ExtendedKalmanFilter ekf(dyn, ny, meas_fn, Q, R, x0, P0);
  UnscentedKalmanFilter ukf(dyn, ny, meas_fn, Q, R, x0, P0);

  Matrix A = Matrix::Identity(nx, nx);
  A(0, 1) = 0.02;
  Matrix B = Vector::Unit(nx, 1) * 0.02;
  Matrix C = Matrix::Zero(ny, nx);
  C(0, 0) = 1.0;
  SteadyStateKalmanFilter sskf(A, B, C, Q, R, x0);

  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 5; ++i) {
      ekf.Predict(i * 0.02, u);
      EXPECT_TRUE(ekf.TryUpdate(i * 0.02, y));
      ukf.Predict(i * 0.02, u);
      EXPECT_TRUE(ukf.TryUpdate(i * 0.02, y));
      sskf.Predict(u);
      sskf.Update(y);
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}

#ifdef CT_USE_HPIPM
TEST(RealtimeNoMallocTest, HpipmStateAndGeneralConstraintsZeroMalloc) {
  const int nx = 2;
  const int nu = 1;
  const int N = 8;
  const int ng = 1;

  LQOCProblem prob;
  prob.Resize(nx, nu, N, ng);
  for (int k = 0; k <= N; ++k) {
    prob.Q[k] = Matrix::Identity(nx, nx);
    prob.q[k].setConstant(0.05);
    prob.C[k].setOnes();
    prob.d_lb[k].setConstant(-0.8);
    prob.d_ub[k].setConstant(0.8);
  }
  for (int k = 0; k < N; ++k) {
    prob.A[k] = Matrix::Identity(nx, nx);
    prob.A[k](0, 1) = 0.05;
    prob.B[k] = Vector::Unit(nx, 1) * 0.05;
    prob.R[k] = Matrix::Identity(nu, nu) * 0.2;
    prob.r[k].setZero();
    prob.du_lb[k].setConstant(-0.5);
    prob.du_ub[k].setConstant(0.5);
    prob.D[k].setOnes();
  }
  for (int k = 1; k <= N; ++k) {
    prob.dx_lb[k].setConstant(-1.0);
    prob.dx_ub[k].setConstant(1.0);
  }
  prob.has_u_bounds = true;
  prob.has_x_bounds = true;
  prob.has_general_constraints = true;

  LQOCProblem::Solution sol;
  sol.Resize(nx, nu, N);
  LQOCSolver solver;
  LQOCSolver::Options opts;
  opts.backend = LQOCSolver::Backend::kHpipm;
  opts.freeze_allocations = true;
  solver.SetOptions(opts);
  solver.Resize(nx, nu, N, ng);

  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 4; ++i) {
      EXPECT_TRUE(solver.Solve(prob, sol));
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}
#endif

#ifdef CT_TEST_DYN_PLUGIN_PATH
TEST(RealtimeNoMallocTest, CLibraryDynamicsZeroMalloc) {
  RK4Integrator rk4 =
      RK4Integrator::FromCLibrary(2, 1, CT_TEST_DYN_PLUGIN_PATH, "ct_ode");
  DiscreteDynamics ode_dyn = rk4.AsDiscreteDynamics(0.02, 2);
  DiscreteDynamics lin_dyn = DiscreteDynamics::FromCLibrary(
      2, 1, CT_TEST_DYN_PLUGIN_PATH, "ct_step", "ct_lin");
  RK4Integrator rk4_jac = RK4Integrator::FromCLibrary(
      2, 1, CT_TEST_DYN_PLUGIN_PATH, "ct_ode", "ct_ode_lin");
  DiscreteDynamics var_dyn = rk4_jac.AsDiscreteDynamics(0.02, 2);

  Vector x(2), u(1), xn(2);
  x << 0.2, -0.1;
  u << 0.3;
  Matrix A(2, 2), B(2, 1);

  {
    RealtimeNoMallocGuard guard;
    for (int k = 0; k < 10; ++k) {
      ode_dyn.Evaluate(0.0, x, u, xn);
      ode_dyn.LinearizeAt(0.0, x, u, xn, A, B);
      lin_dyn.Evaluate(0.0, x, u, xn);
      lin_dyn.Linearize(0.0, x, u, A, B);
      var_dyn.Evaluate(0.0, x, u, xn);
      var_dyn.Linearize(0.0, x, u, A, B);
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}
#endif

TEST(RealtimeNoMallocTest, SemiImplicitAndImplicitIntegratorsZeroMalloc) {
  auto ode = [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                VectorRef xd) {
    xd(0) = x(1);
    xd(1) = -50.0 * std::sin(x(0)) - 2.0 * x(1) + u(0);
  };
  auto jac = [](double, const ConstVectorRef& x, const ConstVectorRef&,
                MatrixRef Ac, MatrixRef Bc) {
    Ac(0, 0) = 0.0;
    Ac(0, 1) = 1.0;
    Ac(1, 0) = -50.0 * std::cos(x(0));
    Ac(1, 1) = -2.0;
    Bc(0, 0) = 0.0;
    Bc(1, 0) = 1.0;
  };

  SemiImplicitEulerIntegrator sym_fast(1, 1, 1, ode, jac, true);
  SemiImplicitEulerIntegrator sym_gen(1, 1, 1, ode, jac, false);
  ImplicitEulerIntegrator imp_ana(2, 1, ode, jac);
  ImplicitEulerIntegrator imp_fd(2, 1, ode);

  DiscreteDynamics d_sym_fast = sym_fast.AsDiscreteDynamics(0.02, 2);
  DiscreteDynamics d_sym_gen = sym_gen.AsDiscreteDynamics(0.02, 2);
  DiscreteDynamics d_imp_ana = imp_ana.AsDiscreteDynamics(0.02, 2);
  DiscreteDynamics d_imp_fd = imp_fd.AsDiscreteDynamics(0.02, 2);

  Vector x(2), u(1), xn(2);
  x << 0.4, -0.2;
  u << 0.3;
  Matrix A(2, 2), B(2, 1);

  {
    RealtimeNoMallocGuard guard;
    for (int k = 0; k < 10; ++k) {
      d_sym_fast.Evaluate(0.0, x, u, xn);
      d_sym_fast.Linearize(0.0, x, u, A, B);
      d_sym_gen.Evaluate(0.0, x, u, xn);
      d_sym_gen.Linearize(0.0, x, u, A, B);
      d_imp_ana.Evaluate(0.0, x, u, xn);
      d_imp_ana.Linearize(0.0, x, u, A, B);
      d_imp_fd.Evaluate(0.0, x, u, xn);
      d_imp_fd.Linearize(0.0, x, u, A, B);
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}

}  // namespace
}  // namespace ct
