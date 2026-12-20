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

CT_NOINLINE void* operator new(std::size_t size, std::align_val_t align) {
  if (g_forbid_cpp_alloc) {
    ++g_cpp_alloc_count;
  }
  const std::size_t req = size == 0 ? 1 : size;
  const std::size_t a =
      std::max<std::size_t>(static_cast<std::size_t>(align), sizeof(void*));
#if defined(_WIN32)
  void* ptr = _aligned_malloc(req, a);
#else
  void* ptr = nullptr;
  if (posix_memalign(&ptr, a, req) != 0) ptr = nullptr;
#endif
  if (!ptr) {
    throw std::bad_alloc();
  }
  return ptr;
}

void* operator new[](std::size_t size, std::align_val_t align) {
  return ::operator new(size, align);
}

CT_NOINLINE void operator delete(void* ptr) noexcept { std::free(ptr); }
CT_NOINLINE void operator delete(void* ptr, std::size_t) noexcept {
  std::free(ptr);
}
CT_NOINLINE void operator delete(void* ptr, std::align_val_t) noexcept {
#if defined(_WIN32)
  _aligned_free(ptr);
#else
  std::free(ptr);
#endif
}
CT_NOINLINE void operator delete(void* ptr, std::size_t,
                                 std::align_val_t align) noexcept {
  ::operator delete(ptr, align);
}
void operator delete[](void* ptr) noexcept { std::free(ptr); }
void operator delete[](void* ptr, std::size_t) noexcept { std::free(ptr); }
void operator delete[](void* ptr, std::align_val_t align) noexcept {
  ::operator delete(ptr, align);
}
void operator delete[](void* ptr, std::size_t,
                       std::align_val_t align) noexcept {
  ::operator delete(ptr, align);
}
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
  for (std::size_t k = 0; k <= static_cast<std::size_t>(N); ++k) {
    prob.Q[k] = Matrix::Identity(nx, nx);
    prob.q[k].setConstant(0.1);
  }
  for (std::size_t k = 0; k < static_cast<std::size_t>(N); ++k) {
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
  // #94: Explicitly test HPIPM with state bounds so kAuto cannot bypass HPIPM.
  LQOCSolver::Options hpipm_opts;
  hpipm_opts.backend = LQOCSolver::Backend::kHpipm;
  solver.SetOptions(hpipm_opts);
  prob.has_u_bounds = true;
  prob.has_x_bounds = true;
  for (std::size_t k = 0; k < static_cast<std::size_t>(N); ++k) {
    prob.du_lb[k].setConstant(-0.3);
    prob.du_ub[k].setConstant(0.3);
  }
  for (std::size_t k = 1; k <= static_cast<std::size_t>(N); ++k) {
    prob.dx_lb[k].setConstant(-0.5);
    prob.dx_ub[k].setConstant(0.5);
  }
  bool hpipm_ok = true;
  int hpipm_allocs = -1;
  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 3; ++i) {
      hpipm_ok = hpipm_ok && solver.Solve(prob, sol);
    }
    hpipm_allocs = g_cpp_alloc_count;
  }
  EXPECT_TRUE(hpipm_ok);
  EXPECT_GT(solver.last_hpipm_iters(), 0);
  EXPECT_EQ(hpipm_allocs, 0);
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
  for (std::size_t k = 0; k <= static_cast<std::size_t>(N); ++k) {
    prob.Q[k] = Matrix::Identity(nx, nx);
    prob.q[k].setConstant(0.05);
    prob.C[k].setOnes();
    prob.d_lb[k].setConstant(-0.8);
    prob.d_ub[k].setConstant(0.8);
  }
  for (std::size_t k = 0; k < static_cast<std::size_t>(N); ++k) {
    prob.A[k] = Matrix::Identity(nx, nx);
    prob.A[k](0, 1) = 0.05;
    prob.B[k] = Vector::Unit(nx, 1) * 0.05;
    prob.R[k] = Matrix::Identity(nu, nu) * 0.2;
    prob.r[k].setZero();
    prob.du_lb[k].setConstant(-0.5);
    prob.du_ub[k].setConstant(0.5);
    prob.D[k].setOnes();
  }
  for (std::size_t k = 1; k <= static_cast<std::size_t>(N); ++k) {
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

TEST(RealtimeNoMallocTest, Phase1ModelingOde45AndAutoDiffZeroAllocations) {
  DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 2.0, 0.2, 0.02);
  DiscreteDynamics other = DiscreteDynamics::FromSecondOrder(1, 4.0, 0.5, 0.02);
  PhaseSequence seq(0);
  seq.AddSwitch(0.05, 1);
  DiscreteDynamics switched =
      DiscreteDynamics::FromSwitched(2, 1, {lti, other}, seq);

  ContinuousOdeFn spring = [](double, const ConstVectorRef& x,
                              const ConstVectorRef& u, VectorRef dx) {
    dx(0) = x(1);
    dx(1) = -4.0 * x(0) - 0.5 * x(1) + u(0);
  };
  ODE45Integrator ode45(2, 1, spring);
  DiscreteDynamics ode45_disc = ode45.AsDiscreteDynamics(0.05);

  DiscreteDynamics ad_dyn = MakeAutoDiffDiscrete<2, 1>(
      []<typename Scalar>(double, const Scalar* x, const Scalar* u,
                          Scalar* xn) {
        using std::sin;
        xn[0] = x[0] + 0.02 * x[1];
        xn[1] = x[1] + 0.02 * (-9.81 * sin(x[0]) + u[0]);
      });

  Vector x(2), u(1), xn(2);
  x << 0.4, -0.3;
  u << 0.5;
  Matrix A(2, 2), B(2, 1);
  // Note: std::function capturing a stateless lambda is SBO'd cleanly.
  StepObserverFn obs = [](double, const ConstVectorRef& xs) {
    return xs.allFinite();
  };

  {
    RealtimeNoMallocGuard guard;
    lti.Evaluate(0.0, x, u, xn);
    lti.Linearize(0.0, x, u, A, B);
    switched.Evaluate(0.06, x, u, xn);
    switched.Linearize(0.06, x, u, A, B);
    ode45.Integrate(0.0, 0.05, x, u, xn, obs);
    ode45_disc.Evaluate(0.0, x, u, xn);
    ode45_disc.Linearize(0.0, x, u, A, B);
    ad_dyn.Evaluate(0.0, x, u, xn);
    ad_dyn.Linearize(0.0, x, u, A, B);
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}

TEST(RealtimeNoMallocTest,
     Phase2CompositeCostAndDisturbanceObserverZeroMalloc) {
  Matrix Q = Matrix::Identity(2, 2);
  Matrix R = Matrix::Identity(1, 1) * 0.1;
  Vector lb(2), ub(2), wx(2), wu(1);
  lb << -1.0, -2.0;
  ub << 1.0, 2.0;
  wx << 1.0, 0.5;
  wu << 0.1;

  CostModel cost = CostModel::Composite(2, 1);
  cost.AddStageTerm(
      CostTerm::QuadraticTimeVarying(Q, R,
                                     [](double t, VectorRef xr, VectorRef ur) {
                                       xr << std::sin(t), 0.0;
                                       ur << 0.0;
                                     }),
      TimeActivation::RBFGauss({0.2, 0.6}, 0.2));
  cost.AddStageTerm(CostTerm::StateBarrier(lb, ub, 2.0, 0.1, 0.02),
                    TimeActivation::Barrier(0.1, 0.9));
  cost.AddStageTerm(CostTerm::SmoothAbs(wx, wu),
                    TimeActivation::Periodic(0.5, 0.5));
  cost.AddTerminalTerm(CostTerm::Quadratic(Q, R), TimeActivation::Constant());

  DiscreteDynamics dyn = DiscreteDynamics::FromSecondOrder(1, 2.0, 0.2, 0.02);
  ILQR ilqr(dyn, cost, 20, 0.02);

  DisturbanceObserver dob;
  dob.ConfigureLinear(Matrix::Identity(2, 2) * 0.9, Matrix::Ones(2, 1) * 0.1,
                      Matrix::Identity(2, 2), Matrix::Identity(2, 2) * 1e-3,
                      Matrix::Identity(1, 1) * 1e-2,
                      Matrix::Identity(2, 2) * 1e-3, Vector::Zero(2),
                      Vector::Zero(1), Matrix::Identity(3, 3));

  Vector x0(2), u(1), y(2);
  x0 << 0.3, -0.1;
  u << 0.2;
  y << 0.3, -0.1;

  StateFeedbackPolicy policy(2, 1, 20);
  // Warm up at initial state, then perturb x0 so Solve takes real iterations.
  (void)ilqr.Solve(x0, policy);
  x0(0) += 0.25;
  ILQR::Result ilqr_res;
  bool dob_ok = false;
  int allocs = -1;
  {
    RealtimeNoMallocGuard guard;
    ilqr_res = ilqr.Solve(x0, policy);
    dob.Predict(0.0, u);
    dob_ok = dob.TryUpdate(0.02, y);
    allocs = g_cpp_alloc_count;
  }
  EXPECT_TRUE(ilqr_res.converged);
  EXPECT_GT(ilqr_res.iterations, 0);
  EXPECT_TRUE(dob_ok);
  EXPECT_EQ(allocs, 0);
}

TEST(RealtimeNoMallocTest, Phase3GnmsAndConstrainedIlqrZeroMalloc) {
  DiscreteDynamics dyn = DiscreteDynamics::FromSecondOrder(1, 2.0, 0.2, 0.04);
  Matrix Q = Matrix::Identity(2, 2) * 5.0;
  Matrix R = Matrix::Identity(1, 1) * 0.2;
  Matrix Qf = Matrix::Identity(2, 2) * 10.0;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);

  GNMS::Options g_opts;
  g_opts.num_threads = 1;
  g_opts.qp_backend = LQOCSolver::Backend::kRiccati;
  GNMS gnms(dyn, cost, 15, 0.04, g_opts);

  ILQR::Options i_opts;
  i_opts.qp_backend = LQOCSolver::Backend::kRiccati;
  i_opts.al_max_iterations = 4;
  ILQR ilqr(dyn, cost, 15, 0.04, i_opts);
  Vector g_lb(1), g_ub(1);
  g_lb << -2.0;
  g_ub << 2.0;
  ilqr.AddPathConstraint(
      1,
      [](double, const ConstVectorRef& x, const ConstVectorRef& u,
         VectorRef g) { g(0) = u(0) + 0.1 * x(0); },
      g_lb, g_ub,
      [](double, const ConstVectorRef&, const ConstVectorRef&, MatrixRef C,
         MatrixRef D) {
        C(0, 0) = 0.1;
        C(0, 1) = 0.0;
        D(0, 0) = 1.0;
      });

  StateFeedbackPolicy p_gnms(2, 1, 15);
  StateFeedbackPolicy p_ilqr(2, 1, 15);
  Vector x0(2);
  x0 << 0.4, -0.2;

  // Warm up once, reset guess so timed ILQR executes inner iterations, and
  // perturb x0.
  (void)gnms.Solve(x0, p_gnms);
  (void)ilqr.Solve(x0, p_ilqr);
  ilqr.SetConstantInitialGuess(Vector::Zero(1));
  x0(0) = -0.35;
  x0(1) = 0.25;
  GNMS::Result rg;
  ILQR::Result ri;
  int allocs = -1;
  {
    RealtimeNoMallocGuard guard;
    rg = gnms.Solve(x0, p_gnms);
    ri = ilqr.Solve(x0, p_ilqr);
    allocs = g_cpp_alloc_count;
  }
  EXPECT_TRUE(rg.converged);
  EXPECT_TRUE(ri.converged);
  EXPECT_GT(rg.iterations, 0);
  EXPECT_GT(ri.iterations, 0);
  EXPECT_EQ(allocs, 0);
}

TEST(RealtimeNoMallocTest, IlqrParallelAndClosedLoopWarmStartZeroMalloc) {
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = 9.81 * std::sin(x(0)) - 0.05 * x(1) + u(0);
                    });
  const double dt = 0.04;
  DiscreteDynamics inv_pend = rk4.AsDiscreteDynamics(dt, 2);

  Matrix Q = Matrix::Zero(2, 2);
  Q.diagonal() << 12.0, 1.5;
  Matrix R = Matrix::Identity(1, 1) * 0.05;
  Matrix Qf = Matrix::Zero(2, 2);
  Qf.diagonal() << 30.0, 3.0;
  CostModel cost = CostModel::Composite(2, 1);
  cost.AddStageTerm(CostTerm::Quadratic(Q, R, Vector::Zero(2), Vector::Zero(1),
                                        Matrix(), Qf));
  cost.AddTerminalTerm(CostTerm::Quadratic(Q, R, Vector::Zero(2),
                                           Vector::Zero(1), Matrix(), Qf));
  Vector u_lb(1), u_ub(1);
  u_lb << -12.0;
  u_ub << 12.0;
  cost.AddStageTerm(CostTerm::ControlBarrier(u_lb, u_ub, 2.0, 1.0, 0.3));

  ILQR::Options opts1;
  opts1.max_iterations = 8;
  opts1.num_threads = 1;
  opts1.qp_backend = LQOCSolver::Backend::kBoxRiccati;
  ILQR ilqr1(inv_pend, cost, 24, dt, opts1);
  ilqr1.SetInputBounds(u_lb, u_ub);

  ILQR::Options opts4 = opts1;
  opts4.num_threads = 4;
  ILQR ilqr4(inv_pend, cost, 24, dt, opts4);
  ilqr4.SetInputBounds(u_lb, u_ub);
  MPC mpc4(inv_pend, cost, 24, dt, opts4);
  mpc4.solver().SetInputBounds(u_lb, u_ub);

  Vector x0(2), u0(1);
  x0 << 0.15, 0.0;
  StateFeedbackPolicy pol1(2, 1, 24), pol4(2, 1, 24);
  (void)ilqr1.Solve(x0, pol1, 0.0);
  (void)ilqr4.Solve(x0, pol4, 0.0);
  (void)mpc4.Step(0.0, x0, u0);

  Vector x_pert(2);
  x_pert << 0.32, -0.25;
  const Vector u_zero = Vector::Zero(1);
  ILQR::Result r1, r4, rm;
  int allocs = -1;
  {
    RealtimeNoMallocGuard guard;
    ilqr1.ShiftWarmStart(1);
    r1 = ilqr1.Solve(x_pert, pol1, dt);
    ilqr4.ShiftWarmStart(1);
    r4 = ilqr4.Solve(x_pert, pol4, dt);
    rm = mpc4.Step(dt, x_pert, u0);
    ilqr1.SetConstantInitialGuess(u_zero);
    allocs = g_cpp_alloc_count;
  }
  EXPECT_TRUE(r1.converged);
  EXPECT_TRUE(r4.converged);
  EXPECT_TRUE(rm.converged);
  EXPECT_NEAR(r1.final_cost, r4.final_cost, 1e-10);
  EXPECT_EQ(allocs, 0);
}

TEST(RealtimeNoMallocTest, Phase4GnmsFunnelSocTrustBoxAndGnmsMpcZeroMalloc) {
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = -9.81 * std::sin(x(0)) + u(0);
                    });
  const double dt = 0.04;
  DiscreteDynamics pend = rk4.AsDiscreteDynamics(dt, 1);

  Matrix Q = Matrix::Identity(2, 2) * 8.0;
  Matrix R = Matrix::Identity(1, 1) * 0.1;
  Matrix Qf = Matrix::Identity(2, 2) * 16.0;
  CostModel cost = CostModel::Composite(2, 1);
  cost.AddStageTerm(CostTerm::Quadratic(Q, R, Vector::Zero(2), Vector::Zero(1),
                                        Matrix(), Qf));
  cost.AddTerminalTerm(CostTerm::Quadratic(Q, R, Vector::Zero(2),
                                           Vector::Zero(1), Matrix(), Qf));
  Vector u_lb(1), u_ub(1);
  u_lb << -8.0;
  u_ub << 8.0;
  cost.AddStageTerm(CostTerm::ControlBarrier(u_lb, u_ub, 4.0, 0.5, 0.2));

  // 1) GNMS with Funnel + SOC + Riccati RHS reuse
  GNMS::Options g_opts = GNMS::Options::Offline();
  g_opts.max_iterations = 10;
  g_opts.qp_backend = LQOCSolver::Backend::kRiccati;
  GNMS gnms(pend, cost, 15, dt, g_opts);

  // 2) GnmsMPC (Step & RTI Prepare/Feedback) with trust box & HPIPM (or
  // BoxRiccati)
  const bool has_hpipm = LQOCSolver::HasHpipmSupport();
  const auto qp_backend = has_hpipm ? LQOCSolver::Backend::kHpipm
                                    : LQOCSolver::Backend::kBoxRiccati;
  GNMS::Options m_opts = GnmsMPC::DefaultOptions();
  m_opts.dx_trust_radius =
      has_hpipm ? 0.5 : std::numeric_limits<double>::infinity();
  m_opts.qp_backend = qp_backend;
  GnmsMPC mpc_ms(pend, cost, 15, dt, m_opts);
  mpc_ms.solver().SetInputBounds(u_lb, u_ub);

  GNMS::Options rti_opts = GnmsMPC::DefaultOptions();
  rti_opts.dx_trust_radius =
      has_hpipm ? 0.5 : std::numeric_limits<double>::infinity();
  rti_opts.qp_backend = qp_backend;
  GnmsMPC mpc_rti(pend, cost, 15, dt, rti_opts);
  mpc_rti.solver().SetInputBounds(u_lb, u_ub);

  Vector x0(2);
  x0 << 0.6, -0.1;
  Vector u0(1);
  StateFeedbackPolicy pol(2, 1, 15);

  // Warm up workspaces before entering allocation guard, then perturb x0.
  (void)gnms.Solve(x0, pol, 0.0);
  (void)mpc_ms.Step(0.0, x0, u0);
  (void)mpc_rti.Prepare(0.0);
  mpc_rti.Feedback(x0, u0);

  Vector x_pert = x0;
  x_pert(0) = 0.85;
  x_pert(1) = -0.25;
  GNMS::Result r1, r2, r3;
  int allocs = -1;
  {
    RealtimeNoMallocGuard guard;
    r1 = gnms.Solve(x_pert, pol, 0.0);
    r2 = mpc_ms.Step(dt, x_pert, u0);
    r3 = mpc_rti.Prepare(dt);
    mpc_rti.Feedback(x_pert, u0);
    allocs = g_cpp_alloc_count;
  }
  EXPECT_TRUE(r1.converged);
  EXPECT_GT(r1.iterations, 0);
  EXPECT_GT(r2.iterations, 0);
  EXPECT_GT(r3.iterations, 0);
  EXPECT_EQ(allocs, 0);
}

TEST(RealtimeNoMallocTest, Tier1BoxRiccatiAndHpipmWarmStartZeroAllocations) {
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = -9.81 * std::sin(x(0)) + u(0);
                    });
  const double dt = 0.04;
  DiscreteDynamics pend = rk4.AsDiscreteDynamics(dt, 1);

  Matrix Q = Matrix::Identity(2, 2) * 10.0;
  Matrix R = Matrix::Identity(1, 1) * 0.05;
  Matrix Qf = Matrix::Identity(2, 2) * 20.0;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);
  Vector u_lb(1), u_ub(1);
  u_lb << -6.0;
  u_ub << 6.0;

  ILQR::Options i_box_opts;
  i_box_opts.max_iterations = 5;
  i_box_opts.qp_backend = LQOCSolver::Backend::kBoxRiccati;
  ILQR ilqr_box(pend, cost, 15, dt, i_box_opts);
  ilqr_box.SetInputBounds(u_lb, u_ub);

  GNMS::Options g_box_opts = GNMS::Options::Offline();
  g_box_opts.max_iterations = 10;
  g_box_opts.qp_backend = LQOCSolver::Backend::kBoxRiccati;
  GNMS gnms_box(pend, cost, 15, dt, g_box_opts);
  gnms_box.SetInputBounds(u_lb, u_ub);

  ILQR::Options m_box_opts;
  m_box_opts.max_iterations = 5;
  m_box_opts.qp_backend = LQOCSolver::Backend::kBoxRiccati;
  MPC mpc_box(pend, cost, 15, dt, m_box_opts);
  mpc_box.solver().SetInputBounds(u_lb, u_ub);

  Vector x0(2);
  x0 << 0.9, 0.0;
  Vector u0(1);
  StateFeedbackPolicy pi(2, 1, 15), pg(2, 1, 15);

  // Warm up BoxRiccati workspaces, then perturb x0 so Solve takes real steps.
  (void)ilqr_box.Solve(x0, pi, 0.0);
  (void)gnms_box.Solve(x0, pg, 0.0);
  (void)mpc_box.Step(0.0, x0, u0);

  Vector x_pert(2);
  x_pert << -0.5, 0.2;
  ILQR::Result r1, r3;
  GNMS::Result r2;
  int allocs = -1;
  {
    RealtimeNoMallocGuard guard;
    r1 = ilqr_box.Solve(x_pert, pi, 0.0);
    r2 = gnms_box.Solve(x_pert, pg, 0.0);
    ilqr_box.ShiftWarmStart(1);
    gnms_box.ShiftWarmStart(1);
    r3 = mpc_box.Step(dt, x_pert, u0);
    allocs = g_cpp_alloc_count;
  }
  EXPECT_TRUE(r1.converged);
  EXPECT_TRUE(r2.converged);
  EXPECT_GT(r1.iterations, 0);
  EXPECT_GT(r2.iterations, 0);
  EXPECT_GT(r3.iterations, 0);
  EXPECT_EQ(allocs, 0);

  if (LQOCSolver::HasHpipmSupport()) {
    GNMS::Options gm_hpipm_opts = GnmsMPC::DefaultOptions();
    gm_hpipm_opts.qp_backend = LQOCSolver::Backend::kHpipm;
    gm_hpipm_opts.qp_warm_start = true;
    GnmsMPC mpc_hpipm(pend, cost, 15, dt, gm_hpipm_opts);
    const Vector x_lb = Vector::Constant(2, -5.0);
    const Vector x_ub = Vector::Constant(2, 5.0);
    mpc_hpipm.solver().SetInputBounds(u_lb, u_ub);
    mpc_hpipm.solver().SetStateBounds(x_lb, x_ub);
    const Vector u_rst = Vector::Zero(1);
    (void)mpc_hpipm.Step(0.0, x0, u0);
    GNMS::Result r4;
    int hp_allocs = -1;
    {
      RealtimeNoMallocGuard guard;
      r4 = mpc_hpipm.Step(dt, x_pert, u0);
      mpc_hpipm.solver().SetInputBounds(u_lb, u_ub);
      mpc_hpipm.solver().SetStateBounds(x_lb, x_ub);
      mpc_hpipm.Reset();
      mpc_hpipm.Reset(u_rst);
      hp_allocs = g_cpp_alloc_count;
    }
    EXPECT_GT(r4.iterations, 0);
    EXPECT_EQ(hp_allocs, 0);

    // Multi-threaded GNMS uses a pre-allocated WorkerPool with 0 runtime
    // heap allocations.
    GNMS::Options gm_mt_opts = GnmsMPC::DefaultOptions();
    gm_mt_opts.num_threads = 2;
    gm_mt_opts.qp_backend = LQOCSolver::Backend::kHpipm;
    GnmsMPC mpc_mt(pend, cost, 15, dt, gm_mt_opts);
    mpc_mt.solver().SetInputBounds(u_lb, u_ub);
    mpc_mt.solver().SetStateBounds(x_lb, x_ub);
    (void)mpc_mt.Step(0.0, x0, u0);
    GNMS::Result r5;
    GNMS::Result r6;
    int mt_allocs = -1;
    {
      RealtimeNoMallocGuard guard;
      r5 = mpc_mt.Step(dt, x_pert, u0);
      r6 = mpc_mt.Prepare(2.0 * dt);
      mpc_mt.Feedback(x_pert, u0);
      mt_allocs = g_cpp_alloc_count;
    }
    EXPECT_GE(r5.iterations, 0);
    EXPECT_GE(r6.iterations, 0);
    EXPECT_EQ(mt_allocs, 0);
  }
}

TEST(RealtimeNoMallocTest, TaskSpacePoseZeroAlloc) {
  constexpr int kNx = 37;
  constexpr int kNu = 12;
  auto pose_fn = [](const ConstVectorRef& x, VectorRef p, MatrixRef R,
                    MatrixRef J_pos, MatrixRef J_rot) {
    p(0) = x(0);
    p(1) = x(1);
    p(2) = x(2);
    const double c = std::cos(x(3));
    const double s = std::sin(x(3));
    R.setIdentity();
    R(0, 0) = c;
    R(0, 1) = -s;
    R(1, 0) = s;
    R(1, 1) = c;
    J_pos.setZero();
    J_pos(0, 0) = 1.0;
    J_pos(1, 1) = 1.0;
    J_pos(2, 2) = 1.0;
    J_rot.setZero();
    J_rot(2, 3) = 1.0;
  };
  const Matrix W = Matrix::Identity(3, 3) * 10.0;
  Vector p_ref(3);
  p_ref << 1.0, 0.2, 0.4;
  CostModel cost = CostModel::Composite(kNx, kNu);
  const CostTerm ts_term = CostTerm::TaskSpacePose(
      kNx, kNu, pose_fn, W, W, p_ref, Matrix::Identity(3, 3), W, W);
  cost.AddStageTerm(ts_term);
  cost.AddTerminalTerm(ts_term);
  Vector x = Vector::LinSpaced(kNx, -0.4, 0.4);
  Vector u = Vector::Zero(kNu);
  Matrix Q(kNx, kNx), R(kNu, kNu), P(kNu, kNx), Qf(kNx, kNx);
  Vector q(kNx), r(kNu), qf(kNx);

  // Warm call before guard, then strictly assert zero heap allocations.
  (void)cost.EvaluateStage(0, 0.0, x, u);
  cost.QuadraticizeStage(0, 0.0, x, u, MatrixRef(Q), MatrixRef(R), MatrixRef(P),
                         VectorRef(q), VectorRef(r));
  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 10; ++i) {
      const double v = cost.EvaluateStage(i, 0.1 * i, x, u) +
                       cost.EvaluateTerminal(0.1 * i, x);
      volatile double sink = v;
      (void)sink;
      cost.QuadraticizeStage(i, 0.1 * i, x, u, MatrixRef(Q), MatrixRef(R),
                             MatrixRef(P), VectorRef(q), VectorRef(r));
      cost.QuadraticizeTerminal(0.1 * i, x, MatrixRef(Qf), VectorRef(qf));
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
}

TEST(RealtimeNoMallocTest, GeometryAndQuantizationZeroMalloc) {
  QuantizationNoise qn(0.1, 0.0, QuantizationNoise::Method::kRound, 3);
  Vector v(3);
  v << 0.14, -0.27, 0.55;
  const Ellipsoid ell =
      Ellipsoid::FromRadii(Vector::Zero(3), Vector::Constant(3, 0.5));
  const Plane pl = Plane::FromCoefficients(0.0, 0.0, 1.0, 0.25);
  Vector pt(3), grad(3);
  pt << 0.2, 0.1, 0.6;
  double val = 0.0;

  // Warm up once, then strictly assert zero heap allocations.
  qn.ApplyInPlace(v);
  ell.EvaluateAndGradient(pt, &val, VectorRef(grad));
  val += pl.SignedDistance(pt);
  {
    RealtimeNoMallocGuard guard;
    for (int i = 0; i < 10; ++i) {
      qn.ApplyInPlace(v);
      ell.EvaluateAndGradient(pt, &val, VectorRef(grad));
      val += pl.SignedDistance(pt);
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
  qn.Reset();
}

TEST(RealtimeNoMallocTest, HpipmSparseConstraintRebindZeroMalloc) {
#ifdef CT_USE_HPIPM
  constexpr int kNx = 8;
  constexpr int kNu = 2;
  constexpr int kN = 12;
  const double inf = std::numeric_limits<double>::infinity();

  LQOCProblem prob;
  prob.Resize(kNx, kNu, kN);
  for (int k = 0; k < kN; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    prob.Q[uk] = Matrix::Identity(kNx, kNx);
    prob.R[uk] = Matrix::Identity(kNu, kNu) * 0.1;
    prob.q[uk].setConstant(-0.2);
    prob.A[uk] = Matrix::Identity(kNx, kNx);
    prob.B[uk] = Matrix::Zero(kNx, kNu);
    prob.B[uk](0, 0) = 0.1;
    prob.B[uk](1, 1) = 0.1;
    prob.du_lb[uk] << -1.0, -inf;
    prob.du_ub[uk] << 1.0, inf;
  }
  prob.Q[static_cast<std::size_t>(kN)] = Matrix::Identity(kNx, kNx) * 2.0;

  LQOCProblem::Solution sol;
  sol.Resize(kNx, kNu, kN);

  LQOCSolver solver;
  solver.Resize(kNx, kNu, kN);
  LQOCSolver::Options opts = SolverOptions::Mpc().ToLqocOptions();
  opts.freeze_allocations = true;
  solver.SetOptions(opts);

  // Warm call with maximal constraints so pre-allocated buffers are settled.
  prob.has_u_bounds = true;
  prob.has_x_bounds = true;
  for (int k = 1; k <= kN; ++k) {
    prob.dx_lb[static_cast<std::size_t>(k)].setConstant(-1.0);
    prob.dx_ub[static_cast<std::size_t>(k)].setConstant(1.0);
  }
  ASSERT_TRUE(solver.Solve(prob, sol));

  {
    RealtimeNoMallocGuard guard;
    // Cycle between full, sparse, shifted sparse, and unconstrained modes.
    for (int iter = 0; iter < 6; ++iter) {
      const int mode = iter % 3;
      for (int k = 1; k <= kN; ++k) {
        const auto uk = static_cast<std::size_t>(k);
        prob.dx_lb[uk].setConstant(-inf);
        prob.dx_ub[uk].setConstant(inf);
        if (mode == 1) {
          prob.dx_lb[uk](0) = -0.4;
          prob.dx_ub[uk](0) = 0.4;
          prob.dx_lb[uk](5) = -0.4;
          prob.dx_ub[uk](5) = 0.4;
        } else if (mode == 2) {
          prob.dx_lb[uk](2) = -0.4;
          prob.dx_ub[uk](2) = 0.4;
          prob.dx_lb[uk](6) = -0.4;
          prob.dx_ub[uk](6) = 0.4;
        }
      }
      prob.has_x_bounds = (mode != 0);
      ASSERT_TRUE(solver.Solve(prob, sol));
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
#endif
}

TEST(RealtimeNoMallocTest, CachedHpipmSteadyAndRtiZeroMalloc) {
#ifndef CT_USE_HPIPM
  GTEST_SKIP() << "HPIPM support disabled";
#else
  constexpr int kNx = 4;
  constexpr int kNu = 2;
  constexpr int kN = 10;
  constexpr double kDt = 0.03;

  auto step_fn = [&](double, const ConstVectorRef& x, const ConstVectorRef& u,
                     VectorRef x_next) {
    x_next = x;
    x_next(0) += kDt * x(2);
    x_next(1) += kDt * x(3);
    x_next(2) += kDt * (-2.0 * std::sin(x(0)) - 0.1 * x(2) + u(0));
    x_next(3) += kDt * (-2.0 * std::sin(x(1)) - 0.1 * x(3) + u(1));
  };
  auto lin_fn = [&](double, const ConstVectorRef& x, const ConstVectorRef&,
                    MatrixRef A, MatrixRef B) {
    A.setIdentity();
    A(0, 2) = kDt;
    A(1, 3) = kDt;
    A(2, 0) = -2.0 * std::cos(x(0)) * kDt;
    A(2, 2) = 1.0 - 0.1 * kDt;
    A(3, 1) = -2.0 * std::cos(x(1)) * kDt;
    A(3, 3) = 1.0 - 0.1 * kDt;
    B.setZero();
    B(2, 0) = kDt;
    B(3, 1) = kDt;
  };

  DiscreteDynamics dyn(kNx, kNu, step_fn, lin_fn);
  CostModel cost = CostModel::Quadratic(Matrix::Identity(kNx, kNx) * 5.0,
                                        Matrix::Identity(kNu, kNu) * 0.1,
                                        Matrix::Identity(kNx, kNx) * 10.0);

  Vector x0(kNx);
  x0 << 0.4, -0.3, 0.0, 0.0;
  Vector u0(kNu);
  const SolverOptions rti_opts =
      SolverOptions::Mpc().WithQpBackend(LQOCSolver::Backend::kHpipm);

  GnmsMPC gmpc(dyn, cost, kN, kDt, rti_opts);
  gmpc.solver().SetInputBounds(Vector::Constant(kNu, -3.0),
                               Vector::Constant(kNu, 3.0));
  gmpc.solver().SetStateBounds(Vector::Constant(kNx, -1.0),
                               Vector::Constant(kNx, 1.0));
  gmpc.Reset(Vector::Zero(kNu));
  gmpc.Step(0.0, x0, u0);

  MPC impc(dyn, cost, kN, kDt, rti_opts);
  impc.solver().SetInputBounds(Vector::Constant(kNu, -3.0),
                               Vector::Constant(kNu, 3.0));
  impc.solver().SetStateBounds(Vector::Constant(kNx, -1.0),
                               Vector::Constant(kNx, 1.0));
  impc.Reset(Vector::Zero(kNu));
  impc.Step(0.0, x0, u0);

  {
    RealtimeNoMallocGuard guard;
    for (int k = 1; k <= 6; ++k) {
      const double t = static_cast<double>(k) * kDt;
      gmpc.Step(t, x0, u0);
      impc.Step(t, x0, u0);
      gmpc.Feedback(x0, u0);
      gmpc.Prepare(t + 0.5 * kDt);
      impc.Feedback(x0, u0);
      impc.Prepare(t + 0.5 * kDt);
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
#endif
}

TEST(RealtimeNoMallocTest, FusedIntegratorsAndSolversZeroMalloc) {
  constexpr int kNx = 2;
  constexpr int kNu = 1;
  constexpr int kN = 10;
  constexpr double kDt = 0.025;

  auto ode_fn = [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                   VectorRef xdot) {
    xdot(0) = x(1);
    xdot(1) = -3.0 * std::sin(x(0)) - 0.1 * x(1) + u(0);
  };
  auto jac_fn = [](double, const ConstVectorRef& x, const ConstVectorRef&,
                   MatrixRef A, MatrixRef B) {
    A << 0.0, 1.0, -3.0 * std::cos(x(0)), -0.1;
    B << 0.0, 1.0;
  };
  auto fused_fn = [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                     VectorRef xdot, MatrixRef A, MatrixRef B) {
    xdot(0) = x(1);
    xdot(1) = -3.0 * std::sin(x(0)) - 0.1 * x(1) + u(0);
    A << 0.0, 1.0, -3.0 * std::cos(x(0)), -0.1;
    B << 0.0, 1.0;
  };

  RK4Integrator rk4(kNx, kNu, ode_fn, jac_fn, fused_fn);
  SemiImplicitEulerIntegrator sie_t(1, 1, kNu, ode_fn, jac_fn, true, fused_fn);
  SemiImplicitEulerIntegrator sie_f(1, 1, kNu, ode_fn, jac_fn, false, fused_fn);
  ImplicitEulerIntegrator ie_a(kNx, kNu, ode_fn, jac_fn, fused_fn);
  ImplicitEulerIntegrator ie_fd(kNx, kNu, ode_fn);
  ODE45Integrator ode45(kNx, kNu, ode_fn, jac_fn, fused_fn);

  DiscreteDynamics dyn_rk4 = rk4.AsDiscreteDynamics(kDt, 1);
  DiscreteDynamics dyn_sie = sie_t.AsDiscreteDynamics(kDt, 1);
  CostModel cost = CostModel::Quadratic(Matrix::Identity(kNx, kNx) * 5.0,
                                        Matrix::Identity(kNu, kNu) * 0.1,
                                        Matrix::Identity(kNx, kNx) * 10.0);

  Vector x0(kNx), u0(kNu), xn(kNx);
  x0 << 0.4, -0.2;
  u0 << 0.5;
  Matrix A(kNx, kNx), B(kNx, kNu);

  const SolverOptions rti_opts = SolverOptions::Mpc();
  GnmsMPC gmpc(dyn_rk4, cost, kN, kDt, rti_opts);
  gmpc.Reset(Vector::Zero(kNu));
  gmpc.Step(0.0, x0, VectorRef(u0));

  MPC impc(dyn_sie, cost, kN, kDt, rti_opts);
  impc.Reset(Vector::Zero(kNu));
  impc.Step(0.0, x0, VectorRef(u0));

  // Warm calls outside guard.
  rk4.StepAndLinearize(0.0, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                       MatrixRef(B), 2);
  sie_t.StepAndLinearize(0.0, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                         MatrixRef(B), 2);
  sie_f.StepAndLinearize(0.0, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                         MatrixRef(B), 2);
  ie_a.StepAndLinearize(0.0, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                        MatrixRef(B), 2);
  ie_fd.StepAndLinearize(0.0, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                         MatrixRef(B), 2);
  ode45.LinearizeStep(0.0, kDt, x0, u0, MatrixRef(A), MatrixRef(B));
  ode45.StepAndLinearize(0.0, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                         MatrixRef(B));

  auto check_zero_alloc = [&](const char* label, auto&& fn) {
    SCOPED_TRACE(label);
    RealtimeNoMallocGuard guard;
    fn();
    EXPECT_EQ(g_cpp_alloc_count, 0) << label;
  };
  for (int k = 1; k <= 4; ++k) {
    const double t = static_cast<double>(k) * kDt;
    check_zero_alloc("rk4", [&]() {
      rk4.StepAndLinearize(t, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                           MatrixRef(B), 2);
    });
    check_zero_alloc("sie_t", [&]() {
      sie_t.StepAndLinearize(t, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                             MatrixRef(B), 2);
    });
    check_zero_alloc("sie_f", [&]() {
      sie_f.StepAndLinearize(t, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                             MatrixRef(B), 2);
    });
    check_zero_alloc("ie_a", [&]() {
      ie_a.StepAndLinearize(t, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                            MatrixRef(B), 2);
    });
    check_zero_alloc("ie_fd", [&]() {
      ie_fd.StepAndLinearize(t, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                             MatrixRef(B), 2);
    });
    check_zero_alloc("ode45_lin", [&]() {
      ode45.LinearizeStep(t, kDt, x0, u0, MatrixRef(A), MatrixRef(B));
    });
    check_zero_alloc("ode45_fused", [&]() {
      ode45.StepAndLinearize(t, kDt, x0, u0, VectorRef(xn), MatrixRef(A),
                             MatrixRef(B));
    });
    check_zero_alloc("gmpc", [&]() { gmpc.Step(t, x0, VectorRef(u0)); });
    check_zero_alloc("impc", [&]() { impc.Step(t, x0, VectorRef(u0)); });
  }
}

TEST(RealtimeNoMallocTest, HpipmSelectiveGainsZeroMalloc) {
#ifndef CT_USE_HPIPM
  GTEST_SKIP() << "HPIPM support disabled";
#else
  constexpr int kNx = 4;
  constexpr int kNu = 2;
  constexpr int kN = 12;
  LQOCSolver solver;
  solver.Resize(kNx, kNu, kN, 0);
  LQOCSolver::Options opts;
  opts.backend = LQOCSolver::Backend::kHpipm;
  opts.soft_x_bounds = true;
  opts.fixed_budget = true;
  opts.max_iterations = 20;
  opts.extract_full_riccati_gains = false;
  opts.compute_solution_cost = false;
  solver.SetOptions(opts);

  LQOCProblem prob;
  prob.Resize(kNx, kNu, kN, 0);
  for (std::size_t k = 0; k < static_cast<std::size_t>(kN); ++k) {
    prob.Q[k] = Matrix::Identity(kNx, kNx);
    prob.R[k] = Matrix::Identity(kNu, kNu) * 0.1;
    prob.A[k] = Matrix::Identity(kNx, kNx);
    prob.A[k](0, 2) = 0.025;
    prob.A[k](1, 3) = 0.025;
    prob.B[k] = Matrix::Zero(kNx, kNu);
    prob.B[k](2, 0) = 0.025;
    prob.B[k](3, 1) = 0.025;
    prob.q[k] << 0.2, -0.2, 0.0, 0.0;
    prob.du_lb[k].setConstant(-1.0);
    prob.du_ub[k].setConstant(1.0);
    prob.dx_lb[k + 1].setConstant(-0.5);
    prob.dx_ub[k + 1].setConstant(0.5);
  }
  prob.Q[static_cast<std::size_t>(kN)] = Matrix::Identity(kNx, kNx) * 2.0;
  prob.has_u_bounds = true;
  prob.has_x_bounds = true;

  LQOCProblem::Solution sol;
  sol.Resize(kNx, kNu, kN);
  ASSERT_TRUE(solver.Solve(prob, sol));
  {
    RealtimeNoMallocGuard guard;
    for (int step = 0; step < 5; ++step) {
      prob.b[0] << 0.01 * (step + 1), -0.01 * (step + 1), 0.0, 0.0;
      solver.ShiftWarmStart(1);
      ASSERT_TRUE(solver.Solve(prob, sol));
    }
    EXPECT_EQ(g_cpp_alloc_count, 0);
  }
#endif
}

}  // namespace
}  // namespace ct
