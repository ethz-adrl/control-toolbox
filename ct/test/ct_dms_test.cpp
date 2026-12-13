#include <gtest/gtest.h>

#include <cmath>

#include "ct/ct.hpp"
#include "ct/dms.hpp"

namespace ct {
namespace {

TEST(SparseDmsTest, ExactSparseHessianLtiAndConstrainedNonlinear) {
  if (!DmsSolver::HasIpoptSupport()) {
    DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 2.0, 0.2, 0.05);
    CostModel cost = CostModel::Quadratic(
        Matrix::Identity(2, 2), Matrix::Identity(1, 1), Matrix::Identity(2, 2));
    DmsSolver dms(lti, cost, 10, 0.05);
    StateFeedbackPolicy pol(2, 1, 10);
    EXPECT_THROW(dms.Solve(Vector::Zero(2), pol), std::runtime_error);
    return;
  }

  DiscreteDynamics lti = DiscreteDynamics::FromSecondOrder(1, 2.0, 0.2, 0.05);
  Matrix Q = Matrix::Identity(2, 2) * 10.0;
  Matrix R = Matrix::Identity(1, 1) * 0.1;
  Matrix Qf = Matrix::Identity(2, 2) * 20.0;
  CostModel cost = CostModel::Quadratic(Q, R, Qf);

  Vector x0(2);
  x0 << 1.0, -0.5;
  ILQR ilqr(lti, cost, 25, 0.05);
  StateFeedbackPolicy ilqr_pol(2, 1, 25);
  const auto ilqr_res = ilqr.Solve(x0, ilqr_pol);
  EXPECT_TRUE(ilqr_res.converged);

  // Sparse DMS with exact stagewise Hessian matches ILQR to machine tolerance
  // on LTI quadratic control (without needing L-BFGS iterations).
  DmsSolver dms(lti, cost, 25, 0.05);
  StateFeedbackPolicy dms_pol(2, 1, 25);
  const auto dms_res = dms.Solve(x0, dms_pol);
  EXPECT_TRUE(dms_res.converged);
  EXPECT_LE(dms_res.iterations, 3);
  EXPECT_LE(dms_res.max_defect_norm, 1e-10);
  EXPECT_NEAR(dms_res.final_cost, ilqr_res.final_cost, 1e-8);

  // Nonlinear pendulum with box + path + terminal equality constraints.
  RK4Integrator rk4(2, 1,
                    [](double, const ConstVectorRef& x, const ConstVectorRef& u,
                       VectorRef dx) {
                      dx(0) = x(1);
                      dx(1) = -9.81 * std::sin(x(0)) + u(0);
                    });
  DiscreteDynamics pend = rk4.AsDiscreteDynamics(0.05, 2);

  DmsSolver nlp(pend, cost, 25, 0.05);
  nlp.SetInputBounds(Vector::Constant(1, -5.0), Vector::Constant(1, 5.0));
  Vector goal(2);
  goal << 0.5, 0.0;
  nlp.AddTerminalConstraint(
      2, [](double, const ConstVectorRef& x, VectorRef g) { g = x; }, goal,
      goal);
  Vector glb(1), gub(1);
  glb << -10.0;
  gub << 4.8;
  nlp.AddPathConstraint(
      1,
      [](double, const ConstVectorRef& x, const ConstVectorRef& u,
         VectorRef g) { g(0) = u(0) + 0.1 * x(0) * x(0); },
      glb, gub);

  StateFeedbackPolicy nlp_pol(2, 1, 25);
  const auto nlp_res = nlp.Solve(Vector::Zero(2), nlp_pol);
  EXPECT_TRUE(nlp_res.converged);
  EXPECT_LE(nlp_res.max_defect_norm, 1e-6);
  EXPECT_LT((nlp.x_trajectory().back() - goal).norm(), 1e-5);
  EXPECT_LE(nlp_res.max_constraint_violation, 1e-5);
}

}  // namespace
}  // namespace ct
