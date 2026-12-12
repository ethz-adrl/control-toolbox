/**********************************************************************************************************************
This file is part of the Control Toolbox (https://github.com/ethz-adrl/control-toolbox), copyright by ETH Zurich.
Licensed under the BSD-2 license (see LICENSE file in main directory)
**********************************************************************************************************************/

#include <gtest/gtest.h>
#include <ct/core/core.h>

namespace ct {
namespace core {
namespace {

TEST(ControlTest, ConstantControllerBasic)
{
    ControlVector<2> u_init;
    u_init << 1.5, -2.25;
    ConstantController<3, 2> ctrl(u_init);

    StateVector<3> x = StateVector<3>::Ones();
    ControlVector<2> u_out;
    ctrl.computeControl(x, 0.5, u_out);
    EXPECT_TRUE(u_out.isApprox(u_init, 1e-12));

    ControlVector<2> u_new;
    u_new << -0.5, 4.0;
    ctrl.setControl(u_new);
    ctrl.computeControl(x, 1.0, u_out);
    EXPECT_TRUE(u_out.isApprox(u_new, 1e-12));

    std::unique_ptr<ConstantController<3, 2>> cloned(ctrl.clone());
    cloned->computeControl(x, 2.0, u_out);
    EXPECT_TRUE(u_out.isApprox(u_new, 1e-12));
}

TEST(ControlTest, PIDControllerTermsAndSaturation)
{
    PIDController<double>::parameters_t params(2.0, 4.0, 0.5, 0.1, 0.5, 3.0, -3.0);
    PIDController<double>::setpoint_t sp(1.0, 0.0);
    PIDController<double> pid(params, sp);
    pid.setInitialState(0.0);

    // Explicit derivative: error = 1.0 - 0.0 = 1.0
    // P = 2.0, I = 4.0 * 1.0 * 0.1 = 0.4, D = 0.5 * (0.0 - 0.0) = 0.0 => u = 2.4
    double u = pid.computeControl(0.0, 0.0, 0.0);
    EXPECT_NEAR(u, 2.4, 1e-12);

    // Anti-windup: after another step with error = 1.0, I would be 0.8 but clamps to Imax = 0.5.
    // P + I + D = 2.0 + 0.5 + 2.0 = 4.5, which saturates to uMax = 3.0.
    u = pid.computeControl(0.0, -4.0, 0.1);
    EXPECT_NEAR(u, 3.0, 1e-12);

    // Lower saturation check with finite-difference derivative:
    // After reset and initial state 2.0, state jumps to 3.0 -> error = -2.0, d_state/dt = (3-2)/0.1 = 10.
    pid.reset();
    pid.setInitialState(2.0);
    u = pid.computeControl(3.0, 0.2);
    EXPECT_NEAR(u, -3.0, 1e-12);
}

TEST(ControlTest, PIDControllerStabilizesOscillator)
{
    auto osc = std::make_shared<SecondOrderSystem>(1.0, 0.2);
    PIDController<double>::parameters_t params(5.0, 1.0, 2.0, 0.01, 2.0, 20.0, -20.0);
    PIDController<double>::setpoint_t sp(1.0, 0.0);
    PIDController<double> pid(params, sp);
    pid.setInitialState(0.0);

    // Use a constant controller inside SecondOrderSystem stepped at dt = 0.01
    auto ctrl = std::make_shared<ConstantController<2, 1>>();
    osc->setController(ctrl);
    Integrator<2> integrator(osc, IntegrationType::RK4);

    StateVector<2> x = StateVector<2>::Zero();
    for (int k = 0; k < 2500; ++k)
    {
        double u_scalar = pid.computeControl(x(0), x(1), k * 0.01);
        ControlVector<1> u_vec;
        u_vec << u_scalar;
        ctrl->setControl(u_vec);
        integrator.integrate_n_steps(x, k * 0.01, 1, 0.01);
    }

    EXPECT_NEAR(x(0), 1.0, 1e-2);
    EXPECT_NEAR(x(1), 0.0, 1e-2);
}

TEST(ControlTest, StateFeedbackControllerContinuousAndDiscrete)
{
    const size_t N = 3;
    const double dt = 0.1;

    StateVectorArray<2> x_ref(N + 1);
    ControlVectorArray<1> u_ff(N);
    FeedbackArray<2, 1> K(N);
    tpl::TimeArray<double> t(N + 1);

    for (size_t i = 0; i <= N; ++i)
    {
        t[i] = i * dt;
        x_ref[i] << static_cast<double>(i), 0.0;
    }
    for (size_t i = 0; i < N; ++i)
    {
        u_ff[i] << 1.0;
        K[i] << -2.0, -0.5;
    }

    StateFeedbackController<2, 1> sfc(x_ref, u_ff, K, dt, 0.0, InterpolationType::LIN);

    StateVector<2> x;
    x << 1.5, 0.4;
    ControlVector<1> u;

    // Discrete step n = 1: x_ref[1] = [1, 0], u = 1.0 + [-2, -0.5] * [0.5, 0.4] = 1.0 - 1.0 - 0.2 = -0.2
    sfc.computeControl(x, 1, u);
    EXPECT_NEAR(u(0), -0.2, 1e-12);

    // Continuous time t = 0.1 corresponds to step n = 1
    sfc.computeControl(x, 0.1, u);
    EXPECT_NEAR(u(0), -0.2, 1e-12);

    // Extract control trajectory
    StateTrajectory<2> x_traj(x_ref, dt, 0.0);
    ControlTrajectory<1> u_traj;
    sfc.extractControlTrajectory(x_traj, u_traj);
    ASSERT_EQ(u_traj.size(), N);
    for (size_t i = 0; i < N; ++i)
        EXPECT_NEAR(u_traj[i](0), 1.0, 1e-12);

    // Validation on mismatched update lengths
    ControlVectorArray<1> bad_uff(N + 1);
    EXPECT_THROW(sfc.update(x_ref, bad_uff, K, t), std::runtime_error);
}

TEST(ControlTest, LTIAndDiscreteLTIObservabilityAndControllability)
{
    Eigen::Matrix2d A;
    A << 0.0, 1.0, 0.0, 0.0;
    Eigen::Matrix<double, 2, 1> B;
    B << 0.0, 1.0;
    // Rank-deficient C = [[1, 0], [0, 0]]: observable only when CA is stacked vertically!
    Eigen::Matrix2d C;
    C << 1.0, 0.0, 0.0, 0.0;

    LTISystem<2, 1> lti(A, B, C);
    EXPECT_TRUE(lti.isControllable());
    EXPECT_TRUE(lti.isObservable());

    // Unobservable system when measuring state 1 (x_dot) instead of state 0 (x)
    Eigen::Matrix2d C_unobs;
    C_unobs << 0.0, 1.0, 0.0, 0.0;
    LTISystem<2, 1> lti_unobs(A, B, C_unobs);
    EXPECT_FALSE(lti_unobs.isObservable());

    Eigen::Matrix2d Ad;
    Ad << 1.0, 0.1, 0.0, 1.0;
    Eigen::Matrix<double, 2, 1> Bd;
    Bd << 0.005, 0.1;
    DiscreteLTISystem<2, 1> dlti(Ad, Bd, C);
    EXPECT_TRUE(dlti.isControllable());
    EXPECT_TRUE(dlti.isObservable());

    DiscreteLTISystem<2, 1> dlti_unobs(Ad, Bd, C_unobs);
    EXPECT_FALSE(dlti_unobs.isObservable());
}

}  // namespace
}  // namespace core
}  // namespace ct
