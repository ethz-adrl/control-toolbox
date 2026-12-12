/**********************************************************************************************************************
This file is part of the Control Toolbox (https://github.com/ethz-adrl/control-toolbox), copyright by ETH Zurich.
Licensed under the BSD-2 license (see LICENSE file in main directory)
**********************************************************************************************************************/

#include <gtest/gtest.h>
#include <ct/optcon/optcon.h>

namespace ct {
namespace optcon {
namespace {

using namespace ct::core;

// Simple discrete-time LTI system model compatible with all 3 filters (EKF, UKF, SSKF)
class DiscreteOscillatorModel final : public SystemModelBase<2, 1>
{
public:
    DiscreteOscillatorModel(double dt, double k = 2.0, double d = 0.4)
    {
        A_ << 1.0, dt, -k * dt, 1.0 - d * dt;
        B_ << 0.0, dt;
        Q_d_ = state_matrix_t::Identity() * 1e-4;
    }

    state_vector_t computeDynamics(const state_vector_t& x,
        const control_vector_t& u,
        const Time_t /*dt*/,
        Time_t /*t*/) override
    {
        return A_ * x + B_ * u;
    }

    state_matrix_t computeDerivativeState(const state_vector_t& /*x*/,
        const control_vector_t& /*u*/,
        const Time_t /*dt*/,
        Time_t /*t*/) override
    {
        return A_;
    }

    state_matrix_t computeDerivativeNoise(const state_vector_t& /*x*/,
        const control_vector_t& /*u*/,
        const Time_t /*dt*/,
        Time_t /*t*/) override
    {
        return Q_d_;
    }

private:
    state_matrix_t A_;
    StateControlMatrix<2, 1> B_;
    state_matrix_t Q_d_;
};

TEST(FilterTest, ExtendedKalmanFilterConvergesOnPartialObservation)
{
    const double dt = 0.02;
    auto sim_plant = std::make_shared<SecondOrderSystem>(2.0, 0.4);
    auto ctrl = std::make_shared<ConstantController<2, 1>>();
    sim_plant->setController(ctrl);

    auto model_plant = std::make_shared<SecondOrderSystem>(2.0, 0.4);
    auto linearizer = std::make_shared<SystemLinearizer<2, 1>>(model_plant);
    auto sens = std::make_shared<SensitivityApproximation<2, 1>>(dt, linearizer);
    auto sys_model = std::make_shared<CTSystemModel<2, 1>>(model_plant, sens, StateMatrix<2>::Identity());

    OutputStateMatrix<1, 2> C;
    C << 1.0, 0.0;  // Observe position only
    auto meas_model = std::make_shared<LTIMeasurementModel<1, 2>>(C, OutputMatrix<1>::Identity());

    StateMatrix<2> Q = StateMatrix<2>::Identity() * 1e-3;
    OutputMatrix<1> R = OutputMatrix<1>::Identity() * 1e-4;
    StateVector<2> x0_est;
    x0_est << 0.0, 0.0;
    StateMatrix<2> P0 = StateMatrix<2>::Identity() * 2.0;

    ExtendedKalmanFilter<2, 1, 1> ekf(sys_model, meas_model, Q, R, x0_est, P0);

    // True plant starts at different state
    StateVector<2> x_true;
    x_true << 1.2, -0.8;
    Integrator<2> sim(sim_plant, IntegrationType::RK4);

    ControlVector<1> u;
    u << 0.5;
    ctrl->setControl(u);

    for (int k = 0; k < 200; ++k)
    {
        const double t = k * dt;
        sim.integrate_n_steps(x_true, t, 1, dt);
        ekf.predict(u, dt, t);
        OutputVector<1> y = C * x_true;
        ekf.update(y, dt, t + dt);
    }

    const StateVector<2>& x_est = ekf.getEstimate();
    EXPECT_NEAR(x_est(0), x_true(0), 1e-2);
    EXPECT_NEAR(x_est(1), x_true(1), 2e-2);
    EXPECT_LT(ekf.getCovarianceMatrix().trace(), P0.trace());
}

TEST(FilterTest, UnscentedKalmanFilterConvergesWithNonSquareOutput)
{
    const double dt = 0.02;
    auto sys_model = std::make_shared<DiscreteOscillatorModel>(dt);
    OutputStateMatrix<1, 2> C;
    C << 1.0, 0.0;  // OUTPUT_DIM = 1 != STATE_DIM = 2
    auto meas_model = std::make_shared<LTIMeasurementModel<1, 2>>(C, OutputMatrix<1>::Identity() * 1e-4);

    StateVector<2> x0_est;
    x0_est << 0.0, 0.0;
    StateMatrix<2> P0 = StateMatrix<2>::Identity() * 1.0;

    UnscentedKalmanFilter<2, 1, 1> ukf(sys_model, meas_model, x0_est, 0.5, 2.0, 0.0, P0);

    StateVector<2> x_true;
    x_true << 1.0, -0.5;
    ControlVector<1> u;
    u << 0.3;

    for (int k = 0; k < 200; ++k)
    {
        const double t = k * dt;
        x_true = sys_model->computeDynamics(x_true, u, dt, t);
        ukf.predict(u, dt, t);
        OutputVector<1> y = C * x_true;
        ukf.update(y, dt, t + dt);
    }

    const StateVector<2>& x_est = ukf.getEstimate();
    EXPECT_NEAR(x_est(0), x_true(0), 1e-2);
    EXPECT_NEAR(x_est(1), x_true(1), 2e-2);
}

TEST(FilterTest, SteadyStateKalmanFilterConverges)
{
    const double dt = 0.02;
    auto sys_model = std::make_shared<DiscreteOscillatorModel>(dt);
    OutputStateMatrix<1, 2> C;
    C << 1.0, 0.0;
    auto meas_model = std::make_shared<LTIMeasurementModel<1, 2>>(C, OutputMatrix<1>::Identity());

    StateMatrix<2> Q = StateMatrix<2>::Identity() * 1e-3;
    OutputMatrix<1> R = OutputMatrix<1>::Identity() * 1e-4;
    StateVector<2> x0_est;
    x0_est << 0.0, 0.0;

    SteadyStateKalmanFilter<2, 1, 1> sskf(sys_model, meas_model, Q, R, x0_est);

    StateVector<2> x_true;
    x_true << 1.2, -0.7;
    ControlVector<1> u;
    u << 0.4;

    for (int k = 0; k < 250; ++k)
    {
        const double t = k * dt;
        x_true = sys_model->computeDynamics(x_true, u, dt, t);
        sskf.predict(u, dt, t);
        OutputVector<1> y = C * x_true;
        sskf.update(y, dt, t + dt);
    }

    const StateVector<2>& x_est = sskf.getEstimate();
    EXPECT_NEAR(x_est(0), x_true(0), 1e-2);
    EXPECT_NEAR(x_est(1), x_true(1), 2e-2);
}

TEST(FilterTest, SettingsConstructorsAndCopyConstructionWork)
{
    const double dt = 0.02;
    auto sys_model = std::make_shared<DiscreteOscillatorModel>(dt);
    OutputStateMatrix<1, 2> C;
    C << 1.0, 0.0;
    auto meas_model = std::make_shared<LTIMeasurementModel<1, 2>>(C, OutputMatrix<1>::Identity());

    ExtendedKalmanFilterSettings<2, double, 1> ekf_settings;
    ekf_settings.Q = StateMatrix<2>::Identity() * 1e-3;
    ekf_settings.R = OutputMatrix<1>::Identity() * 1e-4;
    ekf_settings.P0 = StateMatrix<2>::Identity();
    ekf_settings.x0.setZero();
    ExtendedKalmanFilter<2, 1, 1> ekf(sys_model, meas_model, ekf_settings);
    ExtendedKalmanFilter<2, 1, 1> ekf_copy(ekf);
    EXPECT_TRUE(ekf_copy.getEstimate().isZero());

    SteadyStateKalmanFilterSettings<2, double, 1> sskf_settings;
    sskf_settings.Q = ekf_settings.Q;
    sskf_settings.R = ekf_settings.R;
    SteadyStateKalmanFilter<2, 1, 1> sskf(sys_model, meas_model, sskf_settings);
    SteadyStateKalmanFilter<2, 1, 1> sskf_copy(sskf);
    EXPECT_TRUE(sskf_copy.getEstimate().isZero());

    UnscentedKalmanFilterSettings<2, double> ukf_settings;
    UnscentedKalmanFilter<2, 1, 1> ukf(sys_model, meas_model, ukf_settings);
    EXPECT_TRUE(ukf.getEstimate().isZero());
}

}  // namespace
}  // namespace optcon
}  // namespace ct
