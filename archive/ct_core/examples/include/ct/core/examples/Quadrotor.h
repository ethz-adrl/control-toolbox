/**********************************************************************************************************************
This file is part of the Control Toolbox
(https://github.com/ethz-adrl/control-toolbox), copyright by ETH Zurich.
Licensed under the BSD-2 license (see LICENSE file in main directory)
**********************************************************************************************************************/

#pragma once

#include <cassert>
#include <cmath>
#include <cstddef>
#include <memory>

#include <ct/core/core.h>

namespace ct {
namespace core {
namespace examples {
namespace quadrotor {

constexpr std::size_t nStates = 12;
constexpr std::size_t nControls = 4;

using state_vector_t = Eigen::Matrix<double, nStates, 1>;
using control_vector_t = Eigen::Matrix<double, nControls, 1>;
using state_matrix_t = Eigen::Matrix<double, nStates, nStates>;
using control_matrix_t = Eigen::Matrix<double, nControls, nControls>;
using control_gain_matrix_t = Eigen::Matrix<double, nStates, nControls>;

constexpr double pi = 3.14159265358979323846;

// Mass and inertia parameters
constexpr double mQ = 0.546;         // mass of quadcopter [kg]
constexpr double Thxxyy = 2.32e-3;   // inertia around x, y [kg*m^2]
constexpr double Thzz = 3.0e-4;      // inertia around z [kg*m^2]
constexpr double arm_len = 0.175;    // rotor arm length [m]
constexpr double grav_const = 9.81;  // gravitational acceleration [m/s^2]

constexpr double f_hover = mQ * grav_const;

// Rotor thrust and moment bounds
constexpr double kF = 6.17092e-8 * 3600.0 / (2.0 * pi * 2.0 * pi);
constexpr double kM = 1.3167e-9 * 3600.0 / (2.0 * pi * 2.0 * pi);
constexpr double wmax = 7800.0 * 2.0 * pi / 60.0;
constexpr double wmin = 1200.0 * 2.0 * pi / 60.0;
constexpr double Fsat_min = kF * wmin * wmin;
constexpr double Fsat_max = kF * wmax * wmax;

/// Evaluates continuous 12-state quadrotor dynamics:
///   x = [px, py, pz, roll, pitch, yaw, vx, vy, vz, droll, dpitch, dyaw]^T
///   u = [Fz, Mx, My, Mz]^T (hover equilibrium at x = 0, u = [mQ*g, 0, 0, 0]^T)
inline state_vector_t quadrotorOde(const state_vector_t& x,
                                   const control_vector_t& u) {
  assert(x.allFinite());
  assert(u.allFinite());

  const double qph = x(3);
  const double qth = x(4);

  const double dqxQ = x(6);
  const double dqyQ = x(7);
  const double dqzQ = x(8);

  const double dqph = x(9);
  const double dqth = x(10);
  const double dqps = x(11);

  const double Fz = u(0);
  const double Mx = u(1);
  const double My = u(2);
  const double Mz = u(3);

  const double t2 = 1.0 / mQ;
  const double t3 = std::cos(qth);
  const double t4 = std::sin(qth);
  const double t5 = 1.0 / Thxxyy;
  const double t6 = std::cos(x(5));
  const double t7 = std::sin(x(5));
  const double t8 = dqph * dqph;
  const double t9 = qth * 2.0;
  const double t10 = std::sin(t9);
  const double t11 = 1.0 / t3;
  const double t12 = Thzz * Thzz;
  const double t13 = t3 * t3;

  state_vector_t dx = state_vector_t::Zero();
  dx(0) = dqxQ;
  dx(1) = dqyQ;
  dx(2) = dqzQ;
  dx(3) = dqph;
  dx(4) = dqth;
  dx(5) = dqps;
  dx(6) = Fz * t2 * t4;
  dx(7) = -Fz * t2 * t3 * std::sin(qph);
  dx(8) = -grav_const + Fz * t2 * t3 * std::cos(qph);
  dx(9) = -t5 * t11 *
          (-Mx * t6 + My * t7 + Thzz * dqps * dqth -
           Thxxyy * dqph * dqth * t4 * 2.0 + Thzz * dqph * dqth * t4);
  dx(10) = t5 * (Mx * t7 + My * t6 - Thxxyy * t8 * t10 * 0.5 +
                 Thzz * t8 * t10 * 0.5 + Thzz * dqph * dqps * t3);
  dx(11) = (t5 * t11 *
            (Mz * Thxxyy * t3 + dqph * dqth * t12 - dqph * dqth * t12 * t13 +
             dqps * dqth * t4 * t12 - Thxxyy * Thzz * dqph * dqth * 2.0 -
             Mx * Thzz * t4 * t6 + My * Thzz * t4 * t7 +
             Thxxyy * Thzz * dqph * dqth * t13)) /
           Thzz;

  return dx;
}

/// Analytic state Jacobian d(quadrotorOde)/dx.
inline state_matrix_t A_quadrotor(const state_vector_t& x,
                                  const control_vector_t& u) {
  const double qph = x(3);
  const double qth = x(4);
  const double qps = x(5);
  const double dqph = x(9);
  const double dqth = x(10);
  const double dqps = x(11);

  const double Fz = u(0);
  const double Mx = u(1);
  const double My = u(2);

  const double t2 = 1.0 / mQ;
  const double t3 = std::cos(qth);
  const double t4 = std::sin(qph);
  const double t5 = std::cos(qph);
  const double t6 = std::sin(qth);
  const double t7 = 1.0 / Thxxyy;
  const double t8 = std::cos(qps);
  const double t9 = std::sin(qps);
  const double t10 = 1.0 / t3;
  const double t11 = Thxxyy * 2.0;
  const double t12 = Thzz - t11;
  const double t13 = qth * 2.0;
  const double t14 = std::cos(t13);
  const double t15 = My * t9;
  const double t16 = std::sin(t13);
  const double t17 = 1.0 / (t3 * t3);
  const double t18 = qth * 3.0;
  const double t19 = std::sin(t18);
  const double t20 = My * t8;
  const double t21 = Mx * t9;
  const double t22 = t20 + t21;
  const double t23 = t3 * t3;
  const double t24 = t6 * t6;
  const double t25 = Thzz * dqps * t6;

  state_matrix_t A = state_matrix_t::Zero();
  A(0, 6) = 1.0;
  A(1, 7) = 1.0;
  A(2, 8) = 1.0;
  A(3, 9) = 1.0;
  A(4, 10) = 1.0;
  A(5, 11) = 1.0;
  A(6, 4) = Fz * t2 * t3;
  A(7, 3) = -Fz * t2 * t3 * t5;
  A(7, 4) = Fz * t2 * t4 * t6;
  A(8, 3) = -Fz * t2 * t3 * t4;
  A(8, 4) = -Fz * t2 * t5 * t6;
  A(9, 4) = -t6 * t7 * t17 *
                (t15 - Mx * t8 + Thzz * dqps * dqth -
                 Thxxyy * dqph * dqth * t6 * 2.0 + Thzz * dqph * dqth * t6) -
            dqph * dqth * t7 * t12;
  A(9, 5) = -t7 * t10 * t22;
  A(9, 9) = -dqth * t6 * t7 * t10 * t12;
  A(9, 10) =
      -t7 * t10 * (Thzz * dqps - Thxxyy * dqph * t6 * 2.0 + Thzz * dqph * t6);
  A(9, 11) = -Thzz * dqth * t7 * t10;
  A(10, 4) = -dqph * t7 * (t25 + Thxxyy * dqph * t14 - Thzz * dqph * t14);
  A(10, 5) = -t7 * (t15 - Mx * t8);
  A(10, 9) = t7 * (-Thxxyy * dqph * t16 + Thzz * dqps * t3 + Thzz * dqph * t16);
  A(10, 11) = Thzz * dqph * t3 * t7;
  A(11, 4) = t7 * t17 *
             (Mx * t8 * -4.0 + My * t9 * 4.0 + Thzz * dqps * dqth * 4.0 -
              Thxxyy * dqph * dqth * t6 * 9.0 - Thxxyy * dqph * dqth * t19 +
              Thzz * dqph * dqth * t6 * 5.0 + Thzz * dqph * dqth * t19) *
             0.25;
  A(11, 5) = t6 * t7 * t10 * t22;
  A(11, 9) = dqth * t7 * t10 * (Thzz - t11 + Thxxyy * t23 - Thzz * t23);
  A(11, 10) = t7 * t10 *
              (t25 - Thxxyy * dqph - Thxxyy * dqph * t24 + Thzz * dqph * t24);
  A(11, 11) = Thzz * dqth * t6 * t7 * t10;

  return A;
}

/// Analytic control Jacobian d(quadrotorOde)/du.
inline control_gain_matrix_t B_quadrotor(const state_vector_t& x,
                                         const control_vector_t& /*u*/) {
  const double qph = x(3);
  const double qth = x(4);
  const double qps = x(5);

  const double t2 = 1.0 / mQ;
  const double t3 = std::cos(qth);
  const double t4 = 1.0 / Thxxyy;
  const double t5 = 1.0 / t3;
  const double t6 = std::sin(qps);
  const double t7 = std::cos(qps);
  const double t8 = std::sin(qth);

  control_gain_matrix_t B = control_gain_matrix_t::Zero();
  B(6, 0) = t2 * t8;
  B(7, 0) = -t2 * t3 * std::sin(qph);
  B(8, 0) = t2 * t3 * std::cos(qph);
  B(9, 1) = t4 * t5 * t7;
  B(9, 2) = -t4 * t5 * t6;
  B(10, 1) = t4 * t6;
  B(10, 2) = t4 * t7;
  B(11, 1) = -t4 * t5 * t7 * t8;
  B(11, 2) = t4 * t5 * t6 * t8;
  B(11, 3) = 1.0 / Thzz;

  return B;
}

}  // namespace quadrotor

/// Controlled 12-state quadrotor model for ct_core/ct_optcon.
class Quadrotor final
    : public ct::core::ControlledSystem<quadrotor::nStates,
                                        quadrotor::nControls> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  static constexpr std::size_t STATE_DIM = quadrotor::nStates;
  static constexpr std::size_t CONTROL_DIM = quadrotor::nControls;

  explicit Quadrotor(
      std::shared_ptr<ct::core::Controller<STATE_DIM, CONTROL_DIM>> controller =
          nullptr)
      : ct::core::ControlledSystem<STATE_DIM, CONTROL_DIM>(
            std::move(controller)) {}

  Quadrotor(const Quadrotor& arg)
      : ct::core::ControlledSystem<STATE_DIM, CONTROL_DIM>(arg) {}

  Quadrotor* clone() const override { return new Quadrotor(*this); }

  void computeControlledDynamics(
      const ct::core::StateVector<STATE_DIM>& state,
      const ct::core::Time& /*t*/,
      const ct::core::ControlVector<CONTROL_DIM>& control,
      ct::core::StateVector<STATE_DIM>& derivative) override {
    derivative = quadrotor::quadrotorOde(state, control);
  }
};

/// Analytic linear system wrapper around Quadrotor.
class QuadrotorLinear final
    : public ct::core::LinearSystem<quadrotor::nStates, quadrotor::nControls> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using Base = ct::core::LinearSystem<quadrotor::nStates, quadrotor::nControls>;
  using state_vector_t = typename Base::state_vector_t;
  using control_vector_t = typename Base::control_vector_t;
  using state_matrix_t = typename Base::state_matrix_t;
  using state_control_matrix_t = typename Base::state_control_matrix_t;

  QuadrotorLinear* clone() const override { return new QuadrotorLinear(*this); }

  const state_matrix_t& getDerivativeState(
      const state_vector_t& x, const control_vector_t& u,
      const ct::core::Time /*t*/ = 0.0) override {
    A_ = quadrotor::A_quadrotor(x, u);
    return A_;
  }

  const state_control_matrix_t& getDerivativeControl(
      const state_vector_t& x, const control_vector_t& u,
      const ct::core::Time /*t*/ = 0.0) override {
    B_ = quadrotor::B_quadrotor(x, u);
    return B_;
  }

 private:
  state_matrix_t A_ = state_matrix_t::Zero();
  state_control_matrix_t B_ = state_control_matrix_t::Zero();
};

}  // namespace examples
}  // namespace core
}  // namespace ct
