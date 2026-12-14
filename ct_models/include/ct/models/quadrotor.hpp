#pragma once

#include <cmath>
#include <numbers>

#include "ct/ct.hpp"

namespace ct::models::quadrotor {

constexpr int kStateDim = 12;
constexpr int kControlDim = 4;

constexpr double kMass = 0.546;
constexpr double kThxxyy = 2.32e-3;
constexpr double kThzz = 3.0e-4;
constexpr double kGrav = 9.81;
constexpr double kFHover = kMass * kGrav;

constexpr double kF =
    6.17092e-8 * 3600.0 / (2.0 * std::numbers::pi * 2.0 * std::numbers::pi);
constexpr double kWMax = 7800.0 * 2.0 * std::numbers::pi / 60.0;
constexpr double kWMin = 1200.0 * 2.0 * std::numbers::pi / 60.0;
constexpr double kFSatMin = kF * kWMin * kWMin;
constexpr double kFSatMax = kF * kWMax * kWMax;

inline void QuadrotorOde(double /*t*/, const ct::ConstVectorRef& x,
                         const ct::ConstVectorRef& u, ct::VectorRef dx) {
  const double qph = x(3);
  const double qth = x(4);
  const double qps = x(5);

  const double dqx = x(6);
  const double dqy = x(7);
  const double dqz = x(8);

  const double dqph = x(9);
  const double dqth = x(10);
  const double dqps = x(11);

  const double fz = u(0);
  const double mx = u(1);
  const double my = u(2);
  const double mz = u(3);

  const double t2 = 1.0 / kMass;
  const double t3 = std::cos(qth);
  const double t4 = std::sin(qth);
  const double t5 = 1.0 / kThxxyy;
  const double t6 = std::cos(qps);
  const double t7 = std::sin(qps);
  const double t8 = dqph * dqph;
  const double t10 = std::sin(2.0 * qth);
  const double t11 = 1.0 / t3;
  const double t12 = kThzz * kThzz;
  const double t13 = t3 * t3;

  dx(0) = dqx;
  dx(1) = dqy;
  dx(2) = dqz;
  dx(3) = dqph;
  dx(4) = dqth;
  dx(5) = dqps;
  dx(6) = fz * t2 * t4;
  dx(7) = -fz * t2 * t3 * std::sin(qph);
  dx(8) = -kGrav + fz * t2 * t3 * std::cos(qph);
  dx(9) = -t5 * t11 *
          (-mx * t6 + my * t7 + kThzz * dqps * dqth -
           kThxxyy * dqph * dqth * t4 * 2.0 + kThzz * dqph * dqth * t4);
  dx(10) = t5 * (mx * t7 + my * t6 - kThxxyy * t8 * t10 * 0.5 +
                 kThzz * t8 * t10 * 0.5 + kThzz * dqph * dqps * t3);
  dx(11) = (t5 * t11 *
            (mz * kThxxyy * t3 + dqph * dqth * t12 - dqph * dqth * t12 * t13 +
             dqps * dqth * t4 * t12 - kThxxyy * kThzz * dqph * dqth * 2.0 -
             mx * kThzz * t4 * t6 + my * kThzz * t4 * t7 +
             kThxxyy * kThzz * dqph * dqth * t13)) /
           kThzz;
}

inline void QuadrotorJacobian(double /*t*/, const ct::ConstVectorRef& x,
                              const ct::ConstVectorRef& u, ct::MatrixRef A,
                              ct::MatrixRef B) {
  const double qph = x(3);
  const double qth = x(4);
  const double qps = x(5);
  const double dqph = x(9);
  const double dqth = x(10);
  const double dqps = x(11);

  const double fz = u(0);
  const double mx = u(1);
  const double my = u(2);

  const double t2 = 1.0 / kMass;
  const double t3 = std::cos(qth);
  const double t4 = std::sin(qph);
  const double t5 = std::cos(qph);
  const double t6 = std::sin(qth);
  const double t7 = 1.0 / kThxxyy;
  const double t8 = std::cos(qps);
  const double t9 = std::sin(qps);
  const double t10 = 1.0 / t3;
  const double t11 = kThxxyy * 2.0;
  const double t12 = kThzz - t11;
  const double t13 = qth * 2.0;
  const double t14 = std::cos(t13);
  const double t15 = my * t9;
  const double t16 = std::sin(t13);
  const double t17 = 1.0 / (t3 * t3);
  const double t18 = qth * 3.0;
  const double t19 = std::sin(t18);
  const double t20 = my * t8;
  const double t21 = mx * t9;
  const double t22 = t20 + t21;
  const double t23 = t3 * t3;
  const double t24 = t6 * t6;
  const double t25 = kThzz * dqps * t6;

  A.setZero();
  A(0, 6) = 1.0;
  A(1, 7) = 1.0;
  A(2, 8) = 1.0;
  A(3, 9) = 1.0;
  A(4, 10) = 1.0;
  A(5, 11) = 1.0;
  A(6, 4) = fz * t2 * t3;
  A(7, 3) = -fz * t2 * t3 * t5;
  A(7, 4) = fz * t2 * t4 * t6;
  A(8, 3) = -fz * t2 * t3 * t4;
  A(8, 4) = -fz * t2 * t5 * t6;
  A(9, 4) = -t6 * t7 * t17 *
                (t15 - mx * t8 + kThzz * dqps * dqth -
                 kThxxyy * dqph * dqth * t6 * 2.0 + kThzz * dqph * dqth * t6) -
            dqph * dqth * t7 * t12;
  A(9, 5) = -t7 * t10 * t22;
  A(9, 9) = -dqth * t6 * t7 * t10 * t12;
  A(9, 10) = -t7 * t10 *
             (kThzz * dqps - kThxxyy * dqph * t6 * 2.0 + kThzz * dqph * t6);
  A(9, 11) = -kThzz * dqth * t7 * t10;
  A(10, 4) = -dqph * t7 * (t25 + kThxxyy * dqph * t14 - kThzz * dqph * t14);
  A(10, 5) = -t7 * (t15 - mx * t8);
  A(10, 9) =
      t7 * (-kThxxyy * dqph * t16 + kThzz * dqps * t3 + kThzz * dqph * t16);
  A(10, 11) = kThzz * dqph * t3 * t7;
  A(11, 4) = t7 * t17 *
             (mx * t8 * -4.0 + my * t9 * 4.0 + kThzz * dqps * dqth * 4.0 -
              kThxxyy * dqph * dqth * t6 * 9.0 - kThxxyy * dqph * dqth * t19 +
              kThzz * dqph * dqth * t6 * 5.0 + kThzz * dqph * dqth * t19) *
             0.25;
  A(11, 5) = t6 * t7 * t10 * t22;
  A(11, 9) = dqth * t7 * t10 * (kThzz - t11 + kThxxyy * t23 - kThzz * t23);
  A(11, 10) =
      t7 * t10 *
      (t25 - kThxxyy * dqph - kThxxyy * dqph * t24 + kThzz * dqph * t24);
  A(11, 11) = kThzz * dqth * t6 * t7 * t10;

  B.setZero();
  B(6, 0) = t2 * t6;
  B(7, 0) = -t2 * t3 * t4;
  B(8, 0) = t2 * t3 * t5;
  B(9, 1) = t7 * t10 * t8;
  B(9, 2) = -t7 * t10 * t9;
  B(10, 1) = t7 * t9;
  B(10, 2) = t7 * t8;
  B(11, 1) = -t7 * t10 * t8 * t6;
  B(11, 2) = t7 * t10 * t9 * t6;
  B(11, 3) = 1.0 / kThzz;
}

inline ct::DiscreteDynamics CreateDiscreteDynamics(double dt,
                                                   int substeps = 1) {
  return ct::RK4Integrator(kStateDim, kControlDim, QuadrotorOde,
                           QuadrotorJacobian)
      .AsDiscreteDynamics(dt, substeps);
}

}  // namespace ct::models::quadrotor
