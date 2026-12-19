#pragma once

#include <Eigen/Dense>
#include <cmath>

#include "ct/ct.hpp"

namespace ct::models::quadrotor_with_load {

// State x (16):
//   [0..2]:   quadrotor world position [px, py, pz]
//   [3..5]:   quadrotor attitude Euler angles [phi, theta, psi]
//   [6..7]:   cable swing angles [alpha_x, alpha_y] (0,0 = hanging straight
//   down) [8..10]:  quadrotor linear velocity [vx, vy, vz] [11..13]: attitude
//   rates [dphi, dtheta, dpsi] [14..15]: cable angular rates [dalpha_x,
//   dalpha_y]
// Control u (4): [thrust_z, torque_x, torque_y, torque_z]
constexpr int kStateDim = 16;
constexpr int kControlDim = 4;

struct Parameters {
  double m_quad = 0.546;
  double m_load = 0.250;
  double cable_length = 0.70;
  double ixx_yy = 2.32e-3;
  double izz = 3.0e-4;
  double cable_damping = 0.005;
  double gravity = 9.81;
  [[nodiscard]] double hover_thrust() const {
    return (m_quad + m_load) * gravity;
  }
};

inline Eigen::Vector3d PayloadPosition(const ct::ConstVectorRef& x,
                                       const Parameters& p = {}) {
  const double ax = x(6);
  const double ay = x(7);
  const Eigen::Vector3d q(-std::sin(ay), std::sin(ax) * std::cos(ay),
                          -std::cos(ax) * std::cos(ay));
  return x.head<3>() + p.cable_length * q;
}

inline void Ode(double /*t*/, const ct::ConstVectorRef& x,
                const ct::ConstVectorRef& u, ct::VectorRef x_dot,
                const Parameters& p = {}) {
  const double qph = x(3);
  const double qth = x(4);
  const double qps = x(5);
  const double ax = x(6);
  const double ay = x(7);

  const double dqph = x(11);
  const double dqth = x(12);
  const double dqps = x(13);
  const double dax = x(14);
  const double day = x(15);

  const double fz = u(0);
  const double mx = u(1);
  const double my = u(2);
  const double mz = u(3);

  // Attitude kinematics & Euler rotational dynamics (matches quadrotor.hpp).
  const double cth = std::cos(qth);
  const double sth = std::sin(qth);
  const double inv_cth = 1.0 / cth;
  const double cps = std::cos(qps);
  const double sps = std::sin(qps);
  const double sin2th = std::sin(2.0 * qth);
  const double inv_I = 1.0 / p.ixx_yy;

  const Eigen::Vector3d f_thrust(fz * sth, -fz * cth * std::sin(qph),
                                 fz * cth * std::cos(qph));

  // Coupled quadrotor + spherical-cable Lagrangian translational/swing terms.
  const double sax = std::sin(ax);
  const double cax = std::cos(ax);
  const double say = std::sin(ay);
  const double cay = std::cos(ay);

  Eigen::Matrix<double, 3, 2> Jq;
  Jq << 0.0, -cay, cax * cay, -sax * say, sax * cay, cax * say;

  const Eigen::Vector3d c_cent(
      say * day * day,
      -sax * cay * dax * dax - 2.0 * cax * say * dax * day -
          sax * cay * day * day,
      cax * cay * dax * dax - 2.0 * sax * say * dax * day +
          cax * cay * day * day);

  Eigen::Matrix<double, 5, 5> H = Eigen::Matrix<double, 5, 5>::Zero();
  H.topLeftCorner<3, 3>().diagonal().setConstant(p.m_quad + p.m_load);
  H.topRightCorner<3, 2>() = p.m_load * p.cable_length * Jq;
  H.bottomLeftCorner<2, 3>() = H.topRightCorner<3, 2>().transpose();
  H(3, 3) = p.m_load * p.cable_length * p.cable_length * cay * cay;
  H(4, 4) = p.m_load * p.cable_length * p.cable_length;

  const Eigen::Vector3d grav(0.0, 0.0, -p.gravity);
  Eigen::Matrix<double, 5, 1> rhs;
  rhs.head<3>() = f_thrust + (p.m_quad + p.m_load) * grav -
                  p.m_load * p.cable_length * c_cent;
  rhs.tail<2>() =
      p.m_load * p.cable_length * (Jq.transpose() * grav) -
      p.m_load * p.cable_length * p.cable_length * (Jq.transpose() * c_cent) -
      p.cable_damping * Eigen::Vector2d(dax, day);

  const Eigen::Matrix<double, 5, 1> acc = H.ldlt().solve(rhs);

  x_dot.head<8>() = x.tail<8>();
  x_dot.segment<3>(8) = acc.head<3>();
  x_dot(11) = -inv_I * inv_cth *
              (-mx * cps + my * sps + p.izz * dqps * dqth -
               p.ixx_yy * dqph * dqth * sth * 2.0 + p.izz * dqph * dqth * sth);
  x_dot(12) =
      inv_I * (mx * sps + my * cps - p.ixx_yy * dqph * dqph * sin2th * 0.5 +
               p.izz * dqph * dqph * sin2th * 0.5 + p.izz * dqph * dqps * cth);
  x_dot(13) =
      (inv_I * inv_cth *
       (mz * p.ixx_yy * cth + dqph * dqth * p.izz * p.izz * (1.0 - cth * cth) +
        dqps * dqth * sth * p.izz * p.izz -
        p.ixx_yy * p.izz * dqph * dqth * (2.0 - cth * cth) -
        mx * p.izz * sth * cps + my * p.izz * sth * sps)) /
      p.izz;
  x_dot.tail<2>() = acc.tail<2>();
}

inline ct::ContinuousOdeFn CreateContinuousOde(const Parameters& p = {}) {
  return [p](double t, const ct::ConstVectorRef& x, const ct::ConstVectorRef& u,
             ct::VectorRef x_dot) { Ode(t, x, u, x_dot, p); };
}

inline ct::DiscreteDynamics CreateDiscreteDynamics(double dt, int substeps = 1,
                                                   const Parameters& p = {}) {
  return ct::RK4Integrator(kStateDim, kControlDim, CreateContinuousOde(p))
      .AsDiscreteDynamics(dt, substeps);
}

}  // namespace ct::models::quadrotor_with_load
