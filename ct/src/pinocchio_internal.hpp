#pragma once

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/spatial/force.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "ct/pinocchio.hpp"

namespace ct {

namespace pinocchio_detail {

inline double Sigmoid(double a) {
  if (a > 40.0) {
    return 1.0;
  }
  if (a < -40.0) {
    return 0.0;
  }
  return 1.0 / (1.0 + std::exp(-a));
}

inline bool HasFreeFlyerRoot(const pinocchio::Model& model) {
  return model.njoints > 1 &&
         model.joints[1].shortname() == "JointModelFreeFlyer";
}

inline Eigen::Vector3d EvalFootForce(const ContactParams& params,
                                     const Eigen::Vector3d& p_world,
                                     const Eigen::Vector3d& v_world) {
  const TerrainSample surf = params.SampleTerrain(p_world(0), p_world(1));
  const double sx = std::clamp(surf.slope_x, -1.5, 1.5);
  const double sy = std::clamp(surf.slope_y, -1.5, 1.5);
  const double inv_norm = 1.0 / std::sqrt(sx * sx + sy * sy + 1.0);
  const Eigen::Vector3d normal(-sx * inv_norm, -sy * inv_norm, inv_norm);

  const double d_n = (p_world(2) - surf.height) * normal(2);
  const double smooth = Sigmoid(-params.alpha * d_n);
  const double arg_n =
      std::clamp(-params.alpha_n * (d_n - params.z_offset), -50.0, 7.0);
  const double fn = params.k * std::exp(arg_n);

  const double vn = v_world.dot(normal);
  const Eigen::Vector3d v_t = v_world - vn * normal;
  return smooth * (-params.d_xy * v_t - params.d_z * vn * normal) + fn * normal;
}

inline double ExtractNormalizedQ(const ConstVectorRef& x, int nq,
                                 bool floating_base, Eigen::VectorXd& q_norm,
                                 double* q_xyzw_hat, Eigen::Matrix3d* R_wb) {
  q_norm = x.head(nq);
  if (!floating_base) {
    return 1.0;
  }
  const double qx = x(3);
  const double qy = x(4);
  const double qz = x(5);
  const double qw = x(6);
  const double qn2 = qx * qx + qy * qy + qz * qz + qw * qw;
  const double qn = std::sqrt(std::max(qn2, 1e-24));
  const double inv_qn = 1.0 / qn;
  q_norm(3) = qx * inv_qn;
  q_norm(4) = qy * inv_qn;
  q_norm(5) = qz * inv_qn;
  q_norm(6) = qw * inv_qn;
  q_xyzw_hat[0] = q_norm(3);
  q_xyzw_hat[1] = q_norm(4);
  q_xyzw_hat[2] = q_norm(5);
  q_xyzw_hat[3] = q_norm(6);
  const Eigen::Quaterniond quat(q_norm(6), q_norm(3), q_norm(4), q_norm(5));
  *R_wb = quat.toRotationMatrix();
  return qn;
}

inline void BuildQuatTangentMap(const double* qh,
                                Eigen::Matrix<double, 3, 4>* H) {
  const double qx = qh[0];
  const double qy = qh[1];
  const double qz = qh[2];
  const double qw = qh[3];
  (*H) << qw, qz, -qy, -qx, -qz, qw, qx, -qy, qy, -qx, qw, -qz;
}

inline Eigen::Matrix3d Skew3(const Eigen::Vector3d& w) {
  Eigen::Matrix3d S;
  S << 0.0, -w(2), w(1), w(2), 0.0, -w(0), -w(1), w(0), 0.0;
  return S;
}

inline void WriteStateDot(const ConstVectorRef& x, int nq, int nv, int nu,
                          bool floating_base, double quat_stab_gain, double qn,
                          const double* qh, const Eigen::Matrix3d& R_wb,
                          const Eigen::VectorXd& v_buf,
                          const Eigen::VectorXd& ddq, VectorRef x_dot) {
  if (!floating_base) {
    x_dot.head(nq) = v_buf;
  } else {
    x_dot.head<3>().noalias() = R_wb * v_buf.head<3>();
    const Eigen::Vector3d w = v_buf.segment<3>(3);
    const double k_stab = quat_stab_gain * (1.0 - qn * qn);
    x_dot(3) =
        0.5 * (qh[3] * w(0) - qh[2] * w(1) + qh[1] * w(2)) + k_stab * x(3);
    x_dot(4) =
        0.5 * (qh[2] * w(0) + qh[3] * w(1) - qh[0] * w(2)) + k_stab * x(4);
    x_dot(5) =
        0.5 * (-qh[1] * w(0) + qh[0] * w(1) + qh[3] * w(2)) + k_stab * x(5);
    x_dot(6) =
        0.5 * (-qh[0] * w(0) - qh[1] * w(1) - qh[2] * w(2)) + k_stab * x(6);
    if (nu > 0) {
      x_dot.segment(7, nu) = v_buf.tail(nu);
    }
  }
  x_dot.tail(nv) = ddq;
}

}  // namespace pinocchio_detail

struct PinocchioDynamics::Impl {
  std::shared_ptr<const pinocchio::Model> model;
  std::unique_ptr<pinocchio::Data> data;
  std::vector<pinocchio::FrameIndex> contact_frame_ids;

  Eigen::VectorXd q_buf;
  Eigen::VectorXd v_buf;
  Eigen::VectorXd a_zero;
  Eigen::VectorXd tau_buf;
  pinocchio::container::aligned_vector<pinocchio::Force> fext;

  Eigen::MatrixXd ddq_dq;
  Eigen::MatrixXd ddq_dv;
  Eigen::MatrixXd Minv;
  Eigen::MatrixXd F_dq;
  Eigen::MatrixXd F_dv;
  Eigen::MatrixXd J_frame;
  Eigen::MatrixXd v_dq;
  Eigen::MatrixXd v_dv;
  Eigen::MatrixXd term_dq;
  Eigen::MatrixXd term_dv;
  Eigen::MatrixXd J_pos_c;
  Eigen::MatrixXd J_rot_c;

  void InitWorkspace() {
    const int nq = model->nq;
    const int nv = model->nv;
    data = std::make_unique<pinocchio::Data>(*model);
    q_buf.setZero(nq);
    v_buf.setZero(nv);
    a_zero.setZero(nv);
    tau_buf.setZero(nv);
    fext.assign(static_cast<std::size_t>(model->njoints),
                pinocchio::Force::Zero());
    ddq_dq.setZero(nv, nv);
    ddq_dv.setZero(nv, nv);
    Minv.setZero(nv, nv);
    F_dq.setZero(nv, nv);
    F_dv.setZero(nv, nv);
    J_frame.setZero(6, nv);
    v_dq.setZero(6, nv);
    v_dv.setZero(6, nv);
    term_dq.setZero(3, nv);
    term_dv.setZero(3, nv);
    J_pos_c.setZero(3, nv);
    J_rot_c.setZero(3, nv);
  }

  void PopulateContactForces(const ContactParams& params,
                             const Eigen::VectorXd& q_norm,
                             const Eigen::VectorXd& v);
};

}  // namespace ct
