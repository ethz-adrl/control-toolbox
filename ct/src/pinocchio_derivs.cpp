#include "pinocchio_internal.hpp"

#include <array>

#include <pinocchio/algorithm/aba-derivatives.hpp>
#include <pinocchio/algorithm/frames-derivatives.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics-derivatives.hpp>

namespace ct {

using pinocchio_detail::BuildQuatTangentMap;
using pinocchio_detail::EvalFootForce;
using pinocchio_detail::ExtractNormalizedQ;
using pinocchio_detail::Skew3;

// Computes continuous-time state-space linearization (A = df/dx, B = df/du)
// using Pinocchio's analytical Articulated Body Algorithm derivatives.
// For floating-base robots, transforms body-frame spatial velocities, unit
// quaternion kinematics (with unit-norm stabilization), and generalized contact
// forces.
void PinocchioDynamics::LinearizeImpl(const ConstVectorRef& x,
                                      const ConstVectorRef& u,
                                      VectorRef* x_dot_out, MatrixRef A,
                                      MatrixRef B) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("PinocchioDynamics is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  if (x_dot_out != nullptr) {
    detail::CheckSize(*x_dot_out, nx_, "x_dot");
  }
  detail::CheckShape(A, nx_, nx_, "A");
  detail::CheckShape(B, nx_, nu_, "B");

  std::array<double, 4> qh = {0.0, 0.0, 0.0, 1.0};
  Eigen::Matrix3d R_wb = Eigen::Matrix3d::Identity();
  const double qn = ExtractNormalizedQ(x, nq_, floating_base_, impl_->q_buf,
                                       qh.data(), &R_wb);
  impl_->v_buf = x.tail(nv_);

  if (floating_base_) {
    impl_->tau_buf.head<6>().setZero();
  }
  impl_->tau_buf.tail(nu_) = u - joint_damping_ * impl_->v_buf.tail(nu_);

  impl_->ddq_dq.setZero();
  impl_->ddq_dv.setZero();
  impl_->Minv.setZero();

  if (!impl_->contact_frame_ids.empty()) {
    impl_->PopulateContactForces(contact_, impl_->q_buf, impl_->v_buf);
    pinocchio::computeForwardKinematicsDerivatives(
        *impl_->model, *impl_->data, impl_->q_buf, impl_->v_buf, impl_->a_zero);
    pinocchio::updateFramePlacements(*impl_->model, *impl_->data);

    impl_->F_dq.setZero();
    impl_->F_dv.setZero();
    constexpr double kFdEps = 1e-6;
    for (const pinocchio::FrameIndex fid : impl_->contact_frame_ids) {
      const auto& oMf = impl_->data->oMf[fid];
      const Eigen::Vector3d p_w = oMf.translation();
      const Eigen::Vector3d v_w =
          pinocchio::getFrameVelocity(*impl_->model, *impl_->data, fid,
                                      pinocchio::LOCAL_WORLD_ALIGNED)
              .linear();
      const Eigen::Vector3d f_w = EvalFootForce(contact_, p_w, v_w);

      Eigen::Matrix3d df_dp, df_dv;
      for (int c = 0; c < 3; ++c) {
        Eigen::Vector3d pp = p_w, pm = p_w;
        pp(c) += kFdEps;
        pm(c) -= kFdEps;
        df_dp.col(c) = (EvalFootForce(contact_, pp, v_w) -
                        EvalFootForce(contact_, pm, v_w)) /
                       (2.0 * kFdEps);
        Eigen::Vector3d vp = v_w, vm = v_w;
        vp(c) += kFdEps;
        vm(c) -= kFdEps;
        df_dv.col(c) = (EvalFootForce(contact_, p_w, vp) -
                        EvalFootForce(contact_, p_w, vm)) /
                       (2.0 * kFdEps);
      }

      impl_->J_frame.setZero();
      pinocchio::getFrameJacobian(*impl_->model, *impl_->data, fid,
                                  pinocchio::LOCAL_WORLD_ALIGNED,
                                  impl_->J_frame);
      impl_->v_dq.setZero();
      impl_->v_dv.setZero();
      pinocchio::getFrameVelocityDerivatives(*impl_->model, *impl_->data, fid,
                                             pinocchio::LOCAL, impl_->v_dq,
                                             impl_->v_dv);
      impl_->J_pos_c.noalias() = impl_->J_frame.topRows<3>();
      impl_->J_rot_c.noalias() = impl_->J_frame.bottomRows<3>();

      // Map contact frame force derivatives df/dp, df/dv into generalized
      // torque derivatives via frame Jacobian J_c^T * (...); an additional
      // [f_w]_x * J_rot term captures torque rotation under virtual orientation
      // perturbations. v_{c,W} = R_{oMf} * v_{c,LOCAL}, so for fixed v:
      //   dv_{c,W}/dxi = R_{oMf} * dv_{c,LOCAL}/dxi - [v_{c,W}]_x * J_{rot,c}.
      impl_->term_dv.noalias() = oMf.rotation() * impl_->v_dq.topRows<3>();
      impl_->term_dv.noalias() -= Skew3(v_w) * impl_->J_rot_c;
      impl_->term_dq.noalias() = df_dp * impl_->J_pos_c;
      impl_->term_dq.noalias() += df_dv * impl_->term_dv;
      impl_->term_dq.noalias() += Skew3(f_w) * impl_->J_rot_c;
      impl_->F_dq.noalias() += impl_->J_pos_c.transpose() * impl_->term_dq;
      impl_->term_dq.noalias() = df_dv * impl_->J_pos_c;
      impl_->F_dv.noalias() += impl_->J_pos_c.transpose() * impl_->term_dq;
    }

    pinocchio::computeABADerivatives(*impl_->model, *impl_->data, impl_->q_buf,
                                     impl_->v_buf, impl_->tau_buf, impl_->fext,
                                     impl_->ddq_dq, impl_->ddq_dv, impl_->Minv);
    impl_->Minv.triangularView<Eigen::StrictlyLower>() =
        impl_->Minv.transpose().triangularView<Eigen::StrictlyLower>();
    impl_->ddq_dq.noalias() += impl_->Minv * impl_->F_dq;
    impl_->ddq_dv.noalias() += impl_->Minv * impl_->F_dv;
  } else {
    pinocchio::computeABADerivatives(*impl_->model, *impl_->data, impl_->q_buf,
                                     impl_->v_buf, impl_->tau_buf,
                                     impl_->ddq_dq, impl_->ddq_dv, impl_->Minv);
    impl_->Minv.triangularView<Eigen::StrictlyLower>() =
        impl_->Minv.transpose().triangularView<Eigen::StrictlyLower>();
  }

  if (joint_damping_ != 0.0) {
    impl_->ddq_dv.rightCols(nu_).noalias() -=
        joint_damping_ * impl_->Minv.rightCols(nu_);
  }

  if (x_dot_out != nullptr) {
    pinocchio_detail::WriteStateDot(x, nq_, nv_, nu_, floating_base_,
                                    quat_stab_gain_, qn, qh.data(), R_wb,
                                    impl_->v_buf, impl_->data->ddq, *x_dot_out);
  }

  A.setZero();
  B.setZero();
  B.bottomRows(nv_) = impl_->Minv.rightCols(nu_);

  if (!floating_base_) {
    A.topRightCorner(nq_, nv_).setIdentity();
    A.bottomLeftCorner(nv_, nq_) = impl_->ddq_dq;
    A.bottomRightCorner(nv_, nv_) = impl_->ddq_dv;
    return;
  }

  // Floating-base tangent blocks: map quaternion perturbations dq in R^4 to
  // body rotation vectors via tangent Jacobian (2/||q||)*H_quat, assemble
  // quaternion kinematics Jacobian (with Baumgarte unit-norm stabilization),
  // and transform Pinocchio tangent-space ddq_dq columns back to Euclidean
  // state.
  Eigen::Matrix<double, 3, 4> H_quat;
  BuildQuatTangentMap(qh.data(), &H_quat);
  const double tangent_scale = 2.0 / qn;

  const Eigen::Vector3d v_lin = impl_->v_buf.head<3>();
  const Eigen::Vector3d w = impl_->v_buf.segment<3>(3);
  A.block<3, 4>(0, 3).noalias() =
      -R_wb * Skew3(v_lin) * (tangent_scale * H_quat);
  A.block<3, 3>(0, nq_) = R_wb;

  Eigen::Matrix4d Omega;
  Omega << 0.0, w(2), -w(1), w(0), -w(2), 0.0, w(0), w(1), w(1), -w(0), 0.0,
      w(2), -w(0), -w(1), -w(2), 0.0;
  const Eigen::Vector4d qh_vec(qh[0], qh[1], qh[2], qh[3]);
  const Eigen::Vector4d qraw_vec = x.segment<4>(3);
  const Eigen::Matrix4d proj_q =
      (1.0 / qn) * (Eigen::Matrix4d::Identity() - qh_vec * qh_vec.transpose());
  A.block<4, 4>(3, 3).noalias() =
      0.5 * Omega * proj_q +
      quat_stab_gain_ * ((1.0 - qn * qn) * Eigen::Matrix4d::Identity() -
                         2.0 * qraw_vec * qraw_vec.transpose());
  A.block<4, 3>(3, nq_ + 3) = 0.5 * H_quat.transpose();

  if (nu_ > 0) {
    A.block(7, nq_ + 6, nu_, nu_).setIdentity();
  }

  A.block(nq_, 0, nv_, 3).noalias() =
      impl_->ddq_dq.leftCols<3>() * R_wb.transpose();
  A.block(nq_, 3, nv_, 4).noalias() =
      impl_->ddq_dq.middleCols<3>(3) * (tangent_scale * H_quat);
  if (nu_ > 0) {
    A.block(nq_, 7, nv_, nu_) = impl_->ddq_dq.rightCols(nu_);
  }
  A.bottomRightCorner(nv_, nv_) = impl_->ddq_dv;
}

void PinocchioDynamics::Linearize(double /*t*/, const ConstVectorRef& x,
                                  const ConstVectorRef& u, MatrixRef A,
                                  MatrixRef B) const {
  LinearizeImpl(x, u, nullptr, A, B);
}

// Fuses x_dot evaluation with analytical ABA derivatives (A, B) in one shared
// Pinocchio pass (ABA + computeABADerivatives + single terrain/contact
// pass), avoiding duplicate forward-dynamics calls per solver knot.
void PinocchioDynamics::EvaluateAndLinearize(double /*t*/,
                                             const ConstVectorRef& x,
                                             const ConstVectorRef& u,
                                             VectorRef x_dot, MatrixRef A,
                                             MatrixRef B) const {
  LinearizeImpl(x, u, &x_dot, A, B);
}

}  // namespace ct
