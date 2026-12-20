#include "pinocchio_internal.hpp"

#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <algorithm>
#include <array>

namespace ct {

using pinocchio_detail::EvalFootForce;
using pinocchio_detail::ExtractNormalizedQ;

void PinocchioDynamics::Impl::PopulateContactForces(
    const ContactParams& params, const Eigen::VectorXd& q_norm,
    const Eigen::VectorXd& v) {
  std::ranges::fill(fext, pinocchio::Force::Zero());
  if (contact_frame_ids.empty()) {
    return;
  }
  pinocchio::forwardKinematics(*model, *data, q_norm, v);
  pinocchio::updateFramePlacements(*model, *data);
  for (const pinocchio::FrameIndex fid : contact_frame_ids) {
    const auto& oMf = data->oMf[fid];
    const Eigen::Vector3d p_w = oMf.translation();
    const Eigen::Vector3d v_w =
        pinocchio::getFrameVelocity(*model, *data, fid,
                                    pinocchio::LOCAL_WORLD_ALIGNED)
            .linear();
    const Eigen::Vector3d f_w = EvalFootForce(params, p_w, v_w);
    const pinocchio::Force f_local(oMf.rotation().transpose() * f_w,
                                   Eigen::Vector3d::Zero());
    const auto& frame = model->frames[fid];
    fext[frame.parentJoint] += frame.placement.act(f_local);
  }
}

void PinocchioDynamics::Evaluate(double /*t*/, const ConstVectorRef& x,
                                 const ConstVectorRef& u,
                                 VectorRef x_dot) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("PinocchioDynamics is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckSize(x_dot, nx_, "x_dot");

  std::array<double, 4> qh = {0.0, 0.0, 0.0, 1.0};
  Eigen::Matrix3d R_wb = Eigen::Matrix3d::Identity();
  const double qn = ExtractNormalizedQ(x, nq_, floating_base_, impl_->q_buf,
                                       qh.data(), &R_wb);
  impl_->v_buf = x.tail(nv_);

  if (floating_base_) {
    impl_->tau_buf.head<6>().setZero();
  }
  impl_->tau_buf.tail(nu_) = u - joint_damping_ * impl_->v_buf.tail(nu_);

  if (!impl_->contact_frame_ids.empty()) {
    impl_->PopulateContactForces(contact_, impl_->q_buf, impl_->v_buf);
    pinocchio::aba(*impl_->model, *impl_->data, impl_->q_buf, impl_->v_buf,
                   impl_->tau_buf, impl_->fext, pinocchio::Convention::LOCAL);
  } else {
    pinocchio::aba(*impl_->model, *impl_->data, impl_->q_buf, impl_->v_buf,
                   impl_->tau_buf, pinocchio::Convention::LOCAL);
  }

  if (!floating_base_) {
    x_dot.head(nq_) = impl_->v_buf;
  } else {
    x_dot.head<3>().noalias() = R_wb * impl_->v_buf.head<3>();
    const Eigen::Vector3d w = impl_->v_buf.segment<3>(3);
    const double k_stab = quat_stab_gain_ * (1.0 - qn * qn);
    x_dot(3) =
        0.5 * (qh[3] * w(0) - qh[2] * w(1) + qh[1] * w(2)) + k_stab * x(3);
    x_dot(4) =
        0.5 * (qh[2] * w(0) + qh[3] * w(1) - qh[0] * w(2)) + k_stab * x(4);
    x_dot(5) =
        0.5 * (-qh[1] * w(0) + qh[0] * w(1) + qh[3] * w(2)) + k_stab * x(5);
    x_dot(6) =
        0.5 * (-qh[0] * w(0) - qh[1] * w(1) - qh[2] * w(2)) + k_stab * x(6);
    if (nu_ > 0) {
      x_dot.segment(7, nu_) = impl_->v_buf.tail(nu_);
    }
  }
  x_dot.tail(nv_) = impl_->data->ddq;
}

}  // namespace ct
