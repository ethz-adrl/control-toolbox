#include "pinocchio_internal.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/mjcf.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <array>
#include <stdexcept>
#include <utility>

namespace ct {

namespace {

using pinocchio_detail::BuildQuatTangentMap;
using pinocchio_detail::EvalFootForce;
using pinocchio_detail::ExtractNormalizedQ;
using pinocchio_detail::HasFreeFlyerRoot;
using pinocchio_detail::Sigmoid;

void RequireConfigured(const PinocchioDynamics::Impl* impl) {
  if (!impl || !impl->model) {
    throw std::logic_error("PinocchioDynamics is unconfigured");
  }
}

void EvalFramePoseAndJacobianWithBuffers(
    const pinocchio::Model& model, pinocchio::Data& data,
    pinocchio::FrameIndex frame_id, bool floating_base, const ConstVectorRef& x,
    Eigen::VectorXd& q_buf, Eigen::MatrixXd& J_frame, Eigen::Matrix3d& R_wb,
    Eigen::Matrix<double, 3, 4>& H_quat, VectorRef p, MatrixRef* R,
    MatrixRef J_pos, MatrixRef* J_rot) {
  const int nq = model.nq;
  std::array<double, 4> qh = {0.0, 0.0, 0.0, 1.0};
  const double qn =
      ExtractNormalizedQ(x, nq, floating_base, q_buf, qh.data(), &R_wb);
  pinocchio::computeJointJacobians(model, data, q_buf);
  pinocchio::updateFramePlacement(model, data, frame_id);

  const auto& oMf = data.oMf[frame_id];
  p = oMf.translation();
  if (R != nullptr) {
    *R = oMf.rotation();
  }

  J_frame.setZero();
  pinocchio::getFrameJacobian(model, data, frame_id,
                              pinocchio::LOCAL_WORLD_ALIGNED, J_frame);

  J_pos.setZero();
  if (J_rot != nullptr) {
    J_rot->setZero();
  }

  if (!floating_base) {
    J_pos.leftCols(nq).noalias() = J_frame.topRows<3>();
    if (J_rot != nullptr) {
      J_rot->leftCols(nq).noalias() = J_frame.bottomRows<3>();
    }
    return;
  }

  BuildQuatTangentMap(qh.data(), &H_quat);
  const double scale = 2.0 / qn;
  const int nj = model.nv - 6;

  J_pos.leftCols<3>().noalias() = J_frame.block<3, 3>(0, 0) * R_wb.transpose();
  J_pos.block<3, 4>(0, 3).noalias() =
      J_frame.block<3, 3>(0, 3) * (scale * H_quat);
  if (nj > 0) {
    J_pos.block(0, 7, 3, nj).noalias() = J_frame.block(0, 6, 3, nj);
  }

  if (J_rot != nullptr) {
    J_rot->leftCols<3>().noalias() =
        J_frame.block<3, 3>(3, 0) * R_wb.transpose();
    J_rot->block<3, 4>(0, 3).noalias() =
        J_frame.block<3, 3>(3, 3) * (scale * H_quat);
    if (nj > 0) {
      J_rot->block(0, 7, 3, nj).noalias() = J_frame.block(3, 6, 3, nj);
    }
  }
}

struct TaskFrameWorkspace {
  std::shared_ptr<const pinocchio::Model> model;
  mutable std::unique_ptr<pinocchio::Data> data;
  int nq = 0;
  int nx = 0;
  bool floating_base = false;
  pinocchio::FrameIndex frame_id = 0;

  mutable Eigen::VectorXd q_buf;
  mutable Eigen::MatrixXd J_frame;
  mutable Eigen::MatrixXd J_raw_pos;
  mutable Eigen::MatrixXd J_raw_rot;
  mutable Eigen::Matrix3d R_wb;
  mutable Eigen::Matrix<double, 3, 4> H_quat;

  TaskFrameWorkspace(std::shared_ptr<const pinocchio::Model> m,
                     pinocchio::FrameIndex fid, bool fb)
      : model(std::move(m)),
        data(std::make_unique<pinocchio::Data>(*model)),
        nq(model->nq),
        nx(model->nq + model->nv),
        floating_base(fb),
        frame_id(fid),
        q_buf(Eigen::VectorXd::Zero(nq)),
        J_frame(Eigen::MatrixXd::Zero(6, model->nv)),
        J_raw_pos(Eigen::MatrixXd::Zero(3, nq)),
        J_raw_rot(Eigen::MatrixXd::Zero(3, nq)),
        R_wb(Eigen::Matrix3d::Identity()) {
    H_quat.setZero();
  }

  TaskFrameWorkspace(const TaskFrameWorkspace& other)
      : model(other.model),
        data(std::make_unique<pinocchio::Data>(*model)),
        nq(other.nq),
        nx(other.nx),
        floating_base(other.floating_base),
        frame_id(other.frame_id),
        q_buf(Eigen::VectorXd::Zero(nq)),
        J_frame(Eigen::MatrixXd::Zero(6, model->nv)),
        J_raw_pos(Eigen::MatrixXd::Zero(3, nq)),
        J_raw_rot(Eigen::MatrixXd::Zero(3, nq)),
        R_wb(Eigen::Matrix3d::Identity()) {
    H_quat.setZero();
  }

  TaskFrameWorkspace& operator=(const TaskFrameWorkspace& other) {
    if (this == &other) {
      return *this;
    }
    model = other.model;
    data = std::make_unique<pinocchio::Data>(*model);
    nq = other.nq;
    nx = other.nx;
    floating_base = other.floating_base;
    frame_id = other.frame_id;
    q_buf.setZero(nq);
    J_frame.setZero(6, model->nv);
    J_raw_pos.setZero(3, nq);
    J_raw_rot.setZero(3, nq);
    R_wb.setIdentity();
    H_quat.setZero();
    return *this;
  }

  void EvalPoseAndJacobian(const ConstVectorRef& x, VectorRef p, MatrixRef* R,
                           MatrixRef J_pos, MatrixRef* J_rot) const {
    EvalFramePoseAndJacobianWithBuffers(*model, *data, frame_id, floating_base,
                                        x, q_buf, J_frame, R_wb, H_quat, p, R,
                                        J_pos, J_rot);
  }
};

struct GravityWorkspace {
  std::shared_ptr<const pinocchio::Model> model;
  mutable std::unique_ptr<pinocchio::Data> data;
  int nq = 0;
  int nv = 0;
  int nu = 0;
  bool floating_base = false;

  mutable Eigen::VectorXd q_buf;
  mutable Eigen::MatrixXd g_dq;
  mutable Eigen::Matrix3d R_wb;
  mutable Eigen::Matrix<double, 3, 4> H_quat;

  GravityWorkspace(std::shared_ptr<const pinocchio::Model> m, int nu_in,
                   bool fb)
      : model(std::move(m)),
        data(std::make_unique<pinocchio::Data>(*model)),
        nq(model->nq),
        nv(model->nv),
        nu(nu_in),
        floating_base(fb),
        q_buf(Eigen::VectorXd::Zero(nq)),
        g_dq(Eigen::MatrixXd::Zero(nv, nv)),
        R_wb(Eigen::Matrix3d::Identity()) {
    H_quat.setZero();
  }

  GravityWorkspace(const GravityWorkspace& other)
      : model(other.model),
        data(std::make_unique<pinocchio::Data>(*model)),
        nq(other.nq),
        nv(other.nv),
        nu(other.nu),
        floating_base(other.floating_base),
        q_buf(Eigen::VectorXd::Zero(nq)),
        g_dq(Eigen::MatrixXd::Zero(nv, nv)),
        R_wb(Eigen::Matrix3d::Identity()) {
    H_quat.setZero();
  }

  GravityWorkspace& operator=(const GravityWorkspace& other) {
    if (this == &other) {
      return *this;
    }
    model = other.model;
    data = std::make_unique<pinocchio::Data>(*model);
    nq = other.nq;
    nv = other.nv;
    nu = other.nu;
    floating_base = other.floating_base;
    q_buf.setZero(nq);
    g_dq.setZero(nv, nv);
    R_wb.setIdentity();
    H_quat.setZero();
    return *this;
  }

  void EvalGravityAndJacobian(const ConstVectorRef& x, VectorRef u_ff,
                              MatrixRef J_uff_x, bool include_jacobian) const {
    std::array<double, 4> qh = {0.0, 0.0, 0.0, 1.0};
    const double qn =
        ExtractNormalizedQ(x, nq, floating_base, q_buf, qh.data(), &R_wb);
    pinocchio::computeGeneralizedGravity(*model, *data, q_buf);
    u_ff = data->g.tail(nu);

    if (!include_jacobian) {
      return;
    }
    g_dq.setZero();
    pinocchio::computeGeneralizedGravityDerivatives(*model, *data, q_buf, g_dq);
    J_uff_x.setZero();
    if (!floating_base) {
      J_uff_x.leftCols(nq).noalias() = g_dq.bottomRows(nu);
      return;
    }
    BuildQuatTangentMap(qh.data(), &H_quat);
    const double scale = 2.0 / qn;
    J_uff_x.leftCols<3>().noalias() =
        g_dq.bottomRows(nu).leftCols<3>() * R_wb.transpose();
    J_uff_x.block(0, 3, nu, 4).noalias() =
        g_dq.bottomRows(nu).middleCols<3>(3) * (scale * H_quat);
    if (nu > 0) {
      J_uff_x.block(0, 7, nu, nu).noalias() = g_dq.bottomRows(nu).rightCols(nu);
    }
  }
};

}  // namespace

void ContactParams::MatchEquilibriumHeight(double total_mass, int num_feet,
                                           double z_eq) {
  if (total_mass <= 0.0 || num_feet <= 0 || k <= 0.0 || alpha_n <= 0.0) {
    throw std::invalid_argument(
        "MatchEquilibriumHeight requires positive mass, feet, k, and alpha_n");
  }
  const double per_foot = total_mass * 9.81 / static_cast<double>(num_feet);
  z_offset = z_eq - std::log(k / per_foot) / alpha_n;
}

TerrainSample ContactParams::SampleTerrain(double x, double y) const {
  if (terrain == TerrainKind::kFlat) {
    return {};
  }
  if (terrain == TerrainKind::kCustom) {
    if (!custom_terrain) {
      return {};
    }
    return custom_terrain(x, y);
  }
  if (terrain == TerrainKind::kCanyon) {
    const double s1 = Sigmoid(canyon_edge_k * (x - canyon_x0));
    const double s2 = Sigmoid(canyon_edge_k * (canyon_x1 - x));
    const double ds1 = canyon_edge_k * s1 * (1.0 - s1);
    const double ds2 = -canyon_edge_k * s2 * (1.0 - s2);
    return {
        .height = -canyon_depth * (s1 * s2),
        .slope_x = -canyon_depth * (ds1 * s2 + s1 * ds2),
        .slope_y = 0.0,
    };
  }
  double z = 0.0;
  double dz = 0.0;
  for (int i = 0; i < stair_count; ++i) {
    const double xi = stair_x0 + static_cast<double>(i) * stair_run;
    const double s = Sigmoid(stair_edge_k * (x - xi));
    z += stair_rise * s;
    dz += stair_rise * stair_edge_k * s * (1.0 - s);
  }
  return {.height = z, .slope_x = dz, .slope_y = 0.0};
}

struct PinocchioDynamics::ModelHolder {
  std::shared_ptr<pinocchio::Model> model;
};

PinocchioDynamics PinocchioDynamics::FromLoadedModel(
    const std::shared_ptr<ModelHolder>& holder, bool floating_base,
    const ContactParams& contact,
    const std::vector<std::string>& contact_frames) {
  auto model = holder->model;
  auto impl = std::make_shared<PinocchioDynamics::Impl>();
  impl->model = model;
  for (const std::string& name : contact_frames) {
    if (model->existFrame(name, pinocchio::BODY)) {
      impl->contact_frame_ids.push_back(
          model->getFrameId(name, pinocchio::BODY));
    } else if (model->existFrame(name)) {
      impl->contact_frame_ids.push_back(model->getFrameId(name));
    } else {
      throw std::invalid_argument("Unknown Pinocchio contact frame: " + name);
    }
  }
  const bool actual_fb = HasFreeFlyerRoot(*model);
  if (floating_base != actual_fb) {
    throw std::invalid_argument(
        "PinocchioDynamics floating_base flag disagrees with loaded model root "
        "joint");
  }
  const int expected_nu = actual_fb ? (model->nv - 6) : model->nv;
  const int expected_nq = actual_fb ? (model->nv + 1) : model->nv;
  if (model->nq != expected_nq) {
    throw std::invalid_argument(
        "PinocchioDynamics supports revolute/prismatic + optional "
        "FreeFlyer joints (unexpected nq vs nv)");
  }
  if (expected_nu <= 0) {
    throw std::invalid_argument("Model has zero actuated DOFs");
  }
  impl->InitWorkspace();
  PinocchioDynamics d(std::move(impl));
  d.set_contact_params(contact);
  d.contact_frame_names_ = contact_frames;
  return d;
}

PinocchioDynamics::PinocchioDynamics(std::shared_ptr<Impl> impl)
    : impl_(std::move(impl)) {
  const auto& m = *impl_->model;
  floating_base_ = HasFreeFlyerRoot(m);
  nq_ = m.nq;
  nv_ = m.nv;
  nx_ = nq_ + nv_;
  nu_ = floating_base_ ? (nv_ - 6) : nv_;
  total_mass_ = 0.0;
  for (int i = 1; i < m.njoints; ++i) {
    const auto jid = static_cast<pinocchio::JointIndex>(i);
    total_mass_ += m.inertias[jid].mass();
    if (!floating_base_ || i != 1) {
      joint_names_.push_back(m.names[jid]);
    }
  }
}

PinocchioDynamics::~PinocchioDynamics() = default;

PinocchioDynamics::PinocchioDynamics(PinocchioDynamics&& other) noexcept
    : impl_(std::move(other.impl_)),
      contact_(std::move(other.contact_)),
      joint_damping_(other.joint_damping_),
      quat_stab_gain_(other.quat_stab_gain_),
      nq_(other.nq_),
      nv_(other.nv_),
      nx_(other.nx_),
      nu_(other.nu_),
      floating_base_(other.floating_base_),
      total_mass_(other.total_mass_),
      joint_names_(std::move(other.joint_names_)),
      contact_frame_names_(std::move(other.contact_frame_names_)) {
  other.joint_damping_ = 0.0;
  other.quat_stab_gain_ = 10.0;
  other.nq_ = 0;
  other.nv_ = 0;
  other.nx_ = 0;
  other.nu_ = 0;
  other.floating_base_ = false;
  other.total_mass_ = 0.0;
  other.joint_names_.clear();
  other.contact_frame_names_.clear();
}

PinocchioDynamics& PinocchioDynamics::operator=(
    PinocchioDynamics&& other) noexcept {
  if (this == &other) {
    return *this;
  }
  impl_ = std::move(other.impl_);
  contact_ = std::move(other.contact_);
  joint_damping_ = other.joint_damping_;
  quat_stab_gain_ = other.quat_stab_gain_;
  nq_ = other.nq_;
  nv_ = other.nv_;
  nx_ = other.nx_;
  nu_ = other.nu_;
  floating_base_ = other.floating_base_;
  total_mass_ = other.total_mass_;
  joint_names_ = std::move(other.joint_names_);
  contact_frame_names_ = std::move(other.contact_frame_names_);
  other.joint_damping_ = 0.0;
  other.quat_stab_gain_ = 10.0;
  other.nq_ = 0;
  other.nv_ = 0;
  other.nx_ = 0;
  other.nu_ = 0;
  other.floating_base_ = false;
  other.total_mass_ = 0.0;
  other.joint_names_.clear();
  other.contact_frame_names_.clear();
  return *this;
}

PinocchioDynamics::PinocchioDynamics(const PinocchioDynamics& other) {
  *this = other;
}

PinocchioDynamics& PinocchioDynamics::operator=(
    const PinocchioDynamics& other) {
  if (this == &other) {
    return *this;
  }
  if (!other.impl_) {
    impl_.reset();
    contact_ = other.contact_;
    joint_damping_ = other.joint_damping_;
    quat_stab_gain_ = other.quat_stab_gain_;
    nq_ = other.nq_;
    nv_ = other.nv_;
    nx_ = other.nx_;
    nu_ = other.nu_;
    floating_base_ = other.floating_base_;
    total_mass_ = other.total_mass_;
    joint_names_ = other.joint_names_;
    contact_frame_names_ = other.contact_frame_names_;
    return *this;
  }
  auto new_impl = std::make_shared<Impl>();
  new_impl->model = other.impl_->model;
  new_impl->contact_frame_ids = other.impl_->contact_frame_ids;
  new_impl->InitWorkspace();
  impl_ = std::move(new_impl);
  contact_ = other.contact_;
  joint_damping_ = other.joint_damping_;
  quat_stab_gain_ = other.quat_stab_gain_;
  nq_ = other.nq_;
  nv_ = other.nv_;
  nx_ = other.nx_;
  nu_ = other.nu_;
  floating_base_ = other.floating_base_;
  total_mass_ = other.total_mass_;
  joint_names_ = other.joint_names_;
  contact_frame_names_ = other.contact_frame_names_;
  return *this;
}

PinocchioDynamics PinocchioDynamics::FromUrdf(
    const std::string& urdf_path, bool floating_base,
    const ContactParams& contact,
    const std::vector<std::string>& contact_frames) {
  auto model = std::make_shared<pinocchio::Model>();
  if (floating_base) {
    pinocchio::urdf::buildModel(urdf_path, pinocchio::JointModelFreeFlyer(),
                                *model);
  } else {
    pinocchio::urdf::buildModel(urdf_path, *model);
  }
  auto holder = std::make_shared<ModelHolder>(ModelHolder{std::move(model)});
  return FromLoadedModel(holder, floating_base, contact, contact_frames);
}

PinocchioDynamics PinocchioDynamics::FromUrdfString(
    const std::string& urdf_xml, bool floating_base,
    const ContactParams& contact,
    const std::vector<std::string>& contact_frames) {
  auto model = std::make_shared<pinocchio::Model>();
  if (floating_base) {
    pinocchio::urdf::buildModelFromXML(
        urdf_xml, pinocchio::JointModelFreeFlyer(), *model);
  } else {
    pinocchio::urdf::buildModelFromXML(urdf_xml, *model);
  }
  auto holder = std::make_shared<ModelHolder>(ModelHolder{std::move(model)});
  return FromLoadedModel(holder, floating_base, contact, contact_frames);
}

PinocchioDynamics PinocchioDynamics::FromMjcf(
    const std::string& mjcf_path, bool floating_base,
    const ContactParams& contact,
    const std::vector<std::string>& contact_frames) {
  auto model = std::make_shared<pinocchio::Model>();
  pinocchio::mjcf::buildModel(mjcf_path, *model);
  if (floating_base && !HasFreeFlyerRoot(*model)) {
    model = std::make_shared<pinocchio::Model>();
    pinocchio::mjcf::buildModel(mjcf_path, pinocchio::JointModelFreeFlyer(),
                                *model);
  }
  auto holder = std::make_shared<ModelHolder>(ModelHolder{std::move(model)});
  return FromLoadedModel(holder, floating_base, contact, contact_frames);
}

Vector PinocchioDynamics::NeutralConfiguration() const {
  RequireConfigured(impl_.get());
  return pinocchio::neutral(*impl_->model);
}

Vector PinocchioDynamics::NeutralState() const {
  RequireConfigured(impl_.get());
  Vector x = Vector::Zero(nx_);
  x.head(nq_) = pinocchio::neutral(*impl_->model);
  return x;
}

Vector PinocchioDynamics::LowerPositionLimits() const {
  RequireConfigured(impl_.get());
  return impl_->model->lowerPositionLimit.tail(nu_);
}

Vector PinocchioDynamics::UpperPositionLimits() const {
  RequireConfigured(impl_.get());
  return impl_->model->upperPositionLimit.tail(nu_);
}

Vector PinocchioDynamics::VelocityLimits() const {
  RequireConfigured(impl_.get());
  return impl_->model->velocityLimit.tail(nu_);
}

Vector PinocchioDynamics::EffortLimits() const {
  RequireConfigured(impl_.get());
  return impl_->model->effortLimit.tail(nu_);
}

int PinocchioDynamics::FrameId(const std::string& frame_name) const {
  RequireConfigured(impl_.get());
  if (impl_->model->existFrame(frame_name, pinocchio::BODY)) {
    return static_cast<int>(
        impl_->model->getFrameId(frame_name, pinocchio::BODY));
  }
  if (impl_->model->existFrame(frame_name)) {
    return static_cast<int>(impl_->model->getFrameId(frame_name));
  }
  throw std::invalid_argument("Unknown Pinocchio frame: " + frame_name);
}

void PinocchioDynamics::FramePose(const ConstVectorRef& q, int frame_id,
                                  VectorRef p, MatrixRef R) const {
  RequireConfigured(impl_.get());
  detail::CheckSize(q, nq_, "q");
  detail::CheckSize(p, 3, "p");
  detail::CheckShape(R, 3, 3, "R");
  if (frame_id < 0 || frame_id >= impl_->model->nframes) {
    throw std::out_of_range("Pinocchio frame_id out of range");
  }
  std::array<double, 4> qh = {0.0, 0.0, 0.0, 1.0};
  Eigen::Matrix3d R_wb = Eigen::Matrix3d::Identity();
  ExtractNormalizedQ(q, nq_, floating_base_, impl_->q_buf, qh.data(), &R_wb);
  pinocchio::forwardKinematics(*impl_->model, *impl_->data, impl_->q_buf);
  const auto fid = static_cast<pinocchio::FrameIndex>(frame_id);
  pinocchio::updateFramePlacement(*impl_->model, *impl_->data, fid);
  p = impl_->data->oMf[fid].translation();
  R = impl_->data->oMf[fid].rotation();
}

Vector PinocchioDynamics::FramePosition(const ConstVectorRef& q,
                                        int frame_id) const {
  Vector p(3);
  Matrix R(3, 3);
  FramePose(q, frame_id, VectorRef(p), MatrixRef(R));
  return p;
}

void PinocchioDynamics::StateFramePoseAndJacobian(const ConstVectorRef& x,
                                                  int frame_id, VectorRef p,
                                                  MatrixRef R, MatrixRef J_pos,
                                                  MatrixRef J_rot) const {
  RequireConfigured(impl_.get());
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(p, 3, "p");
  detail::CheckShape(R, 3, 3, "R");
  detail::CheckShape(J_pos, 3, nx_, "J_pos");
  detail::CheckShape(J_rot, 3, nx_, "J_rot");
  if (frame_id < 0 || frame_id >= impl_->model->nframes) {
    throw std::out_of_range("Pinocchio frame_id out of range");
  }
  Eigen::Matrix3d R_wb = Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 3, 4> H_quat = Eigen::Matrix<double, 3, 4>::Zero();
  EvalFramePoseAndJacobianWithBuffers(
      *impl_->model, *impl_->data, static_cast<pinocchio::FrameIndex>(frame_id),
      floating_base_, x, impl_->q_buf, impl_->J_frame, R_wb, H_quat, p, &R,
      J_pos, &J_rot);
}

Vector PinocchioDynamics::ComputeContactForce(
    const ConstVectorRef& p_world, const ConstVectorRef& v_world) const {
  detail::CheckSize(p_world, 3, "p_world");
  detail::CheckSize(v_world, 3, "v_world");
  return EvalFootForce(contact_, Eigen::Vector3d(p_world),
                       Eigen::Vector3d(v_world));
}

CostTerm PinocchioDynamics::CreateTaskSpacePositionCost(
    const std::string& frame_name, const ConstMatrixRef& Q_pos,
    const ConstVectorRef& p_ref, const ConstMatrixRef& Qf_pos) const {
  const auto fid = static_cast<pinocchio::FrameIndex>(FrameId(frame_name));
  TaskFrameWorkspace ws(impl_->model, fid, floating_base_);
  auto fn = [ws](const ConstVectorRef& x, VectorRef p,
                 MatrixRef J_pos) mutable {
    ws.EvalPoseAndJacobian(x, p, nullptr, J_pos, nullptr);
  };
  return CostTerm::TaskSpacePosition(nx_, nu_, std::move(fn), Q_pos, p_ref,
                                     Qf_pos);
}

CostTerm PinocchioDynamics::CreateTaskSpacePositionTimeVaryingCost(
    const std::string& frame_name, const ConstMatrixRef& Q_pos,
    CostTerm::TaskPosRefFn ref_fn, const ConstMatrixRef& Qf_pos) const {
  const auto fid = static_cast<pinocchio::FrameIndex>(FrameId(frame_name));
  TaskFrameWorkspace ws(impl_->model, fid, floating_base_);
  auto fn = [ws](const ConstVectorRef& x, VectorRef p,
                 MatrixRef J_pos) mutable {
    ws.EvalPoseAndJacobian(x, p, nullptr, J_pos, nullptr);
  };
  return CostTerm::TaskSpacePositionTimeVarying(nx_, nu_, std::move(fn), Q_pos,
                                                std::move(ref_fn), Qf_pos);
}

CostTerm PinocchioDynamics::CreateTaskSpacePoseCost(
    const std::string& frame_name, const ConstMatrixRef& Q_pos,
    const ConstMatrixRef& Q_rot, const ConstVectorRef& p_ref,
    const ConstMatrixRef& R_ref, const ConstMatrixRef& Qf_pos,
    const ConstMatrixRef& Qf_rot) const {
  const auto fid = static_cast<pinocchio::FrameIndex>(FrameId(frame_name));
  TaskFrameWorkspace ws(impl_->model, fid, floating_base_);
  auto fn = [ws](const ConstVectorRef& x, VectorRef p, MatrixRef R,
                 MatrixRef J_pos, MatrixRef J_rot) mutable {
    ws.EvalPoseAndJacobian(x, p, &R, J_pos, &J_rot);
  };
  return CostTerm::TaskSpacePose(nx_, nu_, std::move(fn), Q_pos, Q_rot, p_ref,
                                 R_ref, Qf_pos, Qf_rot);
}

CostTerm PinocchioDynamics::CreateTaskSpacePoseTimeVaryingCost(
    const std::string& frame_name, const ConstMatrixRef& Q_pos,
    const ConstMatrixRef& Q_rot, CostTerm::TaskPoseRefFn ref_fn,
    const ConstMatrixRef& Qf_pos, const ConstMatrixRef& Qf_rot) const {
  const auto fid = static_cast<pinocchio::FrameIndex>(FrameId(frame_name));
  TaskFrameWorkspace ws(impl_->model, fid, floating_base_);
  auto fn = [ws](const ConstVectorRef& x, VectorRef p, MatrixRef R,
                 MatrixRef J_pos, MatrixRef J_rot) mutable {
    ws.EvalPoseAndJacobian(x, p, &R, J_pos, &J_rot);
  };
  return CostTerm::TaskSpacePoseTimeVarying(
      nx_, nu_, std::move(fn), Q_pos, Q_rot, std::move(ref_fn), Qf_pos, Qf_rot);
}

Vector PinocchioDynamics::GravityTorque(const ConstVectorRef& q) const {
  RequireConfigured(impl_.get());
  detail::CheckSize(q, nq_, "q");
  if (nu_ <= 0) {
    return {};
  }
  std::array<double, 4> qh = {0.0, 0.0, 0.0, 1.0};
  Eigen::Matrix3d R_wb = Eigen::Matrix3d::Identity();
  ExtractNormalizedQ(q, nq_, floating_base_, impl_->q_buf, qh.data(), &R_wb);
  pinocchio::computeGeneralizedGravity(*impl_->model, *impl_->data,
                                       impl_->q_buf);
  return impl_->data->g.tail(nu_);
}

CostTerm PinocchioDynamics::CreateGravityCompCost(const ConstMatrixRef& R,
                                                  bool include_jacobian) const {
  RequireConfigured(impl_.get());
  detail::CheckPositive(nu_, "PinocchioDynamics nu");
  GravityWorkspace ws(impl_->model, nu_, floating_base_);
  auto fn = [ws, include_jacobian](double /*t*/, const ConstVectorRef& x,
                                   VectorRef u_ff, MatrixRef J_uff_x) mutable {
    ws.EvalGravityAndJacobian(x, u_ff, J_uff_x, include_jacobian);
  };
  return CostTerm::FeedforwardControl(nx_, nu_, R, std::move(fn),
                                      include_jacobian);
}

ContinuousOdeFn PinocchioDynamics::AsContinuousOde() const {
  RequireConfigured(impl_.get());
  PinocchioDynamics copy(*this);
  return [copy = std::move(copy)](double t, const ConstVectorRef& x,
                                  const ConstVectorRef& u, VectorRef x_dot) {
    copy.Evaluate(t, x, u, x_dot);
  };
}

LinearizeFn PinocchioDynamics::AsContinuousLinearizer() const {
  RequireConfigured(impl_.get());
  PinocchioDynamics copy(*this);
  return [copy = std::move(copy)](
             double t, const ConstVectorRef& x, const ConstVectorRef& u,
             MatrixRef A, MatrixRef B) { copy.Linearize(t, x, u, A, B); };
}

EvalAndLinearizeFn PinocchioDynamics::AsContinuousEvalAndLinearizer() const {
  RequireConfigured(impl_.get());
  PinocchioDynamics copy(*this);
  return [copy = std::move(copy)](double t, const ConstVectorRef& x,
                                  const ConstVectorRef& u, VectorRef x_dot,
                                  MatrixRef A, MatrixRef B) {
    copy.EvaluateAndLinearize(t, x, u, x_dot, A, B);
  };
}

RK4Integrator PinocchioDynamics::AsRK4Integrator() const {
  return {nx_, nu_, AsContinuousOde(), AsContinuousLinearizer(),
          AsContinuousEvalAndLinearizer()};
}

SemiImplicitEulerIntegrator PinocchioDynamics::AsSemiImplicitEulerIntegrator()
    const {
  return {nq_,
          nv_,
          nu_,
          AsContinuousOde(),
          AsContinuousLinearizer(),
          !floating_base_,
          AsContinuousEvalAndLinearizer()};
}

DiscreteDynamics PinocchioDynamics::AsDiscreteDynamics(
    double dt, int substeps, bool use_semi_implicit) const {
  if (use_semi_implicit) {
    return AsSemiImplicitEulerIntegrator().AsDiscreteDynamics(dt, substeps);
  }
  return AsRK4Integrator().AsDiscreteDynamics(dt, substeps);
}

}  // namespace ct
