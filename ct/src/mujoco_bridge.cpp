#include "ct/mujoco.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unordered_map>

namespace ct {

namespace {

constexpr int kStateSig = mjSTATE_QPOS | mjSTATE_QVEL | mjSTATE_ACT;

using RowMajorMatrix =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

}  // namespace

struct MuJoCoDynamics::Impl {
  struct ModelDeleter {
    void operator()(mjModel* m) const {
      if (m) mj_deleteModel(m);
    }
  };
  struct DataDeleter {
    void operator()(mjData* d) const {
      if (d) mj_deleteData(d);
    }
  };

  struct ThreadWorkspace {
    std::unique_ptr<mjData, DataDeleter> data;
    RowMajorMatrix A_rm;
    RowMajorMatrix B_rm;
    RowMajorMatrix jacp_rm;
    FiniteDiffLinearizer fd;
  };

  std::shared_ptr<mjModel> model;
  mutable std::mutex ws_mtx;
  mutable std::unordered_map<std::thread::id, std::unique_ptr<ThreadWorkspace>>
      workspaces;

  ThreadWorkspace& Workspace() const {
    const auto tid = std::this_thread::get_id();
    std::scoped_lock lock(ws_mtx);
    auto& ptr = workspaces[tid];
    if (!ptr) {
      ptr = std::make_unique<ThreadWorkspace>();
      ptr->data.reset(mj_makeData(model.get()));
      if (!ptr->data) {
        throw std::runtime_error("mj_makeData failed");
      }
      const int ndx = static_cast<int>(2 * model->nv + model->na);
      const int nx = static_cast<int>(model->nq + model->nv + model->na);
      const int nu = static_cast<int>(model->nu);
      ptr->A_rm.resize(ndx, ndx);
      ptr->B_rm.resize(ndx, nu);
      ptr->jacp_rm.resize(3, static_cast<int>(model->nv));
      ptr->fd.Resize(nx, nu, nx);
    }
    return *ptr;
  }

  void InitData() { (void)Workspace(); }
};

MuJoCoDynamics::MuJoCoDynamics(std::shared_ptr<Impl> impl)
    : impl_(std::move(impl)) {
  const mjModel* m = impl_->model.get();
  nq_ = static_cast<int>(m->nq);
  nv_ = static_cast<int>(m->nv);
  na_ = static_cast<int>(m->na);
  nx_ = nq_ + nv_ + na_;
  ndx_ = 2 * nv_ + na_;
  nu_ = static_cast<int>(m->nu);
  timestep_ = m->opt.timestep;
  if (mj_stateSize(m, kStateSig) != nx_) {
    throw std::runtime_error("Unexpected MuJoCo stateSize");
  }
}

MuJoCoDynamics::~MuJoCoDynamics() = default;
MuJoCoDynamics::MuJoCoDynamics(MuJoCoDynamics&&) noexcept = default;
MuJoCoDynamics& MuJoCoDynamics::operator=(MuJoCoDynamics&&) noexcept = default;

MuJoCoDynamics::MuJoCoDynamics(const MuJoCoDynamics& other) { *this = other; }

MuJoCoDynamics& MuJoCoDynamics::operator=(const MuJoCoDynamics& other) {
  if (this == &other) return *this;
  if (!other.impl_) {
    impl_.reset();
    return *this;
  }
  auto new_impl = std::make_shared<Impl>();
  new_impl->model = other.impl_->model;
  new_impl->InitData();
  impl_ = std::move(new_impl);
  nq_ = other.nq_;
  nv_ = other.nv_;
  na_ = other.na_;
  nx_ = other.nx_;
  ndx_ = other.ndx_;
  nu_ = other.nu_;
  timestep_ = other.timestep_;
  return *this;
}

MuJoCoDynamics MuJoCoDynamics::FromXmlString(const std::string& xml) {
  std::array<char, 1024> err{};
  mjSpec* spec = mj_parseXMLString(xml.c_str(), nullptr, err.data(),
                                   static_cast<int>(err.size()));
  if (!spec) {
    throw std::runtime_error(std::string("mj_parseXMLString failed: ") +
                             err.data());
  }
  mjModel* raw_model = mj_compile(spec, nullptr);
  if (!raw_model) {
    std::string msg = mjs_getError(spec) ? mjs_getError(spec) : "unknown";
    mj_deleteSpec(spec);
    throw std::runtime_error("mj_compile failed: " + msg);
  }
  mj_deleteSpec(spec);

  auto impl = std::make_shared<Impl>();
  impl->model = std::shared_ptr<mjModel>(raw_model, Impl::ModelDeleter{});
  impl->InitData();
  return MuJoCoDynamics(std::move(impl));
}

MuJoCoDynamics MuJoCoDynamics::FromXmlPath(const std::string& path) {
  std::array<char, 1024> err{};
  mjModel* raw_model = mj_loadXML(path.c_str(), nullptr, err.data(),
                                  static_cast<int>(err.size()));
  if (!raw_model) {
    throw std::runtime_error(std::string("mj_loadXML failed: ") + err.data());
  }
  auto impl = std::make_shared<Impl>();
  impl->model = std::shared_ptr<mjModel>(raw_model, Impl::ModelDeleter{});
  impl->InitData();
  return MuJoCoDynamics(std::move(impl));
}

MuJoCoDynamics MuJoCoDynamics::FromSpec(mjSpec* spec) {
  if (!spec) {
    throw std::invalid_argument("MuJoCoDynamics::FromSpec: spec is null");
  }
  mjModel* raw_model = mj_compile(spec, nullptr);
  if (!raw_model) {
    const std::string msg = mjs_getError(spec) ? mjs_getError(spec) : "unknown";
    throw std::runtime_error("mj_compile failed: " + msg);
  }
  auto impl = std::make_shared<Impl>();
  impl->model = std::shared_ptr<mjModel>(raw_model, Impl::ModelDeleter{});
  impl->InitData();
  return MuJoCoDynamics(std::move(impl));
}

const mjModel* MuJoCoDynamics::model() const {
  return impl_ ? impl_->model.get() : nullptr;
}
mjData* MuJoCoDynamics::data() {
  return impl_ ? impl_->Workspace().data.get() : nullptr;
}
const mjData* MuJoCoDynamics::data() const {
  return impl_ ? impl_->Workspace().data.get() : nullptr;
}

void MuJoCoDynamics::SetState(const ConstVectorRef& x,
                              const ConstVectorRef& u) {
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  auto& ws = impl_->Workspace();
  mj_setState(impl_->model.get(), ws.data.get(), x.data(), kStateSig);
  std::fill_n(ws.data->qacc_warmstart, nv_, 0.0);
  std::copy_n(u.data(), nu_, ws.data->ctrl);
}

void MuJoCoDynamics::GetState(VectorRef x) const {
  detail::CheckSize(x, nx_, "x");
  auto& ws = impl_->Workspace();
  mj_getState(impl_->model.get(), ws.data.get(), x.data(), kStateSig);
}

void MuJoCoDynamics::Step(double /*t*/, const ConstVectorRef& x,
                          const ConstVectorRef& u, VectorRef x_next,
                          int substeps) {
  detail::CheckPositive(substeps, "substeps");
  auto& ws = impl_->Workspace();
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  mj_setState(impl_->model.get(), ws.data.get(), x.data(), kStateSig);
  std::fill_n(ws.data->qacc_warmstart, nv_, 0.0);
  std::copy_n(u.data(), nu_, ws.data->ctrl);
  for (int s = 0; s < substeps; ++s) {
    mj_step(impl_->model.get(), ws.data.get());
  }
  mj_getState(impl_->model.get(), ws.data.get(), x_next.data(), kStateSig);
}

void MuJoCoDynamics::Linearize(double t, const ConstVectorRef& x,
                               const ConstVectorRef& u, MatrixRef A,
                               MatrixRef B, double eps, bool centered,
                               int substeps) {
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckShape(A, nx_, nx_, "A");
  detail::CheckShape(B, nx_, nu_, "B");
  auto& ws = impl_->Workspace();

  if (substeps == 1 && nq_ == nv_) {
    mj_setState(impl_->model.get(), ws.data.get(), x.data(), kStateSig);
    std::fill_n(ws.data->qacc_warmstart, nv_, 0.0);
    std::copy_n(u.data(), nu_, ws.data->ctrl);
    mjd_transitionFD(impl_->model.get(), ws.data.get(), eps, centered ? 1 : 0,
                     ws.A_rm.data(), ws.B_rm.data(), nullptr, nullptr);
    A = ws.A_rm;
    B = ws.B_rm;
    return;
  }

  ws.fd.set_eps(eps);
  ws.fd.Linearize(
      [this, substeps](double tt, const ConstVectorRef& xx,
                       const ConstVectorRef& uu,
                       VectorRef xn) { Step(tt, xx, uu, xn, substeps); },
      t, x, u, A, B);
}

DiscreteDynamics MuJoCoDynamics::AsDiscreteDynamics(int substeps, double eps) {
  detail::CheckPositive(substeps, "substeps");
  MuJoCoDynamics copy = *this;
  return {nx_, nu_,
          [copy, substeps](double t, const ConstVectorRef& x,
                           const ConstVectorRef& u, VectorRef xn) mutable {
            copy.Step(t, x, u, xn, substeps);
          },
          [copy, substeps, eps](double t, const ConstVectorRef& x,
                                const ConstVectorRef& u, MatrixRef A,
                                MatrixRef B) mutable {
            copy.Linearize(t, x, u, A, B, eps, true, substeps);
          },
          eps};
}

int MuJoCoDynamics::BodyId(const std::string& body_name) const {
  const int id = mj_name2id(impl_->model.get(), mjOBJ_BODY, body_name.c_str());
  if (id < 0) {
    throw std::invalid_argument("Unknown MuJoCo body: " + body_name);
  }
  return id;
}

Vector MuJoCoDynamics::BodyPosition(const ConstVectorRef& q,
                                    int body_id) const {
  detail::CheckSize(q, nq_, "q");
  if (body_id < 0 || body_id >= impl_->model->nbody) {
    throw std::out_of_range("MuJoCo body_id out of range");
  }
  auto& ws = impl_->Workspace();
  std::copy_n(q.data(), nq_, ws.data->qpos);
  mj_kinematics(impl_->model.get(), ws.data.get());
  Vector p(3);
  p << ws.data->xpos[3 * body_id + 0], ws.data->xpos[3 * body_id + 1],
      ws.data->xpos[3 * body_id + 2];
  return p;
}

void MuJoCoDynamics::BodyPositionAndJacobian(const ConstVectorRef& x,
                                             int body_id, VectorRef p,
                                             MatrixRef J_pos) const {
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(p, 3, "p");
  detail::CheckShape(J_pos, 3, nx_, "J_pos");
  if (nq_ != nv_) {
    throw std::logic_error(
        "BodyPositionAndJacobian requires nq == nv (tangent == configuration)");
  }
  if (body_id < 0 || body_id >= impl_->model->nbody) {
    throw std::out_of_range("MuJoCo body_id out of range");
  }
  auto& ws = impl_->Workspace();
  std::copy_n(x.data(), nq_, ws.data->qpos);
  mj_kinematics(impl_->model.get(), ws.data.get());
  mj_comPos(impl_->model.get(), ws.data.get());
  p << ws.data->xpos[3 * body_id + 0], ws.data->xpos[3 * body_id + 1],
      ws.data->xpos[3 * body_id + 2];
  mj_jacBody(impl_->model.get(), ws.data.get(), ws.jacp_rm.data(), nullptr,
             body_id);
  J_pos.setZero();
  J_pos.leftCols(nv_) = ws.jacp_rm;
}

CostTerm MuJoCoDynamics::CreateBodyPositionCost(
    const std::string& body_name, const ConstMatrixRef& Q_pos,
    const ConstVectorRef& p_ref, const ConstMatrixRef& Qf_pos) const {
  const int bid = BodyId(body_name);
  MuJoCoDynamics copy = *this;
  auto fn = [copy, bid](const ConstVectorRef& x, VectorRef p, MatrixRef J_pos) {
    copy.BodyPositionAndJacobian(x, bid, p, J_pos);
  };
  return CostTerm::TaskSpacePosition(nx_, nu_, std::move(fn), Q_pos, p_ref,
                                     Qf_pos);
}

CostTerm MuJoCoDynamics::CreateBodyPositionTimeVaryingCost(
    const std::string& body_name, const ConstMatrixRef& Q_pos,
    CostTerm::TaskPosRefFn ref_fn, const ConstMatrixRef& Qf_pos) const {
  const int bid = BodyId(body_name);
  MuJoCoDynamics copy = *this;
  auto fn = [copy, bid](const ConstVectorRef& x, VectorRef p, MatrixRef J_pos) {
    copy.BodyPositionAndJacobian(x, bid, p, J_pos);
  };
  return CostTerm::TaskSpacePositionTimeVarying(nx_, nu_, std::move(fn), Q_pos,
                                                std::move(ref_fn), Qf_pos);
}

Vector MuJoCoDynamics::GravityBias(const ConstVectorRef& q) const {
  detail::CheckSize(q, nq_, "q");
  auto& ws = impl_->Workspace();
  std::copy_n(q.data(), nq_, ws.data->qpos);
  std::fill_n(ws.data->qvel, nv_, 0.0);
  mj_forward(impl_->model.get(), ws.data.get());
  Vector bias(nv_);
  std::copy_n(ws.data->qfrc_bias, nv_, bias.data());
  return bias;
}

int MuJoCoDynamics::ContactCount() const {
  return impl_ ? impl_->Workspace().data->ncon : 0;
}

bool MuJoCoDynamics::HasGeomContact(const std::string& geom_a,
                                    const std::string& geom_b) const {
  const int ga = mj_name2id(impl_->model.get(), mjOBJ_GEOM, geom_a.c_str());
  const int gb = mj_name2id(impl_->model.get(), mjOBJ_GEOM, geom_b.c_str());
  if (ga < 0 || gb < 0) return false;
  const mjData* d = impl_->Workspace().data.get();
  for (int c = 0; c < d->ncon; ++c) {
    const int g1 = d->contact[c].geom1;
    const int g2 = d->contact[c].geom2;
    if ((g1 == ga && g2 == gb) || (g1 == gb && g2 == ga)) return true;
  }
  return false;
}

bool MuJoCoDynamics::HasAnyGeomContact(const std::string& geom_name) const {
  const int g = mj_name2id(impl_->model.get(), mjOBJ_GEOM, geom_name.c_str());
  if (g < 0) return false;
  const mjData* d = impl_->Workspace().data.get();
  for (int c = 0; c < d->ncon; ++c) {
    if (d->contact[c].geom1 == g || d->contact[c].geom2 == g) return true;
  }
  return false;
}

}  // namespace ct
