#include "ct/mujoco.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <utility>

namespace ct {

namespace {

constexpr int kStateSig = mjSTATE_QPOS | mjSTATE_QVEL | mjSTATE_ACT;

using RowMajorMatrix =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

std::atomic<std::uint64_t> g_next_mj_store_id{1};
std::once_flag g_mj_warning_once;

void SilenceMujocoWarning(const char* /*msg*/) {}

// Suppresses MuJoCo C stdout/stderr chatter during divergent search trials.
void EnsureMujocoWarningHook() {
  std::call_once(g_mj_warning_once,
                 []() { mju_user_warning = &SilenceMujocoWarning; });
}

void MapQuatTangentCols(const double* q_wxyz, const RowMajorMatrix& jac_v,
                        int dadr, int qadr, MatrixRef J_out) {
  const double qw = q_wxyz[0];
  const double qx = q_wxyz[1];
  const double qy = q_wxyz[2];
  const double qz = q_wxyz[3];
  const double qn2 = std::max(qw * qw + qx * qx + qy * qy + qz * qz, 1e-24);
  const double scale = 2.0 / qn2;
  // Maps Euclidean d(qw, qx, qy, qz) to MuJoCo body-frame tangent angles.
  Eigen::Matrix<double, 3, 4> H_mj;
  H_mj << -qx, qw, qz, -qy, -qy, -qz, qw, qx, -qz, qy, -qx, qw;
  J_out.block<3, 4>(0, qadr).noalias() =
      jac_v.block<3, 3>(0, dadr) * (scale * H_mj);
}

void MapVelJacobianToQpos(const mjModel* m, const double* qpos,
                          const RowMajorMatrix& jac_v, MatrixRef J_out) {
  J_out.setZero();
  if (m->nq == m->nv) {
    J_out.leftCols(m->nv) = jac_v;
    return;
  }
  for (int j = 0; j < m->njnt; ++j) {
    const int jtype = m->jnt_type[j];
    const int qadr = m->jnt_qposadr[j];
    const int dadr = m->jnt_dofadr[j];
    if (jtype == mjJNT_HINGE || jtype == mjJNT_SLIDE) {
      J_out.col(qadr) = jac_v.col(dadr);
    } else if (jtype == mjJNT_BALL) {
      MapQuatTangentCols(qpos + qadr, jac_v, dadr, qadr, J_out);
    } else if (jtype == mjJNT_FREE) {
      J_out.block<3, 3>(0, qadr) = jac_v.block<3, 3>(0, dadr);
      MapQuatTangentCols(qpos + qadr + 3, jac_v, dadr + 3, qadr + 3, J_out);
    }
  }
}

void ReadWorldFrameKinematics(const mjData* d, bool is_site, int id,
                              VectorRef p, MatrixRef* R_out) {
  const mjtNum* pos_ptr = is_site ? d->site_xpos : d->xpos;
  p << pos_ptr[3 * id + 0], pos_ptr[3 * id + 1], pos_ptr[3 * id + 2];
  if (R_out) {
    const mjtNum* mat_ptr = is_site ? d->site_xmat : d->xmat;
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> r_rm(
        mat_ptr + 9 * static_cast<std::ptrdiff_t>(id));
    *R_out = r_rm;
  }
}

std::string ObjNameOrFallback(const mjModel* m, mjtObj obj_type, int idx,
                              const char* prefix) {
  const char* name = mj_id2name(m, obj_type, idx);
  if (name && name[0] != '\0') {
    return {name};
  }
  return std::string(prefix) + "_" + std::to_string(idx);
}

std::vector<std::string> ExtractObjNames(const mjModel* m, mjtObj obj_type,
                                         int count, const char* prefix) {
  std::vector<std::string> out;
  out.reserve(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    out.push_back(ObjNameOrFallback(m, obj_type, i, prefix));
  }
  return out;
}

Vector ExtractPositionLimits(const mjModel* m, bool upper) {
  const double inf = std::numeric_limits<double>::infinity();
  Vector lim = Vector::Constant(static_cast<int>(m->nq), upper ? inf : -inf);
  const int offset = upper ? 1 : 0;
  for (int j = 0; j < m->njnt; ++j) {
    const int jtype = m->jnt_type[j];
    if ((jtype == mjJNT_HINGE || jtype == mjJNT_SLIDE) && m->jnt_limited[j]) {
      lim(m->jnt_qposadr[j]) = m->jnt_range[2 * j + offset];
    }
  }
  return lim;
}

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
    std::unique_ptr<mjData, DataDeleter> query_data;
    RowMajorMatrix A_rm;
    RowMajorMatrix B_rm;
    RowMajorMatrix jacp_rm;
    RowMajorMatrix jacr_rm;
    FiniteDiffLinearizer fd;
    Vector x_pert;
    Vector y_plus;
    Vector y_minus;
  };

  struct WorkspaceStore {
    std::mutex mtx;
    std::unordered_map<std::thread::id, std::shared_ptr<ThreadWorkspace>>
        by_tid;
  };

  // Declared before `store` so `store` (owning mjData) is destroyed before
  // `model`.
  std::shared_ptr<mjModel> model;
  std::uint64_t store_id =
      g_next_mj_store_id.fetch_add(1, std::memory_order_relaxed);
  std::shared_ptr<WorkspaceStore> store = std::make_shared<WorkspaceStore>();

  [[nodiscard]] ThreadWorkspace& Workspace() const {
    struct LocalEntry {
      std::weak_ptr<WorkspaceStore> store_ref;
      std::weak_ptr<ThreadWorkspace> ws_ref;
    };
    struct ThreadLocalCache {
      std::thread::id tid = std::this_thread::get_id();
      std::unordered_map<std::uint64_t, LocalEntry> entries;
      ~ThreadLocalCache() {
        for (auto& kv : entries) {
          if (auto s = kv.second.store_ref.lock()) {
            std::scoped_lock lock(s->mtx);
            s->by_tid.erase(tid);
          }
        }
      }
    };

    thread_local ThreadLocalCache tlc;
    if (auto it = tlc.entries.find(store_id); it != tlc.entries.end()) {
      if (auto ws = it->second.ws_ref.lock()) {
        return *ws;
      }
    }

    if (tlc.entries.size() > 64) {
      for (auto it = tlc.entries.begin(); it != tlc.entries.end();) {
        if (it->second.store_ref.expired()) {
          it = tlc.entries.erase(it);
        } else {
          ++it;
        }
      }
    }

    std::shared_ptr<ThreadWorkspace> ws;
    {
      std::scoped_lock lock(store->mtx);
      auto& slot = store->by_tid[tlc.tid];
      if (!slot) {
        auto fresh = std::make_shared<ThreadWorkspace>();
        fresh->data.reset(mj_makeData(model.get()));
        fresh->query_data.reset(mj_makeData(model.get()));
        if (!fresh->data || !fresh->query_data) {
          throw std::runtime_error("mj_makeData failed");
        }
        const int ndx = static_cast<int>(2 * model->nv + model->na);
        const int nx = static_cast<int>(model->nq + model->nv + model->na);
        const int nu = static_cast<int>(model->nu);
        fresh->A_rm.resize(ndx, ndx);
        fresh->B_rm.resize(ndx, nu);
        fresh->jacp_rm.resize(3, static_cast<int>(model->nv));
        fresh->jacr_rm.resize(3, static_cast<int>(model->nv));
        if (nu > 0) {
          fresh->fd.Resize(nx, nu, nx);
        } else {
          fresh->x_pert.resize(nx);
          fresh->y_plus.resize(nx);
          fresh->y_minus.resize(nx);
        }
        slot = std::move(fresh);
      }
      ws = slot;
    }
    tlc.entries[store_id] = LocalEntry{.store_ref = store, .ws_ref = ws};
    return *ws;
  }

  void InitData() { (void)Workspace(); }
};

MuJoCoDynamics::MuJoCoDynamics(std::shared_ptr<Impl> impl)
    : impl_(std::move(impl)) {
  EnsureMujocoWarningHook();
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

MuJoCoDynamics::MuJoCoDynamics(MuJoCoDynamics&& other) noexcept
    : impl_(std::move(other.impl_)),
      nq_(other.nq_),
      nv_(other.nv_),
      na_(other.na_),
      nx_(other.nx_),
      ndx_(other.ndx_),
      nu_(other.nu_),
      timestep_(other.timestep_) {
  other.nx_ = 0;
  other.ndx_ = 0;
  other.nu_ = 0;
  other.nq_ = 0;
  other.nv_ = 0;
  other.na_ = 0;
  other.timestep_ = 0.0;
}

MuJoCoDynamics& MuJoCoDynamics::operator=(MuJoCoDynamics&& other) noexcept {
  if (this == &other) return *this;
  impl_ = std::move(other.impl_);
  nx_ = other.nx_;
  ndx_ = other.ndx_;
  nu_ = other.nu_;
  nq_ = other.nq_;
  nv_ = other.nv_;
  na_ = other.na_;
  timestep_ = other.timestep_;
  other.nx_ = 0;
  other.ndx_ = 0;
  other.nu_ = 0;
  other.nq_ = 0;
  other.nv_ = 0;
  other.na_ = 0;
  other.timestep_ = 0.0;
  return *this;
}

MuJoCoDynamics::MuJoCoDynamics(const MuJoCoDynamics& other) { *this = other; }

MuJoCoDynamics& MuJoCoDynamics::operator=(const MuJoCoDynamics& other) {
  if (this == &other) return *this;
  if (!other.impl_ || !other.impl_->model) {
    impl_.reset();
    nq_ = 0;
    nv_ = 0;
    na_ = 0;
    nx_ = 0;
    ndx_ = 0;
    nu_ = 0;
    timestep_ = 0.0;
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
  EnsureMujocoWarningHook();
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

  std::shared_ptr<mjModel> model(raw_model, Impl::ModelDeleter{});
  auto impl = std::make_shared<Impl>();
  impl->model = std::move(model);
  impl->InitData();
  return MuJoCoDynamics(std::move(impl));
}

MuJoCoDynamics MuJoCoDynamics::FromXmlPath(const std::string& path) {
  EnsureMujocoWarningHook();
  std::array<char, 1024> err{};
  mjModel* raw_model = mj_loadXML(path.c_str(), nullptr, err.data(),
                                  static_cast<int>(err.size()));
  if (!raw_model) {
    throw std::runtime_error(std::string("mj_loadXML failed: ") + err.data());
  }
  std::shared_ptr<mjModel> model(raw_model, Impl::ModelDeleter{});
  auto impl = std::make_shared<Impl>();
  impl->model = std::move(model);
  impl->InitData();
  return MuJoCoDynamics(std::move(impl));
}

MuJoCoDynamics MuJoCoDynamics::FromSpec(mjSpec* spec) {
  EnsureMujocoWarningHook();
  if (!spec) {
    throw std::invalid_argument("MuJoCoDynamics::FromSpec: spec is null");
  }
  mjModel* raw_model = mj_compile(spec, nullptr);
  if (!raw_model) {
    const std::string msg = mjs_getError(spec) ? mjs_getError(spec) : "unknown";
    throw std::runtime_error("mj_compile failed: " + msg);
  }
  std::shared_ptr<mjModel> model(raw_model, Impl::ModelDeleter{});
  auto impl = std::make_shared<Impl>();
  impl->model = std::move(model);
  impl->InitData();
  return MuJoCoDynamics(std::move(impl));
}

const mjModel* MuJoCoDynamics::model() const {
  return impl_ ? impl_->model.get() : nullptr;
}
mjData* MuJoCoDynamics::data() {
  return (impl_ && impl_->model) ? impl_->Workspace().data.get() : nullptr;
}
const mjData* MuJoCoDynamics::data() const {
  return (impl_ && impl_->model) ? impl_->Workspace().data.get() : nullptr;
}

void MuJoCoDynamics::SetState(const ConstVectorRef& x,
                              const ConstVectorRef& u) {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  auto& ws = impl_->Workspace();
  mj_setState(impl_->model.get(), ws.data.get(), x.data(), kStateSig);
  std::fill_n(ws.data->qacc_warmstart, nv_, 0.0);
  if (nu_ > 0) {
    std::copy_n(u.data(), nu_, ws.data->ctrl);
  }
}

void MuJoCoDynamics::GetState(VectorRef x) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  auto& ws = impl_->Workspace();
  mj_getState(impl_->model.get(), ws.data.get(), x.data(), kStateSig);
}

void MuJoCoDynamics::Step(double t, const ConstVectorRef& x,
                          const ConstVectorRef& u, VectorRef x_next,
                          int substeps) {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckPositive(substeps, "substeps");
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckSize(x_next, nx_, "x_next");
  constexpr double kMaxSafeAbs = 1e8;
  if (!x.allFinite() || !u.allFinite() ||
      x.cwiseAbs().maxCoeff() > kMaxSafeAbs ||
      (nu_ > 0 && u.cwiseAbs().maxCoeff() > kMaxSafeAbs)) {
    x_next.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  auto& ws = impl_->Workspace();
  mj_setState(impl_->model.get(), ws.data.get(), x.data(), kStateSig);
  if (nq_ != nv_) {
    mj_normalizeQuat(impl_->model.get(), ws.data->qpos);
  }
  if (std::isfinite(t)) {
    ws.data->time = t;
  }
  std::fill_n(ws.data->qacc_warmstart, nv_, 0.0);
  if (nu_ > 0) {
    std::copy_n(u.data(), nu_, ws.data->ctrl);
  }
  for (int s = 0; s < substeps; ++s) {
    mj_step(impl_->model.get(), ws.data.get());
  }
  mj_getState(impl_->model.get(), ws.data.get(), x_next.data(), kStateSig);
  if (!x_next.allFinite()) {
    x_next.setConstant(std::numeric_limits<double>::quiet_NaN());
  }
}

void MuJoCoDynamics::Linearize(double t, const ConstVectorRef& x,
                               const ConstVectorRef& u, MatrixRef A,
                               MatrixRef B, double eps, bool centered,
                               int substeps) {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckPositive(substeps, "substeps");
  if (!std::isfinite(eps) || eps <= 0.0) {
    throw std::invalid_argument(
        "MuJoCoDynamics::Linearize: eps must be finite and > 0");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckShape(A, nx_, nx_, "A");
  detail::CheckShape(B, nx_, nu_, "B");
  if (!x.allFinite() || !u.allFinite()) {
    A.setConstant(std::numeric_limits<double>::quiet_NaN());
    B.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  auto& ws = impl_->Workspace();

  const mjModel* m = impl_->model.get();
  const bool can_transition_fd =
      (substeps == 1 && nq_ == nv_ && m->opt.integrator != mjINT_RK4 &&
       m->nhistory == 0 && !(m->opt.enableflags & mjENBL_SLEEP));
  if (can_transition_fd) {
    mj_setState(m, ws.data.get(), x.data(), kStateSig);
    if (std::isfinite(t)) {
      ws.data->time = t;
    }
    std::fill_n(ws.data->qacc_warmstart, nv_, 0.0);
    if (nu_ > 0) {
      std::copy_n(u.data(), nu_, ws.data->ctrl);
    }
    mjd_transitionFD(m, ws.data.get(), eps, centered ? 1 : 0, ws.A_rm.data(),
                     ws.B_rm.data(), nullptr, nullptr);
    A = ws.A_rm;
    B = ws.B_rm;
    return;
  }

  if (nu_ > 0) {
    ws.fd.set_scheme(centered ? FiniteDiffLinearizer::Scheme::kCentral
                              : FiniteDiffLinearizer::Scheme::kForward);
    ws.fd.set_eps(eps);
    ws.fd.Linearize(
        [this, substeps](double tt, const ConstVectorRef& xx,
                         const ConstVectorRef& uu,
                         VectorRef xn) { Step(tt, xx, uu, xn, substeps); },
        t, x, u, A, B);
  } else {
    ws.x_pert = x;
    if (!centered) {
      Step(t, x, u, ws.y_minus, substeps);
    }
    for (int j = 0; j < nx_; ++j) {
      const double h = eps * std::max(1.0, std::abs(x(j)));
      ws.x_pert(j) = x(j) + h;
      Step(t, ws.x_pert, u, ws.y_plus, substeps);
      if (centered) {
        ws.x_pert(j) = x(j) - h;
        Step(t, ws.x_pert, u, ws.y_minus, substeps);
        A.col(j).noalias() = (ws.y_plus - ws.y_minus) / (2.0 * h);
      } else {
        A.col(j).noalias() = (ws.y_plus - ws.y_minus) / h;
      }
      ws.x_pert(j) = x(j);
    }
  }
}

DiscreteDynamics MuJoCoDynamics::AsDiscreteDynamics(int substeps, double eps) {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckPositive(substeps, "substeps");
  if (!std::isfinite(eps) || eps <= 0.0) {
    throw std::invalid_argument(
        "MuJoCoDynamics::AsDiscreteDynamics: eps must be finite and > 0");
  }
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

double MuJoCoDynamics::TotalMass() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const mjModel* m = impl_->model.get();
  double mass = 0.0;
  for (int i = 1; i < m->nbody; ++i) {
    mass += m->body_mass[i];
  }
  return mass;
}

Vector MuJoCoDynamics::Qpos0() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  Vector q0(nq_);
  std::copy_n(impl_->model->qpos0, nq_, q0.data());
  return q0;
}

int MuJoCoDynamics::BodyId(const std::string& body_name) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const int id = mj_name2id(impl_->model.get(), mjOBJ_BODY, body_name.c_str());
  if (id < 0) {
    throw std::invalid_argument("Unknown MuJoCo body: " + body_name);
  }
  return id;
}

int MuJoCoDynamics::SiteId(const std::string& site_name) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const int id = mj_name2id(impl_->model.get(), mjOBJ_SITE, site_name.c_str());
  if (id < 0) {
    throw std::invalid_argument("Unknown MuJoCo site: " + site_name);
  }
  return id;
}

Vector MuJoCoDynamics::BodyPosition(const ConstVectorRef& q,
                                    int body_id) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(q, nq_, "q");
  if (body_id < 0 || body_id >= impl_->model->nbody) {
    throw std::out_of_range("MuJoCo body_id out of range");
  }
  auto& ws = impl_->Workspace();
  std::copy_n(q.data(), nq_, ws.query_data->qpos);
  if (nq_ != nv_) {
    mj_normalizeQuat(impl_->model.get(), ws.query_data->qpos);
  }
  mj_kinematics(impl_->model.get(), ws.query_data.get());
  Vector p(3);
  ReadWorldFrameKinematics(ws.query_data.get(), false, body_id, VectorRef(p),
                           nullptr);
  return p;
}

void MuJoCoDynamics::BodyPose(const ConstVectorRef& q, int body_id, VectorRef p,
                              MatrixRef R) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(q, nq_, "q");
  detail::CheckSize(p, 3, "p");
  detail::CheckShape(R, 3, 3, "R");
  if (body_id < 0 || body_id >= impl_->model->nbody) {
    throw std::out_of_range("MuJoCo body_id out of range");
  }
  auto& ws = impl_->Workspace();
  std::copy_n(q.data(), nq_, ws.query_data->qpos);
  if (nq_ != nv_) {
    mj_normalizeQuat(impl_->model.get(), ws.query_data->qpos);
  }
  mj_kinematics(impl_->model.get(), ws.query_data.get());
  ReadWorldFrameKinematics(ws.query_data.get(), false, body_id, p, &R);
}

Vector MuJoCoDynamics::SitePosition(const ConstVectorRef& q,
                                    int site_id) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(q, nq_, "q");
  if (site_id < 0 || site_id >= impl_->model->nsite) {
    throw std::out_of_range("MuJoCo site_id out of range");
  }
  auto& ws = impl_->Workspace();
  std::copy_n(q.data(), nq_, ws.query_data->qpos);
  if (nq_ != nv_) {
    mj_normalizeQuat(impl_->model.get(), ws.query_data->qpos);
  }
  mj_kinematics(impl_->model.get(), ws.query_data.get());
  Vector p(3);
  ReadWorldFrameKinematics(ws.query_data.get(), true, site_id, VectorRef(p),
                           nullptr);
  return p;
}

void MuJoCoDynamics::BodyPositionAndJacobian(const ConstVectorRef& x,
                                             int body_id, VectorRef p,
                                             MatrixRef J_pos) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(p, 3, "p");
  detail::CheckShape(J_pos, 3, nx_, "J_pos");
  if (body_id < 0 || body_id >= impl_->model->nbody) {
    throw std::out_of_range("MuJoCo body_id out of range");
  }
  auto& ws = impl_->Workspace();
  std::copy_n(x.data(), nq_, ws.query_data->qpos);
  if (nq_ != nv_) {
    mj_normalizeQuat(impl_->model.get(), ws.query_data->qpos);
  }
  mj_kinematics(impl_->model.get(), ws.query_data.get());
  mj_comPos(impl_->model.get(), ws.query_data.get());
  ReadWorldFrameKinematics(ws.query_data.get(), false, body_id, p, nullptr);
  mj_jacBody(impl_->model.get(), ws.query_data.get(), ws.jacp_rm.data(),
             nullptr, body_id);
  MapVelJacobianToQpos(impl_->model.get(), x.data(), ws.jacp_rm, J_pos);
}

void MuJoCoDynamics::BodyPoseAndJacobian(const ConstVectorRef& x, int body_id,
                                         VectorRef p, MatrixRef R,
                                         MatrixRef J_pos,
                                         MatrixRef J_rot) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(p, 3, "p");
  detail::CheckShape(R, 3, 3, "R");
  detail::CheckShape(J_pos, 3, nx_, "J_pos");
  detail::CheckShape(J_rot, 3, nx_, "J_rot");
  if (body_id < 0 || body_id >= impl_->model->nbody) {
    throw std::out_of_range("MuJoCo body_id out of range");
  }
  auto& ws = impl_->Workspace();
  std::copy_n(x.data(), nq_, ws.query_data->qpos);
  if (nq_ != nv_) {
    mj_normalizeQuat(impl_->model.get(), ws.query_data->qpos);
  }
  mj_kinematics(impl_->model.get(), ws.query_data.get());
  mj_comPos(impl_->model.get(), ws.query_data.get());
  ReadWorldFrameKinematics(ws.query_data.get(), false, body_id, p, &R);
  mj_jacBody(impl_->model.get(), ws.query_data.get(), ws.jacp_rm.data(),
             ws.jacr_rm.data(), body_id);
  MapVelJacobianToQpos(impl_->model.get(), x.data(), ws.jacp_rm, J_pos);
  MapVelJacobianToQpos(impl_->model.get(), x.data(), ws.jacr_rm, J_rot);
}

void MuJoCoDynamics::SitePositionAndJacobian(const ConstVectorRef& x,
                                             int site_id, VectorRef p,
                                             MatrixRef J_pos) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(p, 3, "p");
  detail::CheckShape(J_pos, 3, nx_, "J_pos");
  if (site_id < 0 || site_id >= impl_->model->nsite) {
    throw std::out_of_range("MuJoCo site_id out of range");
  }
  auto& ws = impl_->Workspace();
  std::copy_n(x.data(), nq_, ws.query_data->qpos);
  if (nq_ != nv_) {
    mj_normalizeQuat(impl_->model.get(), ws.query_data->qpos);
  }
  mj_kinematics(impl_->model.get(), ws.query_data.get());
  mj_comPos(impl_->model.get(), ws.query_data.get());
  ReadWorldFrameKinematics(ws.query_data.get(), true, site_id, p, nullptr);
  mj_jacSite(impl_->model.get(), ws.query_data.get(), ws.jacp_rm.data(),
             nullptr, site_id);
  MapVelJacobianToQpos(impl_->model.get(), x.data(), ws.jacp_rm, J_pos);
}

CostTerm MuJoCoDynamics::CreateBodyPositionCost(
    const std::string& body_name, const ConstMatrixRef& Q_pos,
    const ConstVectorRef& p_ref, const ConstMatrixRef& Qf_pos) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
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
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const int bid = BodyId(body_name);
  MuJoCoDynamics copy = *this;
  auto fn = [copy, bid](const ConstVectorRef& x, VectorRef p, MatrixRef J_pos) {
    copy.BodyPositionAndJacobian(x, bid, p, J_pos);
  };
  return CostTerm::TaskSpacePositionTimeVarying(nx_, nu_, std::move(fn), Q_pos,
                                                std::move(ref_fn), Qf_pos);
}

CostTerm MuJoCoDynamics::CreateBodyPoseCost(
    const std::string& body_name, const ConstMatrixRef& Q_pos,
    const ConstMatrixRef& Q_rot, const ConstVectorRef& p_ref,
    const ConstMatrixRef& R_ref, const ConstMatrixRef& Qf_pos,
    const ConstMatrixRef& Qf_rot) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const int bid = BodyId(body_name);
  MuJoCoDynamics copy = *this;
  auto fn = [copy, bid](const ConstVectorRef& x, VectorRef p, MatrixRef R,
                        MatrixRef J_pos, MatrixRef J_rot) {
    copy.BodyPoseAndJacobian(x, bid, p, R, J_pos, J_rot);
  };
  return CostTerm::TaskSpacePose(nx_, nu_, std::move(fn), Q_pos, Q_rot, p_ref,
                                 R_ref, Qf_pos, Qf_rot);
}

CostTerm MuJoCoDynamics::CreateBodyPoseTimeVaryingCost(
    const std::string& body_name, const ConstMatrixRef& Q_pos,
    const ConstMatrixRef& Q_rot, CostTerm::TaskPoseRefFn ref_fn,
    const ConstMatrixRef& Qf_pos, const ConstMatrixRef& Qf_rot) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const int bid = BodyId(body_name);
  MuJoCoDynamics copy = *this;
  auto fn = [copy, bid](const ConstVectorRef& x, VectorRef p, MatrixRef R,
                        MatrixRef J_pos, MatrixRef J_rot) {
    copy.BodyPoseAndJacobian(x, bid, p, R, J_pos, J_rot);
  };
  return CostTerm::TaskSpacePoseTimeVarying(
      nx_, nu_, std::move(fn), Q_pos, Q_rot, std::move(ref_fn), Qf_pos, Qf_rot);
}

CostTerm MuJoCoDynamics::CreateSitePositionCost(
    const std::string& site_name, const ConstMatrixRef& Q_pos,
    const ConstVectorRef& p_ref, const ConstMatrixRef& Qf_pos) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const int sid = SiteId(site_name);
  MuJoCoDynamics copy = *this;
  auto fn = [copy, sid](const ConstVectorRef& x, VectorRef p, MatrixRef J_pos) {
    copy.SitePositionAndJacobian(x, sid, p, J_pos);
  };
  return CostTerm::TaskSpacePosition(nx_, nu_, std::move(fn), Q_pos, p_ref,
                                     Qf_pos);
}

CostTerm MuJoCoDynamics::CreateSitePositionTimeVaryingCost(
    const std::string& site_name, const ConstMatrixRef& Q_pos,
    CostTerm::TaskPosRefFn ref_fn, const ConstMatrixRef& Qf_pos) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const int sid = SiteId(site_name);
  MuJoCoDynamics copy = *this;
  auto fn = [copy, sid](const ConstVectorRef& x, VectorRef p, MatrixRef J_pos) {
    copy.SitePositionAndJacobian(x, sid, p, J_pos);
  };
  return CostTerm::TaskSpacePositionTimeVarying(nx_, nu_, std::move(fn), Q_pos,
                                                std::move(ref_fn), Qf_pos);
}

Vector MuJoCoDynamics::GravityBias(const ConstVectorRef& q) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(q, nq_, "q");
  auto& ws = impl_->Workspace();
  std::copy_n(q.data(), nq_, ws.query_data->qpos);
  if (nq_ != nv_) {
    mj_normalizeQuat(impl_->model.get(), ws.query_data->qpos);
  }
  std::fill_n(ws.query_data->qvel, nv_, 0.0);
  mj_forward(impl_->model.get(), ws.query_data.get());
  Vector bias(nv_);
  std::copy_n(ws.query_data->qfrc_bias, nv_, bias.data());
  return bias;
}

Matrix MuJoCoDynamics::ActuatorMomentMatrix(const ConstVectorRef& q) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(q, nq_, "q");
  auto& ws = impl_->Workspace();
  const mjModel* m = impl_->model.get();
  mjData* d = ws.query_data.get();
  std::copy_n(q.data(), nq_, d->qpos);
  if (nq_ != nv_) {
    mj_normalizeQuat(m, d->qpos);
  }
  std::fill_n(d->qvel, nv_, 0.0);
  mj_forward(m, d);
  Matrix M_act = Matrix::Zero(nu_, nv_);
  for (int i = 0; i < nu_; ++i) {
    const int nnz = d->moment_rownnz[i];
    const int adr = d->moment_rowadr[i];
    for (int k = 0; k < nnz; ++k) {
      const int col = d->moment_colind[adr + k];
      M_act(i, col) = d->actuator_moment[adr + k];
    }
  }
  return M_act;
}

Matrix MuJoCoDynamics::ActuatorCtrlRanges() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const mjModel* m = impl_->model.get();
  Matrix ranges(nu_, 2);
  const double inf = std::numeric_limits<double>::infinity();
  for (int i = 0; i < nu_; ++i) {
    if (m->actuator_ctrllimited[i] != 0) {
      ranges(i, 0) = m->actuator_ctrlrange[2 * i + 0];
      ranges(i, 1) = m->actuator_ctrlrange[2 * i + 1];
    } else {
      ranges(i, 0) = -inf;
      ranges(i, 1) = inf;
    }
  }
  return ranges;
}

Vector MuJoCoDynamics::LowerPositionLimits() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  return ExtractPositionLimits(impl_->model.get(), false);
}

Vector MuJoCoDynamics::UpperPositionLimits() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  return ExtractPositionLimits(impl_->model.get(), true);
}

Matrix MuJoCoDynamics::BodyPositions(const ConstVectorRef& q) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  detail::CheckSize(q, nq_, "q");
  auto& ws = impl_->Workspace();
  const mjModel* m = impl_->model.get();
  std::copy_n(q.data(), nq_, ws.query_data->qpos);
  if (nq_ != nv_) {
    mj_normalizeQuat(m, ws.query_data->qpos);
  }
  mj_kinematics(m, ws.query_data.get());
  Matrix pos(m->nbody, 3);
  for (int i = 0; i < m->nbody; ++i) {
    pos(i, 0) = ws.query_data->xpos[3 * i + 0];
    pos(i, 1) = ws.query_data->xpos[3 * i + 1];
    pos(i, 2) = ws.query_data->xpos[3 * i + 2];
  }
  return pos;
}

std::vector<std::string> MuJoCoDynamics::BodyNames() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  return ExtractObjNames(impl_->model.get(), mjOBJ_BODY,
                         static_cast<int>(impl_->model->nbody), "body");
}

std::vector<std::string> MuJoCoDynamics::SiteNames() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  return ExtractObjNames(impl_->model.get(), mjOBJ_SITE,
                         static_cast<int>(impl_->model->nsite), "site");
}

std::vector<std::string> MuJoCoDynamics::JointNames() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  return ExtractObjNames(impl_->model.get(), mjOBJ_JOINT,
                         static_cast<int>(impl_->model->njnt), "joint");
}

std::vector<std::string> MuJoCoDynamics::ActuatorNames() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  return ExtractObjNames(impl_->model.get(), mjOBJ_ACTUATOR,
                         static_cast<int>(impl_->model->nu), "actuator");
}

int MuJoCoDynamics::ContactCount() const {
  return (impl_ && impl_->model) ? impl_->Workspace().data->ncon : 0;
}

std::vector<MuJoCoContactInfo> MuJoCoDynamics::ContactDetails() const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const mjModel* m = impl_->model.get();
  const mjData* d = impl_->Workspace().data.get();
  std::vector<MuJoCoContactInfo> out;
  out.reserve(static_cast<std::size_t>(d->ncon));
  for (int c = 0; c < d->ncon; ++c) {
    const mjContact& con = d->contact[c];
    std::array<mjtNum, 6> cf{};
    mj_contactForce(m, d, c, cf.data());
    MuJoCoContactInfo info;
    info.geom1 = ObjNameOrFallback(m, mjOBJ_GEOM, con.geom1, "geom");
    info.geom2 = ObjNameOrFallback(m, mjOBJ_GEOM, con.geom2, "geom");
    info.body1 =
        ObjNameOrFallback(m, mjOBJ_BODY, m->geom_bodyid[con.geom1], "body");
    info.body2 =
        ObjNameOrFallback(m, mjOBJ_BODY, m->geom_bodyid[con.geom2], "body");
    info.pos = {con.pos[0], con.pos[1], con.pos[2]};
    for (int k = 0; k < 3; ++k) {
      info.force_world[static_cast<std::size_t>(k)] = cf[0] * con.frame[k] +
                                                      cf[1] * con.frame[3 + k] +
                                                      cf[2] * con.frame[6 + k];
    }
    info.dist = con.dist;
    out.push_back(std::move(info));
  }
  return out;
}

bool MuJoCoDynamics::HasGeomContact(const std::string& geom_a,
                                    const std::string& geom_b) const {
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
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
  if (!impl_ || !impl_->model) {
    throw std::logic_error("MuJoCoDynamics is unconfigured");
  }
  const int g = mj_name2id(impl_->model.get(), mjOBJ_GEOM, geom_name.c_str());
  if (g < 0) return false;
  const mjData* d = impl_->Workspace().data.get();
  for (int c = 0; c < d->ncon; ++c) {
    if (d->contact[c].geom1 == g || d->contact[c].geom2 == g) return true;
  }
  return false;
}

}  // namespace ct
