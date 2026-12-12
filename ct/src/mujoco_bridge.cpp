#include "ct/mujoco.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <stdexcept>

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

  std::shared_ptr<mjModel> model;
  std::unique_ptr<mjData, DataDeleter> data;
  RowMajorMatrix A_rm;
  RowMajorMatrix B_rm;
  FiniteDiffLinearizer fd;

  void InitData() {
    data.reset(mj_makeData(model.get()));
    if (!data) {
      throw std::runtime_error("mj_makeData failed");
    }
    const int ndx = 2 * model->nv + model->na;
    const int nx = model->nq + model->nv + model->na;
    A_rm.resize(ndx, ndx);
    B_rm.resize(ndx, model->nu);
    fd.Resize(nx, model->nu, nx);
  }
};

MuJoCoDynamics::MuJoCoDynamics(std::shared_ptr<Impl> impl)
    : impl_(std::move(impl)) {
  const mjModel* m = impl_->model.get();
  nq_ = m->nq;
  nv_ = m->nv;
  na_ = m->na;
  nx_ = nq_ + nv_ + na_;
  ndx_ = 2 * nv_ + na_;
  nu_ = m->nu;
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
  char err[1024] = {0};
  mjSpec* spec = mj_parseXMLString(xml.c_str(), nullptr, err, sizeof(err));
  if (!spec) {
    throw std::runtime_error(std::string("mj_parseXMLString failed: ") + err);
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
  char err[1024] = {0};
  mjModel* raw_model = mj_loadXML(path.c_str(), nullptr, err, sizeof(err));
  if (!raw_model) {
    throw std::runtime_error(std::string("mj_loadXML failed: ") + err);
  }
  auto impl = std::make_shared<Impl>();
  impl->model = std::shared_ptr<mjModel>(raw_model, Impl::ModelDeleter{});
  impl->InitData();
  return MuJoCoDynamics(std::move(impl));
}

const mjModel* MuJoCoDynamics::model() const {
  return impl_ ? impl_->model.get() : nullptr;
}
mjData* MuJoCoDynamics::data() { return impl_ ? impl_->data.get() : nullptr; }
const mjData* MuJoCoDynamics::data() const {
  return impl_ ? impl_->data.get() : nullptr;
}

void MuJoCoDynamics::SetState(const ConstVectorRef& x,
                              const ConstVectorRef& u) {
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  mj_setState(impl_->model.get(), impl_->data.get(), x.data(), kStateSig);
  std::copy_n(u.data(), nu_, impl_->data->ctrl);
}

void MuJoCoDynamics::GetState(VectorRef x) const {
  detail::CheckSize(x, nx_, "x");
  mj_getState(impl_->model.get(), impl_->data.get(), x.data(), kStateSig);
}

void MuJoCoDynamics::Step(double, const ConstVectorRef& x,
                          const ConstVectorRef& u, VectorRef x_next,
                          int substeps) {
  detail::CheckPositive(substeps, "substeps");
  SetState(x, u);
  for (int s = 0; s < substeps; ++s) {
    mj_step(impl_->model.get(), impl_->data.get());
  }
  GetState(x_next);
}

void MuJoCoDynamics::Linearize(double t, const ConstVectorRef& x,
                               const ConstVectorRef& u, MatrixRef A,
                               MatrixRef B, double eps, bool centered,
                               int substeps) {
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");
  detail::CheckShape(A, nx_, nx_, "A");
  detail::CheckShape(B, nx_, nu_, "B");

  if (substeps == 1 && nq_ == nv_) {
    SetState(x, u);
    mjd_transitionFD(impl_->model.get(), impl_->data.get(), eps,
                     centered ? 1 : 0, impl_->A_rm.data(), impl_->B_rm.data(),
                     nullptr, nullptr);
    A = impl_->A_rm;
    B = impl_->B_rm;
    return;
  }

  impl_->fd.set_eps(eps);
  impl_->fd.Linearize(
      [this, substeps](double tt, const ConstVectorRef& xx,
                       const ConstVectorRef& uu,
                       VectorRef xn) { Step(tt, xx, uu, xn, substeps); },
      t, x, u, A, B);
}

DiscreteDynamics MuJoCoDynamics::AsDiscreteDynamics(int substeps, double eps) {
  detail::CheckPositive(substeps, "substeps");
  MuJoCoDynamics copy = *this;
  return DiscreteDynamics(
      nx_, nu_,
      [copy, substeps](double t, const ConstVectorRef& x,
                       const ConstVectorRef& u, VectorRef xn) mutable {
        copy.Step(t, x, u, xn, substeps);
      },
      [copy, substeps, eps](double t, const ConstVectorRef& x,
                            const ConstVectorRef& u, MatrixRef A,
                            MatrixRef B) mutable {
        copy.Linearize(t, x, u, A, B, eps, true, substeps);
      },
      eps);
}

}  // namespace ct
