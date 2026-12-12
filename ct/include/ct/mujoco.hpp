#pragma once

#include <memory>
#include <string>

#include "ct/dynamics.hpp"
#include "ct/types.hpp"

struct mjModel_;
struct mjData_;
using mjModel = mjModel_;
using mjData = mjData_;

namespace ct {

/// Bridges a MuJoCo mjModel/mjData physics model into ct::DiscreteDynamics for
/// real-time iLQR, MPC, and Kalman filtering.
/// State ordering is [qpos; qvel; act] (dimension nq + nv + na); controls are
/// ctrl (dimension nu). Uses native MuJoCo mjd_transitionFD when nq == nv and
/// substeps == 1, with automatic central FD fallback otherwise.
class MuJoCoDynamics {
 public:
  static MuJoCoDynamics FromXmlString(const std::string& xml);
  static MuJoCoDynamics FromXmlPath(const std::string& path);

  ~MuJoCoDynamics();
  MuJoCoDynamics(const MuJoCoDynamics& other);
  MuJoCoDynamics& operator=(const MuJoCoDynamics& other);
  MuJoCoDynamics(MuJoCoDynamics&&) noexcept;
  MuJoCoDynamics& operator=(MuJoCoDynamics&&) noexcept;

  int nx() const { return nx_; }
  int ndx() const { return ndx_; }
  int nu() const { return nu_; }
  int nq() const { return nq_; }
  int nv() const { return nv_; }
  int na() const { return na_; }
  double timestep() const { return timestep_; }

  void SetState(const ConstVectorRef& x, const ConstVectorRef& u);
  void GetState(VectorRef x) const;

  void Step(double t, const ConstVectorRef& x, const ConstVectorRef& u,
            VectorRef x_next, int substeps = 1);

  void Linearize(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                 MatrixRef A, MatrixRef B, double eps = 1e-6,
                 bool centered = true, int substeps = 1);

  DiscreteDynamics AsDiscreteDynamics(int substeps = 1, double eps = 1e-6);

  const mjModel* model() const;
  mjData* data();
  const mjData* data() const;

 private:
  struct Impl;
  MuJoCoDynamics() = default;
  explicit MuJoCoDynamics(std::shared_ptr<Impl> impl);

  std::shared_ptr<Impl> impl_;
  int nq_ = 0;
  int nv_ = 0;
  int na_ = 0;
  int nx_ = 0;
  int ndx_ = 0;
  int nu_ = 0;
  double timestep_ = 0.0;
};

}  // namespace ct
