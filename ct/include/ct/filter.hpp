#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include "ct/dynamics.hpp"
#include "ct/lqr.hpp"
#include "ct/types.hpp"

namespace ct {

using MeasurementFn =
    std::function<void(double t, const ConstVectorRef& x, VectorRef y)>;
using MeasurementJacobianFn =
    std::function<void(double t, const ConstVectorRef& x, MatrixRef H)>;

/// Discrete-time Extended Kalman Filter with Joseph-form covariance update and
/// optional analytic measurement Jacobian (central finite difference fallback).
/// Zero heap allocations in Predict() and Update().
class ExtendedKalmanFilter {
 public:
  ExtendedKalmanFilter() = default;
  ExtendedKalmanFilter(DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
                       const ConstMatrixRef& Q, const ConstMatrixRef& R,
                       const ConstVectorRef& x0, const ConstMatrixRef& P0,
                       MeasurementJacobianFn dh_dx_fn = nullptr,
                       double fd_eps = 1e-6);

  void Configure(DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
                 const ConstMatrixRef& Q, const ConstMatrixRef& R,
                 const ConstVectorRef& x0, const ConstMatrixRef& P0,
                 MeasurementJacobianFn dh_dx_fn = nullptr,
                 double fd_eps = 1e-6);

  void Reset(const ConstVectorRef& x0, const ConstMatrixRef& P0);

  const Vector& Predict(double t, const ConstVectorRef& u);
  [[nodiscard]] bool TryUpdate(double t, const ConstVectorRef& y);
  const Vector& Update(double t, const ConstVectorRef& y);

  [[nodiscard]] const Vector& state() const { return x_; }
  [[nodiscard]] const Matrix& covariance() const { return P_; }
  [[nodiscard]] const Matrix& gain() const { return K_; }

 private:
  void ComputeMeasurementJacobian(double t, const ConstVectorRef& x,
                                  MatrixRef H) const;

  DiscreteDynamics dynamics_;
  MeasurementFn h_fn_;
  MeasurementJacobianFn dh_dx_fn_;
  int nx_ = 0;
  int nu_ = 0;
  int ny_ = 0;
  double fd_eps_ = 1e-6;

  Vector x_;
  Matrix P_;
  Matrix Q_;
  Matrix R_;
  Matrix A_;
  Matrix B_;
  Matrix H_;
  Matrix S_;
  Matrix K_;
  Matrix I_nx_;
  Matrix I_KH_;
  Matrix tmp_nx_nx_;
  Matrix tmp_nx_ny_;
  Matrix tmp_ny_nx_;
  Vector x_pred_;
  Vector y_pred_;
  Vector innov_;
  mutable Vector x_pert_;
  mutable Vector y_plus_;
  mutable Vector y_minus_;
  Eigen::LLT<Matrix> s_llt_{Matrix::Zero(0, 0)};
};

/// Van der Merwe scaled Unscented Kalman Filter with pre-allocated sigma
/// points. Zero heap allocations in Predict() and Update().
class UnscentedKalmanFilter {
 public:
  struct Options {
    double alpha = 1e-3;
    double beta = 2.0;
    double kappa = 0.0;
  };

  UnscentedKalmanFilter() = default;
  UnscentedKalmanFilter(DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
                        const ConstMatrixRef& Q, const ConstMatrixRef& R,
                        const ConstVectorRef& x0, const ConstMatrixRef& P0);
  UnscentedKalmanFilter(DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
                        const ConstMatrixRef& Q, const ConstMatrixRef& R,
                        const ConstVectorRef& x0, const ConstMatrixRef& P0,
                        const Options& opts);

  void Configure(DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
                 const ConstMatrixRef& Q, const ConstMatrixRef& R,
                 const ConstVectorRef& x0, const ConstMatrixRef& P0,
                 const Options& opts);

  void Reset(const ConstVectorRef& x0, const ConstMatrixRef& P0);

  const Vector& Predict(double t, const ConstVectorRef& u);
  [[nodiscard]] bool TryUpdate(double t, const ConstVectorRef& y);
  const Vector& Update(double t, const ConstVectorRef& y);

  [[nodiscard]] const Vector& state() const { return x_; }
  [[nodiscard]] const Matrix& covariance() const { return P_; }
  [[nodiscard]] const Matrix& gain() const { return K_; }

 private:
  bool TryGenerateSigmaPoints();
  void GenerateSigmaPoints();

  DiscreteDynamics dynamics_;
  MeasurementFn h_fn_;
  int nx_ = 0;
  int nu_ = 0;
  int ny_ = 0;
  int n_sigma_ = 0;
  Options opts_{};

  double gamma_ = 0.0;
  Vector w_mean_;
  Vector w_cov_;

  Vector x_;
  Matrix P_;
  Matrix Q_;
  Matrix R_;

  Matrix sigma_x_;
  Matrix sigma_y_;
  Matrix sqrt_P_;
  Matrix S_;
  Matrix P_xy_;
  Matrix K_;
  Vector y_mean_;
  Vector innov_;
  Vector dx_;
  Vector dy_;
  Matrix tmp_nx_ny_;
  Matrix tmp_ny_nx_;
  Matrix tmp_nx_nx_;
  Eigen::LLT<Matrix> p_llt_{Matrix::Zero(0, 0)};
  Eigen::LLT<Matrix> s_llt_{Matrix::Zero(0, 0)};
};

/// Time-invariant Steady-State Kalman Filter whose gain is precomputed via
/// DARE on (A^T, C^T, Q, R). Zero heap allocations in Predict() and Update().
class SteadyStateKalmanFilter {
 public:
  SteadyStateKalmanFilter() = default;
  SteadyStateKalmanFilter(const ConstMatrixRef& A, const ConstMatrixRef& B,
                          const ConstMatrixRef& C, const ConstMatrixRef& Q,
                          const ConstMatrixRef& R, const ConstVectorRef& x0);

  [[nodiscard]] bool Configure(const ConstMatrixRef& A, const ConstMatrixRef& B,
                               const ConstMatrixRef& C, const ConstMatrixRef& Q,
                               const ConstMatrixRef& R,
                               const ConstVectorRef& x0);

  void Reset(const ConstVectorRef& x0);

  const Vector& Predict(const ConstVectorRef& u);
  const Vector& Update(const ConstVectorRef& y);

  [[nodiscard]] const Vector& state() const { return x_; }
  [[nodiscard]] const Matrix& covariance() const { return P_; }
  [[nodiscard]] const Matrix& gain() const { return K_; }

 private:
  int nx_ = 0;
  int nu_ = 0;
  int ny_ = 0;

  Matrix A_;
  Matrix B_;
  Matrix C_;
  Matrix P_;
  Matrix K_;

  Vector x_;
  Vector x_next_;
  Vector innov_;
};

/// Augmented-state EKF disturbance observer estimating both physical state x
/// and unmodeled disturbance d from nominal dynamics and measurements.
/// Zero heap allocations in Predict() and Update().
class DisturbanceObserver {
 public:
  enum class Mode : std::uint8_t {
    kStateDisturbance = 0,   // x_{k+1} = f(t, x, u) + d, d_{k+1} = gamma * d
    kInputDisturbance = 1,   // x_{k+1} = f(t, x, u + d), d_{k+1} = gamma * d
    kAffineDisturbance = 2,  // x_{k+1} = f(t, x, u) + Bd * d, d_{k+1} = gamma*d
  };

  DisturbanceObserver() = default;
  DisturbanceObserver(const DisturbanceObserver& other);
  DisturbanceObserver& operator=(const DisturbanceObserver& other);
  DisturbanceObserver(DisturbanceObserver&&) noexcept = default;
  DisturbanceObserver& operator=(DisturbanceObserver&&) noexcept = default;

  void Configure(DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
                 const ConstMatrixRef& Q_x, const ConstMatrixRef& Q_d,
                 const ConstMatrixRef& R, const ConstVectorRef& x0,
                 const ConstVectorRef& d0, const ConstMatrixRef& P0,
                 Mode mode = Mode::kStateDisturbance,
                 const ConstMatrixRef& Bd = Matrix(),
                 MeasurementJacobianFn dh_dx_fn = nullptr,
                 double forgetting_factor = 1.0, double fd_eps = 1e-6);

  void ConfigureLinear(const ConstMatrixRef& A, const ConstMatrixRef& B,
                       const ConstMatrixRef& C, const ConstMatrixRef& Q_x,
                       const ConstMatrixRef& Q_d, const ConstMatrixRef& R,
                       const ConstVectorRef& x0, const ConstVectorRef& d0,
                       const ConstMatrixRef& P0,
                       Mode mode = Mode::kInputDisturbance,
                       const ConstMatrixRef& Bd = Matrix(),
                       double forgetting_factor = 1.0);

  void Reset(const ConstVectorRef& x0, const ConstVectorRef& d0,
             const ConstMatrixRef& P0);

  const Vector& Predict(double t, const ConstVectorRef& u);
  [[nodiscard]] bool TryUpdate(double t, const ConstVectorRef& y);
  const Vector& Update(double t, const ConstVectorRef& y);

  [[nodiscard]] int nx() const { return impl_ ? impl_->nx : 0; }
  [[nodiscard]] int nd() const { return impl_ ? impl_->nd : 0; }
  [[nodiscard]] int nu() const { return impl_ ? impl_->nu : 0; }
  [[nodiscard]] int ny() const { return impl_ ? impl_->ny : 0; }

  [[nodiscard]] const Vector& state() const { return x_est_; }
  [[nodiscard]] const Vector& disturbance() const { return d_est_; }
  [[nodiscard]] const Vector& augmented_state() const { return ekf_.state(); }
  [[nodiscard]] const Matrix& covariance() const { return ekf_.covariance(); }

 private:
  struct Impl {
    int nx = 0;
    int nd = 0;
    int nu = 0;
    int ny = 0;
    Mode mode = Mode::kStateDisturbance;
    double gamma = 1.0;
    DiscreteDynamics nom_dynamics;
    MeasurementFn nom_h_fn;
    MeasurementJacobianFn nom_dh_dx_fn;
    Matrix Bd;
    Matrix Q_x;
    Matrix Q_d;
    Matrix R;
    double fd_eps = 1e-6;
    Vector u_eff;
    Matrix A_nom;
    Matrix B_nom;
    Matrix H_nom;
  };

  void SyncViews();

  std::shared_ptr<Impl> impl_;
  ExtendedKalmanFilter ekf_;
  Vector x_est_;
  Vector d_est_;
};

/// Deterministic sensor quantization simulator supporting floor and nearest
/// rounding with error-shaping remainder carry-over across calls.
/// Zero heap allocations in Apply() and ApplyInPlace() when channel < capacity.
class QuantizationNoise {
 public:
  enum class Method : std::uint8_t {
    kFloor = 0,
    kRound = 1,
  };

  explicit QuantizationNoise(double interval = 1.0, double bias = 0.0,
                             Method method = Method::kFloor,
                             std::size_t num_channels = 1);

  void ReserveChannels(std::size_t num_channels);
  void Reset();

  [[nodiscard]] double Apply(double value, std::size_t channel = 0);
  void ApplyInPlace(VectorRef values);

  [[nodiscard]] double interval() const { return interval_; }
  [[nodiscard]] double bias() const { return bias_; }
  [[nodiscard]] Method method() const { return method_; }
  [[nodiscard]] std::size_t num_channels() const { return rest_.size(); }

 private:
  double interval_ = 1.0;
  double bias_ = 0.0;
  Method method_ = Method::kFloor;
  std::vector<double> rest_;
};

}  // namespace ct
