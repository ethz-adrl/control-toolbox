#pragma once

#include <functional>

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

}  // namespace ct
