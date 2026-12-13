#include "ct/filter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ct {

ExtendedKalmanFilter::ExtendedKalmanFilter(
    DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
    const ConstMatrixRef& Q, const ConstMatrixRef& R, const ConstVectorRef& x0,
    const ConstMatrixRef& P0, MeasurementJacobianFn dh_dx_fn, double fd_eps) {
  Configure(std::move(dynamics), ny, std::move(h_fn), Q, R, x0, P0,
            std::move(dh_dx_fn), fd_eps);
}

void ExtendedKalmanFilter::Configure(
    DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
    const ConstMatrixRef& Q, const ConstMatrixRef& R, const ConstVectorRef& x0,
    const ConstMatrixRef& P0, MeasurementJacobianFn dh_dx_fn, double fd_eps) {
  if (!h_fn) {
    throw std::invalid_argument("ExtendedKalmanFilter requires h_fn");
  }
  detail::CheckPositive(ny, "ny");
  if (fd_eps <= 0.0) {
    throw std::invalid_argument("fd_eps must be > 0");
  }

  nx_ = dynamics.nx();
  nu_ = dynamics.nu();
  ny_ = ny;
  dynamics_ = std::move(dynamics);
  h_fn_ = std::move(h_fn);
  dh_dx_fn_ = std::move(dh_dx_fn);
  fd_eps_ = fd_eps;

  detail::CheckShape(Q, nx_, nx_, "Q");
  detail::CheckShape(R, ny_, ny_, "R");
  detail::CheckSize(x0, nx_, "x0");
  detail::CheckShape(P0, nx_, nx_, "P0");

  Q_ = 0.5 * (Q + Q.transpose());
  R_ = 0.5 * (R + R.transpose());
  x_ = x0;
  P_ = 0.5 * (P0 + P0.transpose());

  A_.resize(nx_, nx_);
  B_.resize(nx_, nu_);
  H_.resize(ny_, nx_);
  S_.resize(ny_, ny_);
  K_.resize(nx_, ny_);
  I_nx_ = Matrix::Identity(nx_, nx_);
  I_KH_.resize(nx_, nx_);
  tmp_nx_nx_.resize(nx_, nx_);
  tmp_nx_ny_.resize(nx_, ny_);
  tmp_ny_nx_.resize(ny_, nx_);
  x_pred_.resize(nx_);
  y_pred_.resize(ny_);
  innov_.resize(ny_);
  x_pert_.resize(nx_);
  y_plus_.resize(ny_);
  y_minus_.resize(ny_);
  s_llt_.compute(Matrix::Identity(ny_, ny_));
}

void ExtendedKalmanFilter::Reset(const ConstVectorRef& x0,
                                 const ConstMatrixRef& P0) {
  detail::CheckSize(x0, nx_, "x0");
  detail::CheckShape(P0, nx_, nx_, "P0");
  x_ = x0;
  P_ = 0.5 * (P0 + P0.transpose());
}

void ExtendedKalmanFilter::ComputeMeasurementJacobian(double t,
                                                      const ConstVectorRef& x,
                                                      MatrixRef H) const {
  if (dh_dx_fn_) {
    dh_dx_fn_(t, x, H);
    return;
  }
  x_pert_ = x;
  for (int j = 0; j < nx_; ++j) {
    const double h = fd_eps_ * std::max(1.0, std::abs(x(j)));
    x_pert_(j) = x(j) + h;
    h_fn_(t, x_pert_, y_plus_);
    x_pert_(j) = x(j) - h;
    h_fn_(t, x_pert_, y_minus_);
    x_pert_(j) = x(j);
    H.col(j).noalias() = (y_plus_ - y_minus_) / (2.0 * h);
  }
}

const Vector& ExtendedKalmanFilter::Predict(double t, const ConstVectorRef& u) {
  detail::CheckSize(u, nu_, "u");
  dynamics_.Linearize(t, x_, u, A_, B_);
  dynamics_.Evaluate(t, x_, u, x_pred_);
  x_ = x_pred_;

  tmp_nx_nx_.noalias() = A_ * P_;
  P_.noalias() = tmp_nx_nx_ * A_.transpose();
  P_ += Q_;
  P_ = 0.5 * (P_ + P_.transpose());
  return x_;
}

bool ExtendedKalmanFilter::TryUpdate(double t, const ConstVectorRef& y) {
  detail::CheckSize(y, ny_, "y");
  ComputeMeasurementJacobian(t, x_, H_);
  h_fn_(t, x_, y_pred_);
  innov_.noalias() = y - y_pred_;

  tmp_ny_nx_.noalias() = H_ * P_;
  S_.noalias() = tmp_ny_nx_ * H_.transpose();
  S_ += R_;
  S_ = 0.5 * (S_ + S_.transpose());

  s_llt_.compute(S_);
  if (s_llt_.info() != Eigen::Success) {
    return false;
  }

  // Solve K * S = P * H^T  <=>  S * K^T = H * P^T.
  s_llt_.solveInPlace(tmp_ny_nx_);
  K_ = tmp_ny_nx_.transpose();

  x_.noalias() += K_ * innov_;

  // Joseph stabilized covariance update: (I - K H) P (I - K H)^T + K R K^T.
  I_KH_ = I_nx_;
  I_KH_.noalias() -= K_ * H_;
  tmp_nx_nx_.noalias() = I_KH_ * P_;
  P_.noalias() = tmp_nx_nx_ * I_KH_.transpose();
  tmp_nx_ny_.noalias() = K_ * R_;
  P_.noalias() += tmp_nx_ny_ * K_.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
  return true;
}

const Vector& ExtendedKalmanFilter::Update(double t, const ConstVectorRef& y) {
  if (!TryUpdate(t, y)) {
    throw std::runtime_error("EKF innovation covariance S is not SPD");
  }
  return x_;
}

UnscentedKalmanFilter::UnscentedKalmanFilter(DiscreteDynamics dynamics, int ny,
                                             MeasurementFn h_fn,
                                             const ConstMatrixRef& Q,
                                             const ConstMatrixRef& R,
                                             const ConstVectorRef& x0,
                                             const ConstMatrixRef& P0)
    : UnscentedKalmanFilter(std::move(dynamics), ny, std::move(h_fn), Q, R, x0,
                            P0, Options{}) {}

UnscentedKalmanFilter::UnscentedKalmanFilter(
    DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
    const ConstMatrixRef& Q, const ConstMatrixRef& R, const ConstVectorRef& x0,
    const ConstMatrixRef& P0, const Options& opts) {
  Configure(std::move(dynamics), ny, std::move(h_fn), Q, R, x0, P0, opts);
}

void UnscentedKalmanFilter::Configure(
    DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
    const ConstMatrixRef& Q, const ConstMatrixRef& R, const ConstVectorRef& x0,
    const ConstMatrixRef& P0, const Options& opts) {
  if (!h_fn) {
    throw std::invalid_argument("UnscentedKalmanFilter requires h_fn");
  }
  detail::CheckPositive(ny, "ny");

  nx_ = dynamics.nx();
  nu_ = dynamics.nu();
  ny_ = ny;
  n_sigma_ = 2 * nx_ + 1;
  dynamics_ = std::move(dynamics);
  h_fn_ = std::move(h_fn);
  opts_ = opts;

  detail::CheckShape(Q, nx_, nx_, "Q");
  detail::CheckShape(R, ny_, ny_, "R");
  detail::CheckSize(x0, nx_, "x0");
  detail::CheckShape(P0, nx_, nx_, "P0");

  Q_ = 0.5 * (Q + Q.transpose());
  R_ = 0.5 * (R + R.transpose());
  x_ = x0;
  P_ = 0.5 * (P0 + P0.transpose());

  if (opts_.alpha <= 0.0) {
    throw std::invalid_argument("UKF alpha must be > 0");
  }
  const auto d_nx = static_cast<double>(nx_);
  const double lambda = opts_.alpha * opts_.alpha * (d_nx + opts_.kappa) - d_nx;
  const double denom = d_nx + lambda;
  if (denom <= 0.0) {
    throw std::invalid_argument("UKF scaling (nx + kappa) must be > 0");
  }
  gamma_ = std::sqrt(denom);

  w_mean_.resize(n_sigma_);
  w_cov_.resize(n_sigma_);
  w_mean_(0) = lambda / denom;
  w_cov_(0) = w_mean_(0) + (1.0 - opts_.alpha * opts_.alpha + opts_.beta);
  const double w_tail = 0.5 / denom;
  for (int i = 1; i < n_sigma_; ++i) {
    w_mean_(i) = w_tail;
    w_cov_(i) = w_tail;
  }

  sigma_x_.resize(nx_, n_sigma_);
  sigma_y_.resize(ny_, n_sigma_);
  sqrt_P_.resize(nx_, nx_);
  S_.resize(ny_, ny_);
  P_xy_.resize(nx_, ny_);
  K_.resize(nx_, ny_);
  y_mean_.resize(ny_);
  innov_.resize(ny_);
  dx_.resize(nx_);
  dy_.resize(ny_);
  tmp_nx_ny_.resize(nx_, ny_);
  tmp_ny_nx_.resize(ny_, nx_);
  tmp_nx_nx_.resize(nx_, nx_);
  p_llt_.compute(Matrix::Identity(nx_, nx_));
  s_llt_.compute(Matrix::Identity(ny_, ny_));
}

void UnscentedKalmanFilter::Reset(const ConstVectorRef& x0,
                                  const ConstMatrixRef& P0) {
  detail::CheckSize(x0, nx_, "x0");
  detail::CheckShape(P0, nx_, nx_, "P0");
  x_ = x0;
  P_ = 0.5 * (P0 + P0.transpose());
}

bool UnscentedKalmanFilter::TryGenerateSigmaPoints() {
  p_llt_.compute(P_);
  if (p_llt_.info() != Eigen::Success) {
    return false;
  }
  sqrt_P_ = p_llt_.matrixL();
  sqrt_P_ *= gamma_;
  sigma_x_.col(0) = x_;
  for (int i = 0; i < nx_; ++i) {
    sigma_x_.col(1 + i).noalias() = x_ + sqrt_P_.col(i);
    sigma_x_.col(1 + nx_ + i).noalias() = x_ - sqrt_P_.col(i);
  }
  return true;
}

void UnscentedKalmanFilter::GenerateSigmaPoints() {
  if (!TryGenerateSigmaPoints()) {
    throw std::runtime_error("UKF covariance P is not positive definite");
  }
}

const Vector& UnscentedKalmanFilter::Predict(double t,
                                             const ConstVectorRef& u) {
  detail::CheckSize(u, nu_, "u");
  GenerateSigmaPoints();

  for (int i = 0; i < n_sigma_; ++i) {
    dx_ = sigma_x_.col(i);
    dynamics_.Evaluate(t, dx_, u, sigma_x_.col(i));
  }

  x_.noalias() = sigma_x_ * w_mean_;

  P_ = Q_;
  for (int i = 0; i < n_sigma_; ++i) {
    dx_.noalias() = sigma_x_.col(i) - x_;
    P_.noalias() += w_cov_(i) * (dx_ * dx_.transpose());
  }
  P_ = 0.5 * (P_ + P_.transpose());
  return x_;
}

bool UnscentedKalmanFilter::TryUpdate(double t, const ConstVectorRef& y) {
  detail::CheckSize(y, ny_, "y");
  if (!TryGenerateSigmaPoints()) {
    return false;
  }

  for (int i = 0; i < n_sigma_; ++i) {
    h_fn_(t, sigma_x_.col(i), sigma_y_.col(i));
  }
  y_mean_.noalias() = sigma_y_ * w_mean_;

  S_ = R_;
  P_xy_.setZero();
  for (int i = 0; i < n_sigma_; ++i) {
    dx_.noalias() = sigma_x_.col(i) - x_;
    dy_.noalias() = sigma_y_.col(i) - y_mean_;
    S_.noalias() += w_cov_(i) * (dy_ * dy_.transpose());
    P_xy_.noalias() += w_cov_(i) * (dx_ * dy_.transpose());
  }
  S_ = 0.5 * (S_ + S_.transpose());

  s_llt_.compute(S_);
  if (s_llt_.info() != Eigen::Success) {
    return false;
  }
  tmp_ny_nx_ = P_xy_.transpose();
  s_llt_.solveInPlace(tmp_ny_nx_);
  K_ = tmp_ny_nx_.transpose();

  innov_.noalias() = y - y_mean_;
  x_.noalias() += K_ * innov_;
  tmp_nx_ny_.noalias() = K_ * S_;
  P_.noalias() -= tmp_nx_ny_ * K_.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
  return true;
}

const Vector& UnscentedKalmanFilter::Update(double t, const ConstVectorRef& y) {
  if (!TryUpdate(t, y)) {
    throw std::runtime_error("UKF covariance P or innovation S is not SPD");
  }
  return x_;
}

SteadyStateKalmanFilter::SteadyStateKalmanFilter(const ConstMatrixRef& A,
                                                 const ConstMatrixRef& B,
                                                 const ConstMatrixRef& C,
                                                 const ConstMatrixRef& Q,
                                                 const ConstMatrixRef& R,
                                                 const ConstVectorRef& x0) {
  if (!Configure(A, B, C, Q, R, x0)) {
    throw std::runtime_error("SteadyStateKalmanFilter DARE failed to converge");
  }
}

bool SteadyStateKalmanFilter::Configure(const ConstMatrixRef& A,
                                        const ConstMatrixRef& B,
                                        const ConstMatrixRef& C,
                                        const ConstMatrixRef& Q,
                                        const ConstMatrixRef& R,
                                        const ConstVectorRef& x0) {
  detail::CheckSquare(A, "A");
  nx_ = static_cast<int>(A.rows());
  nu_ = static_cast<int>(B.cols());
  ny_ = static_cast<int>(C.rows());
  detail::CheckPositive(nu_, "nu");
  detail::CheckPositive(ny_, "ny");
  detail::CheckShape(B, nx_, nu_, "B");
  detail::CheckShape(C, ny_, nx_, "C");
  detail::CheckShape(Q, nx_, nx_, "Q");
  detail::CheckShape(R, ny_, ny_, "R");
  detail::CheckSize(x0, nx_, "x0");

  A_ = A;
  B_ = B;
  C_ = C;
  x_ = x0;
  x_next_.resize(nx_);
  innov_.resize(ny_);
  P_.resize(nx_, nx_);
  Matrix K_T(ny_, nx_);

  DARE dare(nx_, ny_);
  if (!dare.Solve(A.transpose(), C.transpose(), Q, R, K_T, P_)) {
    return false;
  }
  Matrix S = R + C * P_ * C.transpose();
  S = 0.5 * (S + S.transpose());
  Eigen::LLT<Matrix> s_llt(S);
  if (s_llt.info() != Eigen::Success) {
    return false;
  }
  Matrix C_P = C * P_;
  s_llt.solveInPlace(C_P);
  K_ = C_P.transpose();
  return true;
}

void SteadyStateKalmanFilter::Reset(const ConstVectorRef& x0) {
  detail::CheckSize(x0, nx_, "x0");
  x_ = x0;
}

const Vector& SteadyStateKalmanFilter::Predict(const ConstVectorRef& u) {
  detail::CheckSize(u, nu_, "u");
  x_next_.noalias() = A_ * x_;
  x_next_.noalias() += B_ * u;
  x_ = x_next_;
  return x_;
}

const Vector& SteadyStateKalmanFilter::Update(const ConstVectorRef& y) {
  detail::CheckSize(y, ny_, "y");
  innov_.noalias() = y - C_ * x_;
  x_.noalias() += K_ * innov_;
  return x_;
}

}  // namespace ct
