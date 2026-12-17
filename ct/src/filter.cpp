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
  if (!std::isfinite(fd_eps) || fd_eps <= 0.0) {
    throw std::invalid_argument("fd_eps must be finite and > 0");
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

// EKF time update: linearize f(x, u) to obtain (A, B), propagate state via
// nonlinear dynamics Evaluate(), and advance P <- A P A^T + Q.
const Vector& ExtendedKalmanFilter::Predict(double t, const ConstVectorRef& u) {
  detail::CheckSize(u, nu_, "u");
  dynamics_.Linearize(t, x_, u, A_, B_);
  dynamics_.Evaluate(t, x_, u, x_pred_);
  x_ = x_pred_;

  tmp_nx_nx_.noalias() = A_ * P_;
  P_.noalias() = tmp_nx_nx_ * A_.transpose();
  P_ += Q_;
  detail::SymmetrizeInPlace(P_);
  return x_;
}

// EKF measurement update: form innovation S = H P H^T + R, Cholesky-solve
// Kalman gain K = P H^T S^-1, update state, and symmetrize covariance.
bool ExtendedKalmanFilter::TryUpdate(double t, const ConstVectorRef& y) {
  detail::CheckSize(y, ny_, "y");
  ComputeMeasurementJacobian(t, x_, H_);
  h_fn_(t, x_, y_pred_);
  innov_.noalias() = y - y_pred_;

  tmp_ny_nx_.noalias() = H_ * P_;
  S_.noalias() = tmp_ny_nx_ * H_.transpose();
  S_ += R_;
  detail::SymmetrizeInPlace(S_);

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
  detail::SymmetrizeInPlace(P_);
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

  if (!std::isfinite(opts_.alpha) || opts_.alpha <= 0.0 ||
      !std::isfinite(opts_.kappa) || !std::isfinite(opts_.beta)) {
    throw std::invalid_argument(
        "UKF alpha must be finite and > 0; beta/kappa must be finite");
  }
  // Scaled Unscented Transform (Wan & van der Merwe):
  //   scale_sum = nx + kappa, denom = alpha^2 * (nx + kappa)
  //   gamma = alpha * sqrt(nx + kappa), w_m[0] = 1 - nx / denom
  const auto d_nx = static_cast<double>(nx_);
  const double scale_sum = d_nx + opts_.kappa;
  const double denom = opts_.alpha * opts_.alpha * scale_sum;
  if (!std::isfinite(scale_sum) || scale_sum <= 0.0 ||
      !std::isfinite(denom) || denom <= 0.0) {
    throw std::invalid_argument("UKF scaling (nx + kappa) must be > 0");
  }
  gamma_ = opts_.alpha * std::sqrt(scale_sum);

  w_mean_.resize(n_sigma_);
  w_cov_.resize(n_sigma_);
  w_mean_(0) = 1.0 - d_nx / denom;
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

// Builds 2*nx + 1 sigma columns [x, x + gamma*L_i, x - gamma*L_i] from the
// lower Cholesky factor L of covariance P (returns false if P is not SPD).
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

// UKF time update: propagate 2*nx + 1 sigma points through nonlinear dynamics,
// then recover predicted mean x_ = sum w_m sigma and covariance P_ + Q.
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
  detail::SymmetrizeInPlace(P_);
  return x_;
}

// UKF measurement update: map sigma points through h_fn, accumulate innovation
// covariance S = R + sum w_c dy dy^T and cross-covariance P_xy = sum w_c dx
// dy^T.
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
  detail::SymmetrizeInPlace(S_);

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
  detail::SymmetrizeInPlace(P_);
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
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  const int ny = static_cast<int>(C.rows());
  detail::CheckPositive(nu, "nu");
  detail::CheckPositive(ny, "ny");
  detail::CheckShape(B, nx, nu, "B");
  detail::CheckShape(C, ny, nx, "C");
  detail::CheckShape(Q, nx, nx, "Q");
  detail::CheckShape(R, ny, ny, "R");
  detail::CheckSize(x0, nx, "x0");

  Matrix P_new(nx, nx);
  Matrix K_T(ny, nx);

  // Kalman-LQR duality: solve DARE on (A^T, C^T, Q, R) for steady-state
  // prediction covariance P, then form measurement-update gain K = P C^T (R + C
  // P C^T)^-1. Commit state only after DARE and Cholesky both succeed.
  DARE dare(nx, ny);
  if (!dare.Solve(A.transpose(), C.transpose(), Q, R, K_T, P_new)) {
    return false;
  }
  Matrix S = R + C * P_new * C.transpose();
  detail::SymmetrizeInPlace(S);
  Eigen::LLT<Matrix> s_llt(S);
  if (s_llt.info() != Eigen::Success) {
    return false;
  }
  Matrix C_P = C * P_new;
  s_llt.solveInPlace(C_P);

  nx_ = nx;
  nu_ = nu;
  ny_ = ny;
  A_ = A;
  B_ = B;
  C_ = C;
  P_ = std::move(P_new);
  K_ = C_P.transpose();
  x_ = x0;
  x_next_.resize(nx_);
  innov_.resize(ny_);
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

void DisturbanceObserver::Configure(
    DiscreteDynamics dynamics, int ny, MeasurementFn h_fn,
    const ConstMatrixRef& Q_x, const ConstMatrixRef& Q_d,
    const ConstMatrixRef& R, const ConstVectorRef& x0, const ConstVectorRef& d0,
    const ConstMatrixRef& P0, Mode mode, const ConstMatrixRef& Bd,
    MeasurementJacobianFn dh_dx_fn, double forgetting_factor, double fd_eps) {
  if (!h_fn) {
    throw std::invalid_argument("DisturbanceObserver h_fn must not be empty");
  }
  if (!std::isfinite(forgetting_factor) || forgetting_factor <= 0.0 ||
      forgetting_factor > 1.0) {
    throw std::invalid_argument(
        "DisturbanceObserver forgetting_factor must be in (0, 1]");
  }

  auto state = std::make_shared<Impl>();
  state->nx = dynamics.nx();
  state->nu = dynamics.nu();
  state->ny = ny;
  state->mode = mode;
  state->gamma = forgetting_factor;
  detail::CheckPositive(state->ny, "ny");

  if (mode == Mode::kStateDisturbance) {
    state->nd = state->nx;
    state->Bd = Matrix::Identity(state->nx, state->nx);
  } else if (mode == Mode::kInputDisturbance) {
    state->nd = state->nu;
    state->Bd = Matrix();
  } else {
    detail::CheckPositive(static_cast<int>(Bd.cols()), "Bd cols");
    detail::CheckShape(Bd, state->nx, static_cast<int>(Bd.cols()), "Bd");
    state->nd = static_cast<int>(Bd.cols());
    state->Bd = Bd;
  }

  const int nx = state->nx;
  const int nd = state->nd;
  const int nu = state->nu;
  detail::CheckShape(Q_x, nx, nx, "Q_x");
  detail::CheckShape(Q_d, nd, nd, "Q_d");
  detail::CheckShape(R, ny, ny, "R");
  detail::CheckSize(x0, nx, "x0");
  detail::CheckSize(d0, nd, "d0");

  const int na = nx + nd;
  detail::CheckShape(P0, na, na, "P0");

  state->nom_dynamics = std::move(dynamics);
  state->nom_h_fn = std::move(h_fn);
  state->nom_dh_dx_fn = std::move(dh_dx_fn);
  state->Q_x = Q_x;
  state->Q_d = Q_d;
  state->R = R;
  state->fd_eps = fd_eps;
  state->u_eff.resize(nu);
  state->A_nom.resize(nx, nx);
  state->B_nom.resize(nx, nu);
  state->H_nom.resize(ny, nx);

  Matrix Q_aug = Matrix::Zero(na, na);
  Q_aug.topLeftCorner(nx, nx) = Q_x;
  Q_aug.bottomRightCorner(nd, nd) = Q_d;

  Vector xi0(na);
  xi0.head(nx) = x0;
  xi0.tail(nd) = d0;

  // Augmented dynamics xi = [x; d] of dimension nx + nd:
  //   kInputDisturbance: x_{k+1} = f(x_k, u_k + d_k)  => dA/dd = B_nom
  //   kStateDisturbance: x_{k+1} = f(x_k, u_k) + Bd d => dA/dd = Bd
  //   d_{k+1} = gamma * d_k  (leaky integrator / random walk when gamma == 1)
  DiscreteDynamics aug_dyn(
      na, nu,
      [state](double t, const ConstVectorRef& xi, const ConstVectorRef& u,
              VectorRef xi_next) {
        if (state->mode == Mode::kInputDisturbance) {
          state->u_eff.noalias() = u + xi.tail(state->nd);
          state->nom_dynamics.Evaluate(t, xi.head(state->nx), state->u_eff,
                                       xi_next.head(state->nx));
        } else {
          state->nom_dynamics.Evaluate(t, xi.head(state->nx), u,
                                       xi_next.head(state->nx));
          xi_next.head(state->nx).noalias() += state->Bd * xi.tail(state->nd);
        }
        xi_next.tail(state->nd).noalias() = state->gamma * xi.tail(state->nd);
      },
      [state](double t, const ConstVectorRef& xi, const ConstVectorRef& u,
              MatrixRef A_aug, MatrixRef B_aug) {
        A_aug.setZero();
        B_aug.setZero();
        if (state->mode == Mode::kInputDisturbance) {
          state->u_eff.noalias() = u + xi.tail(state->nd);
          state->nom_dynamics.Linearize(t, xi.head(state->nx), state->u_eff,
                                        MatrixRef(state->A_nom),
                                        MatrixRef(state->B_nom));
          A_aug.topRightCorner(state->nx, state->nd) = state->B_nom;
        } else {
          state->nom_dynamics.Linearize(t, xi.head(state->nx), u,
                                        MatrixRef(state->A_nom),
                                        MatrixRef(state->B_nom));
          A_aug.topRightCorner(state->nx, state->nd) = state->Bd;
        }
        A_aug.topLeftCorner(state->nx, state->nx) = state->A_nom;
        A_aug.bottomRightCorner(state->nd, state->nd)
            .diagonal()
            .setConstant(state->gamma);
        B_aug.topRows(state->nx) = state->B_nom;
      });

  MeasurementFn aug_h = [state](double t, const ConstVectorRef& xi,
                                VectorRef y) {
    state->nom_h_fn(t, xi.head(state->nx), y);
  };

  MeasurementJacobianFn aug_dh;
  if (state->nom_dh_dx_fn) {
    aug_dh = [state](double t, const ConstVectorRef& xi, MatrixRef H_aug) {
      H_aug.setZero();
      state->nom_dh_dx_fn(t, xi.head(state->nx), MatrixRef(state->H_nom));
      H_aug.leftCols(state->nx) = state->H_nom;
    };
  }

  ExtendedKalmanFilter next_ekf;
  next_ekf.Configure(std::move(aug_dyn), ny, std::move(aug_h), Q_aug, R, xi0,
                     P0, std::move(aug_dh), fd_eps);

  impl_ = std::move(state);
  ekf_ = std::move(next_ekf);
  x_est_.resize(nx);
  d_est_.resize(nd);
  SyncViews();
}

DisturbanceObserver::DisturbanceObserver(const DisturbanceObserver& other) {
  *this = other;
}

DisturbanceObserver& DisturbanceObserver::operator=(
    const DisturbanceObserver& other) {
  if (this == &other) {
    return *this;
  }
  if (!other.impl_) {
    impl_.reset();
    ekf_ = other.ekf_;
    x_est_ = other.x_est_;
    d_est_ = other.d_est_;
    return *this;
  }
  const int nx = other.impl_->nx;
  const int nd = other.impl_->nd;
  const Vector xi_cur = other.ekf_.state();
  Configure(other.impl_->nom_dynamics, other.impl_->ny, other.impl_->nom_h_fn,
            other.impl_->Q_x, other.impl_->Q_d, other.impl_->R,
            xi_cur.head(nx), xi_cur.tail(nd), other.ekf_.covariance(),
            other.impl_->mode, other.impl_->Bd, other.impl_->nom_dh_dx_fn,
            other.impl_->gamma, other.impl_->fd_eps);
  return *this;
}

void DisturbanceObserver::ConfigureLinear(
    const ConstMatrixRef& A, const ConstMatrixRef& B, const ConstMatrixRef& C,
    const ConstMatrixRef& Q_x, const ConstMatrixRef& Q_d,
    const ConstMatrixRef& R, const ConstVectorRef& x0, const ConstVectorRef& d0,
    const ConstMatrixRef& P0, Mode mode, const ConstMatrixRef& Bd,
    double forgetting_factor) {
  const int nx = static_cast<int>(A.rows());
  const int ny = static_cast<int>(C.rows());
  detail::CheckShape(C, ny, nx, "C");
  DiscreteDynamics dyn = DiscreteDynamics::FromLTI(A, B);
  Matrix C_copy = C;
  MeasurementFn h_fn = [C_copy](double, const ConstVectorRef& x, VectorRef y) {
    y.noalias() = C_copy * x;
  };
  MeasurementJacobianFn dh_fn = [C_copy](double, const ConstVectorRef&,
                                         MatrixRef H) { H = C_copy; };
  Configure(std::move(dyn), ny, std::move(h_fn), Q_x, Q_d, R, x0, d0, P0, mode,
            Bd, std::move(dh_fn), forgetting_factor);
}

void DisturbanceObserver::Reset(const ConstVectorRef& x0,
                                const ConstVectorRef& d0,
                                const ConstMatrixRef& P0) {
  if (!impl_) {
    throw std::runtime_error("DisturbanceObserver is not configured");
  }
  detail::CheckSize(x0, impl_->nx, "x0");
  detail::CheckSize(d0, impl_->nd, "d0");
  detail::CheckShape(P0, impl_->nx + impl_->nd, impl_->nx + impl_->nd, "P0");
  Vector xi0(impl_->nx + impl_->nd);
  xi0.head(impl_->nx) = x0;
  xi0.tail(impl_->nd) = d0;
  ekf_.Reset(xi0, P0);
  SyncViews();
}

const Vector& DisturbanceObserver::Predict(double t, const ConstVectorRef& u) {
  ekf_.Predict(t, u);
  SyncViews();
  return x_est_;
}

bool DisturbanceObserver::TryUpdate(double t, const ConstVectorRef& y) {
  const bool ok = ekf_.TryUpdate(t, y);
  SyncViews();
  return ok;
}

const Vector& DisturbanceObserver::Update(double t, const ConstVectorRef& y) {
  ekf_.Update(t, y);
  SyncViews();
  return x_est_;
}

void DisturbanceObserver::SyncViews() {
  if (!impl_) {
    return;
  }
  const Vector& aug = ekf_.state();
  x_est_ = aug.head(impl_->nx);
  d_est_ = aug.tail(impl_->nd);
}

QuantizationNoise::QuantizationNoise(double interval, double bias,
                                     Method method, std::size_t num_channels)
    : interval_(interval),
      bias_(bias),
      method_(method),
      rest_(num_channels, 0.0) {
  if (!(interval_ > 0.0) || !std::isfinite(interval_)) {
    throw std::invalid_argument(
        "QuantizationNoise interval must be finite and > 0");
  }
  if (!std::isfinite(bias_)) {
    throw std::invalid_argument("QuantizationNoise bias must be finite");
  }
}

void QuantizationNoise::ReserveChannels(std::size_t num_channels) {
  if (num_channels > rest_.size()) {
    rest_.resize(num_channels, 0.0);
  }
}

void QuantizationNoise::Reset() {
  for (double& r : rest_) r = 0.0;
}

double QuantizationNoise::Apply(double value, std::size_t channel) {
  if (channel >= rest_.size()) {
    rest_.resize(channel + 1, 0.0);
  }
  if (!std::isfinite(value)) {
    throw std::invalid_argument("QuantizationNoise input value must be finite");
  }
  const double current = value + rest_[channel];
  const double ratio = current / interval_;
  const double n_quants =
      (method_ == Method::kFloor) ? std::floor(ratio) : std::round(ratio);
  const double output = n_quants * interval_;
  const double rem = current - output;
  if (!std::isfinite(output) || !std::isfinite(rem)) {
    throw std::overflow_error("QuantizationNoise arithmetic overflow");
  }
  rest_[channel] = rem;
  return output + bias_;
}

void QuantizationNoise::ApplyInPlace(VectorRef values) {
  const auto n = static_cast<std::size_t>(values.size());
  ReserveChannels(n);
  for (std::size_t i = 0; i < n; ++i) {
    values(static_cast<Eigen::Index>(i)) =
        Apply(values(static_cast<Eigen::Index>(i)), i);
  }
}

}  // namespace ct
