#include "ct/control.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ct {

PID::PID(const Parameters& params) { SetParameters(params); }

void PID::SetParameters(const Parameters& params) {
  if (!std::isfinite(params.kp) || !std::isfinite(params.ki) ||
      !std::isfinite(params.kd)) {
    throw std::invalid_argument("PID gains must be finite");
  }
  if (std::isnan(params.u_min) || std::isnan(params.u_max) ||
      params.u_min > params.u_max) {
    throw std::invalid_argument("PID u_min must be <= u_max and non-NaN");
  }
  if (std::isnan(params.i_max)) {
    throw std::invalid_argument("PID i_max must not be NaN");
  }
  if (!std::isfinite(params.dt) || params.dt <= 0.0) {
    throw std::invalid_argument("PID dt must be finite and > 0");
  }
  params_ = params;
}

void PID::SetSetpoint(double state, double derivative) {
  setpoint_.state = state;
  setpoint_.derivative = derivative;
}

void PID::Reset() {
  previous_state_ = 0.0;
  integral_error_ = 0.0;
  has_previous_state_ = false;
}

void PID::Reset(double initial_state, double initial_integral) {
  previous_state_ = initial_state;
  integral_error_ = initial_integral;
  has_previous_state_ = true;
}

double PID::ApplyControl(double error, double d_error, double dt) {
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("PID dt must be finite and > 0");
  }

  double candidate_integral = integral_error_;
  if (params_.ki != 0.0) {
    candidate_integral += error * dt;
    if (std::isfinite(params_.i_max)) {
      const double max_i = std::abs(params_.i_max);
      candidate_integral = std::clamp(candidate_integral, -max_i, max_i);
    }
  }

  const double raw_u = params_.kp * error + params_.ki * candidate_integral +
                       params_.kd * d_error;
  const double clamped_u = std::clamp(raw_u, params_.u_min, params_.u_max);

  // Conditional integration anti-windup: freeze integrator when saturated and
  // integral action pushes further into saturation.
  if (params_.anti_windup && clamped_u != raw_u) {
    const double i_drive = params_.ki * error;
    const bool pushing_high = (raw_u > params_.u_max) && (i_drive > 0.0);
    const bool pushing_low = (raw_u < params_.u_min) && (i_drive < 0.0);
    if (!pushing_high && !pushing_low) {
      integral_error_ = candidate_integral;
    }
  } else {
    integral_error_ = candidate_integral;
  }

  return clamped_u;
}

double PID::Compute(double state, double derivative, double dt) {
  const double step_dt = (dt == -1.0) ? params_.dt : dt;
  if (!std::isfinite(step_dt) || step_dt <= 0.0) {
    throw std::invalid_argument("PID dt must be finite and > 0");
  }
  const double error = setpoint_.state - state;
  const double d_error = setpoint_.derivative - derivative;
  previous_state_ = state;
  has_previous_state_ = true;
  return ApplyControl(error, d_error, step_dt);
}

double PID::ComputeFromState(double state, double dt) {
  const double step_dt = (dt == -1.0) ? params_.dt : dt;
  if (!std::isfinite(step_dt) || step_dt <= 0.0) {
    throw std::invalid_argument("PID dt must be finite and > 0");
  }
  double state_derivative = 0.0;
  if (has_previous_state_) {
    state_derivative = (state - previous_state_) / step_dt;
  }
  return Compute(state, state_derivative, step_dt);
}

StateFeedbackPolicy::StateFeedbackPolicy(int nx, int nu, int num_steps,
                                         InterpolationType interp)
    : interp_(interp) {
  Resize(nx, nu, num_steps);
}

void StateFeedbackPolicy::Resize(int nx, int nu, int num_steps) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  detail::CheckPositive(num_steps, "num_steps");

  nx_ = nx;
  nu_ = nu;
  num_steps_ = num_steps;

  const auto steps = static_cast<std::size_t>(num_steps);
  t_.assign(steps, 0.0);
  x_ref_.assign(steps, Vector::Zero(nx));
  u_ff_.assign(steps, Vector::Zero(nu));
  K_.assign(steps, Matrix::Zero(nu, nx));

  dx_scratch_.resize(nx);
  x_ref_scratch_.resize(nx);
  u_ff_scratch_.resize(nu);
  K_scratch_.resize(nu, nx);
}

void StateFeedbackPolicy::SetTrajectory(std::vector<double> t,
                                        std::vector<Vector> x_ref,
                                        std::vector<Vector> u_ff,
                                        std::vector<Matrix> K,
                                        InterpolationType interp) {
  if (t.empty() || t.size() != x_ref.size() || t.size() != u_ff.size() ||
      t.size() != K.size()) {
    throw std::invalid_argument(
        "StateFeedbackPolicy trajectory vectors must be non-empty and same "
        "size");
  }

  const int nx = static_cast<int>(x_ref.front().size());
  const int nu = static_cast<int>(u_ff.front().size());
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");

  for (size_t i = 0; i < t.size(); ++i) {
    if (!std::isfinite(t[i])) {
      throw std::invalid_argument(
          "StateFeedbackPolicy time grid entries must be finite");
    }
    if (i > 0 && t[i] < t[i - 1]) {
      throw std::invalid_argument(
          "StateFeedbackPolicy time grid must be non-decreasing");
    }
    detail::CheckSize(x_ref[i], nx, "x_ref[i]");
    detail::CheckSize(u_ff[i], nu, "u_ff[i]");
    detail::CheckShape(K[i], nu, nx, "K[i]");
  }

  nx_ = nx;
  nu_ = nu;
  num_steps_ = static_cast<int>(t.size());
  interp_ = interp;
  t_ = std::move(t);
  x_ref_ = std::move(x_ref);
  u_ff_ = std::move(u_ff);
  K_ = std::move(K);

  dx_scratch_.resize(nx_);
  x_ref_scratch_.resize(nx_);
  u_ff_scratch_.resize(nu_);
  K_scratch_.resize(nu_, nx_);
}

void StateFeedbackPolicy::SetTimeStep(int idx, double t,
                                      const ConstVectorRef& x_ref,
                                      const ConstVectorRef& u_ff,
                                      const ConstMatrixRef& K) {
  if (idx < 0 || idx >= num_steps_) {
    throw std::out_of_range("StateFeedbackPolicy step index out of range");
  }
  if (!std::isfinite(t)) {
    throw std::invalid_argument("StateFeedbackPolicy time must be finite");
  }
  detail::CheckSize(x_ref, nx_, "x_ref");
  detail::CheckSize(u_ff, nu_, "u_ff");
  detail::CheckShape(K, nu_, nx_, "K");
  const auto u_idx = static_cast<std::size_t>(idx);
  t_[u_idx] = t;
  x_ref_[u_idx] = x_ref;
  u_ff_[u_idx] = u_ff;
  K_[u_idx] = K;
}

void StateFeedbackPolicy::Evaluate(double t, const ConstVectorRef& x,
                                   VectorRef u) const {
  if (num_steps_ <= 0) {
    throw std::runtime_error("StateFeedbackPolicy is uninitialized");
  }
  if (!std::isfinite(t)) {
    throw std::invalid_argument(
        "StateFeedbackPolicy evaluation time must be finite");
  }
  detail::CheckSize(x, nx_, "x");
  detail::CheckSize(u, nu_, "u");

  if (num_steps_ == 1 || t <= t_.front()) {
    dx_scratch_.noalias() = x - x_ref_.front();
    u.noalias() = u_ff_.front() + K_.front() * dx_scratch_;
    return;
  }
  if (t >= t_.back()) {
    dx_scratch_.noalias() = x - x_ref_.back();
    u.noalias() = u_ff_.back() + K_.back() * dx_scratch_;
    return;
  }

  auto upper = std::ranges::upper_bound(t_, t);
  const auto idx_hi = static_cast<size_t>(std::distance(t_.begin(), upper));
  if (idx_hi == 0 || idx_hi >= t_.size()) {
    throw std::runtime_error("StateFeedbackPolicy time grid is invalid");
  }
  const size_t idx_lo = idx_hi - 1;

  if (interp_ == InterpolationType::kZeroOrderHold ||
      t_[idx_hi] <= t_[idx_lo]) {
    dx_scratch_.noalias() = x - x_ref_[idx_lo];
    u.noalias() = u_ff_[idx_lo] + K_[idx_lo] * dx_scratch_;
    return;
  }

  const double alpha = (t - t_[idx_lo]) / (t_[idx_hi] - t_[idx_lo]);
  const double one_minus_alpha = 1.0 - alpha;

  x_ref_scratch_.noalias() =
      one_minus_alpha * x_ref_[idx_lo] + alpha * x_ref_[idx_hi];
  u_ff_scratch_.noalias() =
      one_minus_alpha * u_ff_[idx_lo] + alpha * u_ff_[idx_hi];
  K_scratch_.noalias() = one_minus_alpha * K_[idx_lo] + alpha * K_[idx_hi];

  dx_scratch_.noalias() = x - x_ref_scratch_;
  u.noalias() = u_ff_scratch_ + K_scratch_ * dx_scratch_;
}

}  // namespace ct
