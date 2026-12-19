#include "ct/mpc.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace ct {

namespace {

// Maps elapsed wall/sim time (t_now - last_shift_time) onto integer horizon
// steps without dropping sub-dt remainders so high-rate controllers (dt_ctrl <
// 0.5 * dt) still shift cleanly and avoid time drift.
int ComputeShiftSteps(double t_now, bool* has_last_time, double* last_time,
                      double* last_shift_time, double dt, int horizon) {
  if (!std::isfinite(t_now)) {
    throw std::invalid_argument("MPC time t_now must be finite");
  }
  int shift = 0;
  if (*has_last_time) {
    if (t_now < *last_time) {
      throw std::invalid_argument(
          "MPC time moved backwards; call Reset() before replaying");
    }
    const double steps_real = (t_now - *last_shift_time) / dt;
    if (steps_real >= static_cast<double>(horizon)) {
      shift = horizon;
      *last_shift_time = t_now;
    } else if (steps_real > 0.0) {
      const auto rounded = static_cast<std::int64_t>(std::llround(steps_real));
      shift = static_cast<int>(std::clamp<std::int64_t>(
          rounded, std::int64_t{0}, static_cast<std::int64_t>(horizon)));
      *last_shift_time += static_cast<double>(shift) * dt;
    }
  } else {
    *last_shift_time = t_now;
    *has_last_time = true;
  }
  *last_time = t_now;
  return shift;
}

}  // namespace

ILQR::Options MPC::DefaultOptions() {
  ILQR::Options opts;
  opts.max_iterations = 1;
  opts.hpipm_max_iter = 25;
  opts.hpipm_tol = 1e-3;
  opts.soft_x_bounds = true;
  opts.x_slack_l1 = 500.0;
  opts.x_slack_l2 = 100.0;
  return opts;
}

MPC::MPC(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt)
    : MPC(std::move(dynamics), std::move(cost), horizon, dt, DefaultOptions()) {
}

MPC::MPC(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
         const ILQR::Options& opts) {
  Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
}

void MPC::Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                    double dt) {
  Configure(std::move(dynamics), std::move(cost), horizon, dt,
            DefaultOptions());
}

void MPC::Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                    double dt, const ILQR::Options& opts) {
  solver_.Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
  policy_.Resize(solver_.nx(), solver_.nu(), horizon);
  zero_u_ = Vector::Zero(solver_.nu());
  has_last_time_ = false;
  last_time_ = 0.0;
  last_shift_time_ = 0.0;
}

void MPC::Reset() {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("MPC is unconfigured");
  }
  has_last_time_ = false;
  last_time_ = 0.0;
  last_shift_time_ = 0.0;
  solver_.SetConstantInitialGuess(zero_u_);
}

void MPC::Reset(const ConstVectorRef& u_init) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("MPC is unconfigured");
  }
  has_last_time_ = false;
  last_time_ = 0.0;
  last_shift_time_ = 0.0;
  if (u_init.size() > 0) {
    solver_.SetConstantInitialGuess(u_init);
  } else {
    solver_.SetConstantInitialGuess(zero_u_);
  }
}

// Full closed-loop MPC tick: advance warm-start horizon, solve bounded iLQR
// from x_now at t_now, and return the first control input u0.
ILQR::Result MPC::Step(double t_now, const ConstVectorRef& x_now,
                       VectorRef u0) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("MPC is unconfigured");
  }
  detail::CheckSize(x_now, solver_.nx(), "x_now");
  detail::CheckSize(u0, solver_.nu(), "u0");

  const int shift =
      ComputeShiftSteps(t_now, &has_last_time_, &last_time_, &last_shift_time_,
                        solver_.dt(), solver_.horizon());
  if (shift > 0) {
    solver_.ShiftWarmStart(shift);
  }

  ILQR::Result res = solver_.Solve(x_now, policy_, t_now);
  policy_.Evaluate(t_now, x_now, u0);
  return res;
}

GnmsMPC::GnmsMPC(DiscreteDynamics dynamics, CostModel cost, int horizon,
                 double dt)
    : GnmsMPC(std::move(dynamics), std::move(cost), horizon, dt,
              DefaultOptions()) {}

GnmsMPC::GnmsMPC(DiscreteDynamics dynamics, CostModel cost, int horizon,
                 double dt, const GNMS::Options& opts) {
  Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
}

void GnmsMPC::Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                        double dt) {
  Configure(std::move(dynamics), std::move(cost), horizon, dt,
            DefaultOptions());
}

void GnmsMPC::Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                        double dt, const GNMS::Options& opts) {
  solver_.Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
  policy_.Resize(solver_.nx(), solver_.nu(), horizon);
  zero_u_ = Vector::Zero(solver_.nu());
  x_pred_ = Vector::Zero(solver_.nx());
  x_fb_ = Vector::Zero(solver_.nx());
  u_fb_ = Vector::Zero(solver_.nu());
  t_fb_ = 0.0;
  has_feedback_ = false;
  has_policy_ = false;
  has_last_time_ = false;
  last_time_ = 0.0;
  last_shift_time_ = 0.0;
}

void GnmsMPC::Reset() {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  has_last_time_ = false;
  last_time_ = 0.0;
  last_shift_time_ = 0.0;
  has_feedback_ = false;
  has_policy_ = false;
  x_pred_.setZero();
  solver_.SetConstantInitialGuess(x_pred_, zero_u_, 0.0);
}

void GnmsMPC::Reset(const ConstVectorRef& u_init) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  has_last_time_ = false;
  last_time_ = 0.0;
  last_shift_time_ = 0.0;
  has_feedback_ = false;
  has_policy_ = false;
  x_pred_.setZero();
  if (u_init.size() > 0) {
    detail::CheckSize(u_init, solver_.nu(), "u_init");
    solver_.SetConstantInitialGuess(x_pred_, u_init, 0.0);
  } else {
    solver_.SetConstantInitialGuess(x_pred_, zero_u_, 0.0);
  }
}

void GnmsMPC::Reset(const ConstVectorRef& x0, const std::vector<Vector>& u_init,
                    double t0) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  has_last_time_ = false;
  last_time_ = 0.0;
  last_shift_time_ = 0.0;
  has_feedback_ = false;
  has_policy_ = false;
  solver_.SetControlInitialGuess(x0, u_init, t0);
}

void GnmsMPC::Reset(const std::vector<Vector>& x_init,
                    const std::vector<Vector>& u_init) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  has_last_time_ = false;
  last_time_ = 0.0;
  last_shift_time_ = 0.0;
  has_feedback_ = false;
  has_policy_ = false;
  solver_.SetInitialGuess(x_init, u_init);
}

int GnmsMPC::UpdateClockAndShift(double t_now) {
  const int shift =
      ComputeShiftSteps(t_now, &has_last_time_, &last_time_, &last_shift_time_,
                        solver_.dt(), solver_.horizon());
  if (shift > 0) {
    solver_.ShiftWarmStart(shift);
  }
  return shift;
}

GNMS::Result GnmsMPC::Step(double t_now, const ConstVectorRef& x_now,
                           VectorRef u0) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  detail::CheckSize(x_now, solver_.nx(), "x_now");
  detail::CheckSize(u0, solver_.nu(), "u0");

  UpdateClockAndShift(t_now);
  GNMS::Result res = solver_.Solve(x_now, policy_, t_now);
  has_policy_ = true;
  Feedback(x_now, u0);
  return res;
}

// Real-Time Iteration (RTI) prepare phase: shift warm start and run a bounded
// GNMS pass starting from the predicted state (propagated from the most recent
// Feedback(x_now, u0) measurement when available) BEFORE the next measurement
// arrives.
GNMS::Result GnmsMPC::Prepare(double t_now) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  const int shift = UpdateClockAndShift(t_now);
  if (has_feedback_) {
    if (shift <= 0) {
      x_pred_ = x_fb_;
    } else {
      solver_.dynamics().Evaluate(t_fb_, x_fb_, u_fb_, x_pred_);
      double t_cur = t_fb_ + solver_.dt();
      const int steps = std::min(shift, solver_.horizon());
      for (int s = 1; s < steps; ++s) {
        x_fb_ = x_pred_;
        const auto u_idx = static_cast<std::size_t>(s - 1);
        solver_.dynamics().Evaluate(t_cur, x_fb_, solver_.u_trajectory()[u_idx],
                                    x_pred_);
        t_cur += solver_.dt();
      }
    }
  } else {
    x_pred_ = solver_.x_trajectory()[0];
  }
  const GNMS::Result res = solver_.Solve(x_pred_, policy_, t_now);
  has_policy_ = true;
  has_feedback_ = false;
  return res;
}

// Real-Time Iteration (RTI) feedback phase: evaluate the already-computed
// linear feedback policy u0 = u_nom[0] + L_0 * (x_now - x_pred) and clamp,
// recording (t, x_now, u0) so the next Prepare() closes the loop.
void GnmsMPC::Feedback(const ConstVectorRef& x_now, VectorRef u0) const {
  if (solver_.horizon() <= 0 || !has_policy_) {
    throw std::runtime_error(
        "GnmsMPC::Feedback requires Prepare() or Step() first");
  }
  detail::CheckSize(x_now, solver_.nx(), "x_now");
  detail::CheckSize(u0, solver_.nu(), "u0");
  policy_.Evaluate(last_time_, x_now, u0);
  if (solver_.has_u_bounds()) {
    const Vector& lb = solver_.u_lb();
    const Vector& ub = solver_.u_ub();
    for (int i = 0; i < solver_.nu(); ++i) {
      u0(i) = std::clamp(u0(i), lb(i), ub(i));
    }
  }
  x_fb_ = x_now;
  u_fb_ = u0;
  t_fb_ = last_time_;
  has_feedback_ = true;
}

}  // namespace ct
