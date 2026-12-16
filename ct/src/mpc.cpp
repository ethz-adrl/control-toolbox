#include "ct/mpc.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ct {

namespace {

// Maps elapsed wall/sim time (t_now - last_time) onto integer horizon
// steps so the previous open-loop trajectory/dual warm start aligns with t_now.
int ComputeShiftSteps(double t_now, bool* has_last_time, double* last_time,
                      double dt) {
  int shift = 0;
  if (*has_last_time) {
    if (t_now < *last_time) {
      throw std::invalid_argument(
          "MPC time moved backwards; call Reset() before replaying");
    }
    shift = static_cast<int>(std::llround((t_now - *last_time) / dt));
  }
  *last_time = t_now;
  *has_last_time = true;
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
}

void MPC::Reset() {
  has_last_time_ = false;
  last_time_ = 0.0;
  solver_.SetConstantInitialGuess(zero_u_);
}

void MPC::Reset(const ConstVectorRef& u_init) {
  has_last_time_ = false;
  last_time_ = 0.0;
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
  detail::CheckSize(x_now, solver_.nx(), "x_now");
  detail::CheckSize(u0, solver_.nu(), "u0");

  const int shift =
      ComputeShiftSteps(t_now, &has_last_time_, &last_time_, solver_.dt());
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
  has_last_time_ = false;
  last_time_ = 0.0;
}

void GnmsMPC::Reset() {
  has_last_time_ = false;
  last_time_ = 0.0;
  const Vector& x_cur = solver_.x_trajectory()[0];
  solver_.SetConstantInitialGuess(x_cur, zero_u_, 0.0);
}

void GnmsMPC::Reset(const ConstVectorRef& u_init) {
  has_last_time_ = false;
  last_time_ = 0.0;
  const Vector& x_cur = solver_.x_trajectory()[0];
  if (u_init.size() > 0) {
    detail::CheckSize(u_init, solver_.nu(), "u_init");
    solver_.SetConstantInitialGuess(x_cur, u_init, 0.0);
  } else {
    solver_.SetConstantInitialGuess(x_cur, zero_u_, 0.0);
  }
}

void GnmsMPC::Reset(const ConstVectorRef& x0, const std::vector<Vector>& u_init,
                    double t0) {
  has_last_time_ = false;
  last_time_ = 0.0;
  solver_.SetControlInitialGuess(x0, u_init, t0);
}

void GnmsMPC::Reset(const std::vector<Vector>& x_init,
                    const std::vector<Vector>& u_init) {
  has_last_time_ = false;
  last_time_ = 0.0;
  solver_.SetInitialGuess(x_init, u_init);
}

int GnmsMPC::UpdateClockAndShift(double t_now) {
  const int shift =
      ComputeShiftSteps(t_now, &has_last_time_, &last_time_, solver_.dt());
  if (shift > 0) {
    solver_.ShiftWarmStart(shift);
  }
  return shift;
}

GNMS::Result GnmsMPC::Step(double t_now, const ConstVectorRef& x_now,
                           VectorRef u0) {
  detail::CheckSize(x_now, solver_.nx(), "x_now");
  detail::CheckSize(u0, solver_.nu(), "u0");

  UpdateClockAndShift(t_now);
  GNMS::Result res = solver_.Solve(x_now, policy_, t_now);
  Feedback(x_now, u0);
  return res;
}

// Real-Time Iteration (RTI) prepare phase: shift warm start and run a bounded
// GNMS pass starting from the predicted state x_pred_ = x_nom[0] BEFORE the
// new state measurement arrives.
GNMS::Result GnmsMPC::Prepare(double t_now) {
  UpdateClockAndShift(t_now);
  x_pred_ = solver_.x_trajectory()[0];
  return solver_.Solve(x_pred_, policy_, t_now);
}

// Real-Time Iteration (RTI) feedback phase: evaluate the already-computed
// linear feedback policy u0 = u_nom[0] + L_0 * (x_now - x_pred) and clamp,
// giving microsecond latency upon state arrival.
void GnmsMPC::Feedback(const ConstVectorRef& x_now, VectorRef u0) const {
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
}

}  // namespace ct
