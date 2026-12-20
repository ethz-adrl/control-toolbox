#include "ct/mpc.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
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

template <typename Solver>
void ConfigureCommon(Solver& solver, StateFeedbackPolicy& policy,
                     Vector& zero_u, Vector& x_pred, Vector& x_fb, Vector& u_fb,
                     double& t_fb, bool& has_feedback, bool& has_x_pred,
                     bool& has_policy, bool& has_last_time, double& last_time,
                     double& last_shift_time, DiscreteDynamics dynamics,
                     CostModel cost, int horizon, double dt,
                     const SolverOptions& opts) {
  solver.Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
  policy.Resize(solver.nx(), solver.nu(), horizon);
  zero_u = Vector::Zero(solver.nu());
  x_pred = Vector::Zero(solver.nx());
  x_fb = Vector::Zero(solver.nx());
  u_fb = Vector::Zero(solver.nu());
  t_fb = 0.0;
  has_feedback = false;
  has_x_pred = false;
  has_policy = false;
  has_last_time = false;
  last_time = 0.0;
  last_shift_time = 0.0;
}

void ResetFlags(bool& has_last_time, double& last_time, double& last_shift_time,
                bool& has_feedback, bool& has_x_pred, bool& has_policy) {
  has_last_time = false;
  last_time = 0.0;
  last_shift_time = 0.0;
  has_feedback = false;
  has_x_pred = false;
  has_policy = false;
}

template <typename Solver>
void FeedbackCommon(const Solver& solver, const StateFeedbackPolicy& policy,
                    double last_time, bool has_policy, const char* cls_name,
                    const ConstVectorRef& x_now, VectorRef u0, Vector& x_fb,
                    Vector& u_fb, double& t_fb, bool& has_feedback) {
  if (solver.horizon() <= 0 || !has_policy) {
    throw std::runtime_error(std::string(cls_name) +
                             "::Feedback requires Prepare() or Step() first");
  }
  detail::CheckSize(x_now, solver.nx(), "x_now");
  detail::CheckSize(u0, solver.nu(), "u0");
  policy.Evaluate(last_time, x_now, u0);
  if (solver.has_u_bounds()) {
    const Vector& lb = solver.u_lb();
    const Vector& ub = solver.u_ub();
    for (int i = 0; i < solver.nu(); ++i) {
      u0(i) = std::clamp(u0(i), lb(i), ub(i));
    }
  }
  x_fb = x_now;
  u_fb = u0;
  t_fb = last_time;
  has_feedback = true;
}

template <typename Solver>
typename Solver::Result PrepareCommon(Solver& solver,
                                      StateFeedbackPolicy& policy, int shift,
                                      double t_now, Vector& x_pred,
                                      Vector& x_fb, const Vector& u_fb,
                                      double t_fb, bool& has_feedback,
                                      bool& has_x_pred, bool& has_policy) {
  // Split-phase RTI cycle: advance x_pred from the last Feedback() sample
  // across `shift` predicted steps so Solve() warms the next control policy
  // before the next measurement arrives, keeping Feedback() O(nx * nu).
  if (has_feedback) {
    if (shift <= 0) {
      x_pred = x_fb;
    } else {
      solver.dynamics().Evaluate(t_fb, x_fb, u_fb, x_pred);
      double t_cur = t_fb + solver.dt();
      const int steps = std::min(shift, solver.horizon());
      for (int s = 1; s < steps; ++s) {
        x_fb = x_pred;
        const auto u_idx = static_cast<std::size_t>(s - 1);
        solver.dynamics().Evaluate(t_cur, x_fb, solver.u_trajectory()[u_idx],
                                   x_pred);
        t_cur += solver.dt();
      }
    }
    has_x_pred = true;
  } else if (!has_x_pred) {
    x_pred = solver.x_trajectory()[0];
  }
  const typename Solver::Result res = solver.Solve(x_pred, policy, t_now);
  has_policy = true;
  has_feedback = false;
  return res;
}

}  // namespace

MPC::Options MPC::DefaultOptions() { return SolverOptions::Mpc(); }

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
  ConfigureCommon(solver_, policy_, zero_u_, x_pred_, x_fb_, u_fb_, t_fb_,
                  has_feedback_, has_x_pred_, has_policy_, has_last_time_,
                  last_time_, last_shift_time_, std::move(dynamics),
                  std::move(cost), horizon, dt, opts);
}

void MPC::Reset() {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("MPC is unconfigured");
  }
  ResetFlags(has_last_time_, last_time_, last_shift_time_, has_feedback_,
             has_x_pred_, has_policy_);
  x_pred_.setZero();
  solver_.SetConstantInitialGuess(zero_u_);
}

void MPC::Reset(const ConstVectorRef& u_init) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("MPC is unconfigured");
  }
  ResetFlags(has_last_time_, last_time_, last_shift_time_, has_feedback_,
             has_x_pred_, has_policy_);
  x_pred_.setZero();
  if (u_init.size() > 0) {
    detail::CheckSize(u_init, solver_.nu(), "u_init");
    solver_.SetConstantInitialGuess(u_init);
  } else {
    solver_.SetConstantInitialGuess(zero_u_);
  }
}

void MPC::Reset(const ConstVectorRef& x0, const std::vector<Vector>& u_init,
                double /*t0*/) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("MPC is unconfigured");
  }
  detail::CheckSize(x0, solver_.nx(), "x0");
  ResetFlags(has_last_time_, last_time_, last_shift_time_, has_feedback_,
             has_x_pred_, has_policy_);
  x_pred_ = x0;
  has_x_pred_ = true;
  solver_.SetInitialGuess(u_init);
}

int MPC::UpdateClockAndShift(double t_now) {
  const int shift =
      ComputeShiftSteps(t_now, &has_last_time_, &last_time_, &last_shift_time_,
                        solver_.dt(), solver_.horizon());
  if (shift > 0) {
    solver_.ShiftWarmStart(shift);
  }
  return shift;
}

// Full closed-loop MPC tick: advance warm-start horizon, solve bounded iLQR
// from x_now at t_now, and evaluate Feedback(x_now, u0).
ILQR::Result MPC::Step(double t_now, const ConstVectorRef& x_now,
                       VectorRef u0) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("MPC is unconfigured");
  }
  detail::CheckSize(x_now, solver_.nx(), "x_now");
  detail::CheckSize(u0, solver_.nu(), "u0");

  UpdateClockAndShift(t_now);
  const ILQR::Result res = solver_.Solve(x_now, policy_, t_now);
  has_policy_ = true;
  Feedback(x_now, u0);
  return res;
}

ILQR::Result MPC::Prepare(double t_now) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("MPC is unconfigured");
  }
  const int shift = UpdateClockAndShift(t_now);
  return PrepareCommon(solver_, policy_, shift, t_now, x_pred_, x_fb_, u_fb_,
                       t_fb_, has_feedback_, has_x_pred_, has_policy_);
}

void MPC::Feedback(const ConstVectorRef& x_now, VectorRef u0) const {
  FeedbackCommon(solver_, policy_, last_time_, has_policy_, "MPC", x_now, u0,
                 x_fb_, u_fb_, t_fb_, has_feedback_);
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
  ConfigureCommon(solver_, policy_, zero_u_, x_pred_, x_fb_, u_fb_, t_fb_,
                  has_feedback_, has_x_pred_, has_policy_, has_last_time_,
                  last_time_, last_shift_time_, std::move(dynamics),
                  std::move(cost), horizon, dt, opts);
}

void GnmsMPC::Reset() {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  ResetFlags(has_last_time_, last_time_, last_shift_time_, has_feedback_,
             has_x_pred_, has_policy_);
  x_pred_.setZero();
  solver_.SetConstantInitialGuess(x_pred_, zero_u_, 0.0);
}

void GnmsMPC::Reset(const ConstVectorRef& u_init) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  ResetFlags(has_last_time_, last_time_, last_shift_time_, has_feedback_,
             has_x_pred_, has_policy_);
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
  ResetFlags(has_last_time_, last_time_, last_shift_time_, has_feedback_,
             has_x_pred_, has_policy_);
  x_pred_ = x0;
  has_x_pred_ = true;
  solver_.SetControlInitialGuess(x0, u_init, t0);
}

void GnmsMPC::Reset(const std::vector<Vector>& x_init,
                    const std::vector<Vector>& u_init) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  ResetFlags(has_last_time_, last_time_, last_shift_time_, has_feedback_,
             has_x_pred_, has_policy_);
  x_pred_ = x_init.empty() ? Vector::Zero(solver_.nx()) : x_init[0];
  has_x_pred_ = !x_init.empty();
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

GNMS::Result GnmsMPC::Prepare(double t_now) {
  if (solver_.horizon() <= 0) {
    throw std::runtime_error("GnmsMPC is unconfigured");
  }
  const int shift = UpdateClockAndShift(t_now);
  return PrepareCommon(solver_, policy_, shift, t_now, x_pred_, x_fb_, u_fb_,
                       t_fb_, has_feedback_, has_x_pred_, has_policy_);
}

void GnmsMPC::Feedback(const ConstVectorRef& x_now, VectorRef u0) const {
  FeedbackCommon(solver_, policy_, last_time_, has_policy_, "GnmsMPC", x_now,
                 u0, x_fb_, u_fb_, t_fb_, has_feedback_);
}

}  // namespace ct
