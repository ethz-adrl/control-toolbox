#include "ct/mpc.hpp"

#include <cmath>
#include <stdexcept>

namespace ct {

ILQR::Options MPC::DefaultOptions() {
  ILQR::Options opts;
  opts.max_iterations = 10;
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
  has_last_time_ = false;
  last_time_ = 0.0;
}

void MPC::Reset(const ConstVectorRef& u_init) {
  has_last_time_ = false;
  last_time_ = 0.0;
  if (u_init.size() > 0) {
    solver_.SetConstantInitialGuess(u_init);
  } else {
    solver_.SetConstantInitialGuess(Vector::Zero(solver_.nu()));
  }
}

ILQR::Result MPC::Step(double t_now, const ConstVectorRef& x_now,
                       VectorRef u0) {
  detail::CheckSize(x_now, solver_.nx(), "x_now");
  detail::CheckSize(u0, solver_.nu(), "u0");

  if (has_last_time_) {
    if (t_now < last_time_) {
      throw std::invalid_argument(
          "MPC::Step time moved backwards; call Reset() before replaying");
    }
    const int shift =
        static_cast<int>(std::llround((t_now - last_time_) / solver_.dt()));
    if (shift > 0) {
      solver_.ShiftWarmStart(shift);
    }
  }
  last_time_ = t_now;
  has_last_time_ = true;

  ILQR::Result res = solver_.Solve(x_now, policy_, t_now);
  policy_.Evaluate(t_now, x_now, u0);
  return res;
}

}  // namespace ct
