#include "ct/mpc.hpp"

#include <algorithm>
#include <cmath>

namespace ct {

MPC::MPC(DiscreteDynamics dynamics, CostModel cost, int horizon, double dt,
         const ILQR::Options& opts) {
  Configure(std::move(dynamics), std::move(cost), horizon, dt, opts);
}

void MPC::Configure(DiscreteDynamics dynamics, CostModel cost, int horizon,
                    double dt, const ILQR::Options& opts) {
  ILQR::Options mpc_opts = opts;
  if (mpc_opts.max_iterations == 50) {
    mpc_opts.max_iterations = 10;
  }
  solver_.Configure(std::move(dynamics), std::move(cost), horizon, dt,
                    mpc_opts);
  policy_.Resize(solver_.nx(), solver_.nu(), horizon);
  has_last_time_ = false;
  last_time_ = 0.0;
}

void MPC::Reset(const ConstVectorRef& u_init) {
  has_last_time_ = false;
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

  if (has_last_time_ && t_now > last_time_) {
    const int shift =
        static_cast<int>(std::llround((t_now - last_time_) / solver_.dt()));
    if (shift > 0) {
      solver_.ShiftWarmStart(shift);
    }
  }
  last_time_ = t_now;
  has_last_time_ = true;

  ILQR::Result res = solver_.Solve(x_now, policy_, t_now);
  u0 = solver_.u_trajectory().front();
  return res;
}

}  // namespace ct
