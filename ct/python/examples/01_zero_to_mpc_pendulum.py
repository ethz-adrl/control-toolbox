"""Zero-to-MPC 01: Closed-loop pendulum swing-up with ct.

Model:   2-state torque-controlled simple pendulum compiled at import time via
         `ct.compile_ode(..., auto_jacobian=True)`.
State:   x = [theta, omega] (theta = 0 hanging down, theta = pi upright)
Control: u = [tau] bounded to [-14, 14] Nm

Run:
  python3 ct/python/examples/01_zero_to_mpc_pendulum.py
"""

from __future__ import annotations

import time
import numpy as np
import ct


# Key tunable parameters
DT = 0.02
HORIZON = 60          # 1.2 s MPC preview
SIM_STEPS = 150       # 3.0 s closed-loop rollout
TORQUE_LIMIT = 14.0


def main() -> None:
    # 1. JIT-compiled continuous pendulum ODE + RK4 discrete dynamics
    rk4 = ct.compile_ode(
        nx=2,
        nu=1,
        body=(
            "dx[0] = x[1];"
            "dx[1] = (-4.905 * sin(x[0]) - 0.1 * x[1] + u[0]) / 0.333333;"
        ),
        auto_jacobian=True,
    )
    dyn = rk4.as_discrete_dynamics(DT, substeps=2)

    # 2. Quadratic swing-up cost around upright equilibrium [pi, 0]
    cost = ct.CostModel.quadratic(
        Q=np.diag([12.0, 0.8]),
        R=np.array([[0.05]]),
        Qf=np.diag([120.0, 12.0]),
        x_ref=np.array([np.pi, 0.0]),
    )

    # 3. Box-constrained GnmsMPC with fast BoxRiccati QP backend
    opts = ct.GnmsMPC.default_options()
    opts.qp_backend = ct.LQOCBackend.BoxRiccati
    mpc = ct.GnmsMPC(dyn, cost, HORIZON, DT, opts)
    mpc.set_input_bounds(np.array([-TORQUE_LIMIT]), np.array([TORQUE_LIMIT]))

    # 4. Closed-loop MPC rollout from hanging down x = [0, 0]
    x = np.zeros(2)
    solve_times_ms = []
    for k in range(SIM_STEPS):
        t0 = time.perf_counter()
        u0, _ = mpc.step(k * DT, x)
        solve_times_ms.append((time.perf_counter() - t0) * 1e3)
        x = dyn.evaluate(k * DT, x, u0)

    print(
        f"[py 01_pendulum_mpc] final theta={x[0]:.4f} rad, "
        f"avg={np.mean(solve_times_ms):.2f} ms"
    )
    assert abs(x[0] - np.pi) < 0.05


if __name__ == "__main__":
    main()
