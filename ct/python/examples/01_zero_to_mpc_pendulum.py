"""Zero-to-MPC 01: Torque-constrained double pendulum swing-up with ct.

Model:       4-state double pendulum compiled at import time via
             `ct.compile_ode(..., auto_jacobian=True)` matching
             `ct::models::double_pendulum::Parameters`.
State:       x = [q1, q2, dq1, dq2] (q = [0, 0] down, [pi, 0] upright)
Control:     u = [tau1, tau2] bounded to |tau1| <= 2.8 Nm, |tau2| <= 1.1 Nm
             (well below the 8.34 Nm / 1.96 Nm horizontal gravity torques,
             requiring back-and-forth energy pumping).

Run:
  python3 ct/python/examples/01_zero_to_mpc_pendulum.py
"""

from __future__ import annotations

import time
import numpy as np
import ct


# Key tunable parameters
DT = 0.025
HORIZON = 96          # 2.40 s MPC preview
SIM_STEPS = 160       # 4.00 s closed-loop rollout
U_LIMIT = np.array([2.8, 1.1])

DOUBLE_PENDULUM_BODY = """
  const auto c2 = cos(x[1]), s2 = sin(x[1]), s1 = sin(x[0]), s12 = sin(x[0] + x[1]);
  const auto m11 = 0.025 + 0.020 + 0.0625 + 0.8 * (0.25 + 0.0625 + 0.25 * c2);
  const auto m12 = 0.020 + 0.8 * (0.0625 + 0.125 * c2);
  const auto m22 = 0.020 + 0.8 * 0.0625;
  const auto h = -0.8 * 0.5 * 0.25 * s2;
  const auto rhs1 = u[0] - 0.05 * x[2] - h * (2.0 * x[2] * x[3] + x[3] * x[3])
                      - ((0.25 + 0.4) * 9.81 * s1 + 0.2 * 9.81 * s12);
  const auto rhs2 = u[1] - 0.05 * x[3] + h * x[2] * x[2] - 0.2 * 9.81 * s12;
  const auto det = m11 * m22 - m12 * m12;
  dx[0] = x[2];
  dx[1] = x[3];
  dx[2] = (m22 * rhs1 - m12 * rhs2) / det;
  dx[3] = (-m12 * rhs1 + m11 * rhs2) / det;
"""


def main() -> None:
    # 1. JIT-compiled double pendulum ODE + RK4 discrete dynamics
    rk4 = ct.compile_ode(nx=4, nu=2, body=DOUBLE_PENDULUM_BODY, auto_jacobian=True)
    dyn = rk4.as_discrete_dynamics(DT, substeps=2)

    # 2. Quadratic swing-up cost around upright equilibrium [pi, 0, 0, 0]
    cost = ct.CostModel.quadratic(
        Q=np.diag([10.0, 6.0, 0.3, 0.2]),
        R=np.diag([0.01, 0.02]),
        Qf=np.diag([400.0, 250.0, 30.0, 20.0]),
        x_ref=np.array([np.pi, 0.0, 0.0, 0.0]),
    )

    # 3. Box-constrained GnmsMPC (BoxRiccati QP backend)
    opts = ct.GnmsMPC.default_options()
    opts.qp_backend = ct.LQOCBackend.BoxRiccati
    opts.max_iterations = 4
    opts.num_threads = 2
    mpc = ct.GnmsMPC(dyn, cost, HORIZON, DT, opts)
    mpc.set_input_bounds(-U_LIMIT, U_LIMIT)

    # 4. Closed-loop MPC rollout from hanging down x = [0, 0, 0, 0]
    x = np.zeros(4)
    solve_times_ms = []
    for k in range(SIM_STEPS):
        t0 = time.perf_counter()
        u0, _ = mpc.step(k * DT, x)
        solve_times_ms.append((time.perf_counter() - t0) * 1e3)
        x = dyn.evaluate(k * DT, x, u0)

    upright_err = float(np.linalg.norm(x[:2] - np.array([np.pi, 0.0])))
    print(
        f"[py 01_pendulum_mpc] final q=({x[0]:.4f}, {x[1]:.4f}) rad, "
        f"err={upright_err:.4f} rad, avg={np.mean(solve_times_ms):.2f} ms"
    )
    assert upright_err < 0.05


if __name__ == "__main__":
    main()
