"""Zero to MPC: Closed-loop pendulum swing-up with ct in ~30 lines."""
import time
import numpy as np
import ct

dt, N = 0.02, 60
rk4 = ct.compile_ode(
    2, 1,
    body="dx[0] = x[1]; dx[1] = (-4.905 * sin(x[0]) - 0.1 * x[1] + u[0]) / 0.333333;",
    auto_jacobian=True,
)
dyn = rk4.as_discrete_dynamics(dt, 2)
cost = ct.CostModel.quadratic(
    np.diag([12.0, 0.8]), np.array([[0.05]]), np.diag([120.0, 12.0]),
    x_ref=np.array([np.pi, 0.0]),
)
opts = ct.GnmsMPC.default_options()
opts.qp_backend = ct.LQOCBackend.BoxRiccati
mpc = ct.GnmsMPC(dyn, cost, N, dt, opts)
mpc.set_input_bounds(np.array([-14.0]), np.array([14.0]))

x = np.zeros(2)
times = []
for k in range(150):
    t0 = time.perf_counter()
    u0, res = mpc.step(k * dt, x)
    times.append((time.perf_counter() - t0) * 1e3)
    x = dyn.evaluate(k * dt, x, u0)

print(f"[py 01_pendulum_mpc] final theta={x[0]:.4f} rad, avg={np.mean(times):.2f} ms")
assert abs(x[0] - np.pi) < 0.05
