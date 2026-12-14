"""Zero to MPC: Franka Panda SE(3) task-space tracking via PinocchioDynamics."""
import time
import numpy as np
import ct

assert ct.HAS_PINOCCHIO, "Build with Pinocchio enabled to run Panda example"

pin = ct.PinocchioDynamics.from_urdf(ct.models.urdf_path("panda"))
pin.joint_damping = 0.4
nx, nu = pin.nx, pin.nu
dt, N = 0.02, 20
dyn = pin.as_discrete_dynamics(dt, 1, use_semi_implicit=True)

x = np.zeros(nx)
x[:nu] = np.array([0.0, -0.55, 0.0, -2.15, 0.0, 1.60, 0.785])
ee_id = pin.frame_id("ee_frame")
p0, R0 = pin.frame_pose(x[:nu], ee_id)

def ref_fn(t):
    w = 2.0
    p = p0 + np.array([0.06 * np.sin(2 * w * t), 0.12 * np.sin(w * t), 0.05 * (1 - np.cos(w * t))])
    return p, R0

cost = ct.CostModel.composite(nx, nu)
Qp, Qr = np.eye(3) * 600.0, np.eye(3) * 20.0
cost.add_stage_term(pin.create_task_space_pose_time_varying_cost("ee_frame", Qp, Qr, ref_fn, Qp * 2.0, Qr * 2.0))
cost.add_terminal_term(pin.create_task_space_pose_time_varying_cost("ee_frame", Qp, Qr, ref_fn, Qp * 2.0, Qr * 2.0))
Qr_diag = np.diag(np.concatenate([np.full(nu, 0.05), np.full(nu, 0.2)]))
reg = ct.CostTerm.quadratic(Qr_diag, np.eye(nu) * 5e-4, x_ref=x.copy(), Qf=Qr_diag * 2.0)
cost.add_stage_term(reg)
cost.add_terminal_term(reg)

opts = ct.GnmsMPC.default_options()
opts.max_iterations = 4
mpc = ct.GnmsMPC(dyn, cost, N, dt, opts)
mpc.set_input_bounds(-pin.effort_limits(), pin.effort_limits())

times, errs = [], []
for k in range(60):
    t0 = time.perf_counter()
    u0, res = mpc.step(k * dt, x)
    times.append((time.perf_counter() - t0) * 1e3)
    x = dyn.evaluate(k * dt, x, u0)
    pe, _ = pin.frame_pose(x[:nu], ee_id)
    pr, _ = ref_fn((k + 1) * dt)
    if k > 20:
        errs.append(np.linalg.norm(pe - pr))

print(f"[py 03_panda_mpc] avg_mpc={np.mean(times):.2f} ms, max_err={max(errs):.4f} m")
assert max(errs) < 0.04
