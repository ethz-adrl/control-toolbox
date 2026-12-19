"""Zero-to-MPC 03: Franka Panda SE(3) task-space figure-8 tracking via Pinocchio.

Model:   7-DOF Franka Emika Panda (`ct.models.urdf_path("panda")`, nx=14, nu=7)
Cost:    `create_task_space_pose_time_varying_cost` using exact SO(3) log error
Solver:  `ct.GnmsMPC` with ±`pin.effort_limits()` torque bounds

Run:
  python3 ct/python/examples/03_panda_taskspace_mpc.py
"""

from __future__ import annotations

import time
import numpy as np
import ct


# Key tunable parameters
DT = 0.02
HORIZON = 20          # 0.40 s MPC preview
SIM_STEPS = 60        # 1.20 s receding-horizon rollout
OMEGA_FIG8 = 2.0      # Lissajous frequency (rad/s)


def main() -> None:
    assert ct.HAS_PINOCCHIO, "Build with Pinocchio enabled to run Panda example"

    # 1. Pinocchio URDF dynamics (analytical ABA + semi-implicit Euler)
    pin = ct.PinocchioDynamics.from_urdf(ct.models.urdf_path("panda"))
    pin.joint_damping = 0.4
    nx, nu = pin.nx, pin.nu
    dyn = pin.as_discrete_dynamics(DT, substeps=1, use_semi_implicit=True)

    # Ready posture with bent elbow
    x = np.zeros(nx)
    x[:nu] = np.array([0.0, -0.55, 0.0, -2.15, 0.0, 1.60, 0.785])
    ee_id = pin.frame_id("ee_frame")
    p0, R0 = pin.frame_pose(x[:nu], ee_id)

    def ref_fn(t: float) -> tuple[np.ndarray, np.ndarray]:
        p = p0 + np.array([
            0.06 * np.sin(2.0 * OMEGA_FIG8 * t),
            0.12 * np.sin(OMEGA_FIG8 * t),
            0.05 * (1.0 - np.cos(OMEGA_FIG8 * t)),
        ])
        return p, R0

    # 2. SE(3) figure-8 tracking objective + joint/velocity regularization
    cost = ct.CostModel.composite(nx, nu)
    Qp, Qr = np.eye(3) * 600.0, np.eye(3) * 20.0
    ts_term = pin.create_task_space_pose_time_varying_cost(
        "ee_frame", Qp, Qr, ref_fn, Qp * 2.0, Qr * 2.0
    )
    cost.add_stage_term(ts_term)
    cost.add_terminal_term(ts_term)

    Qr_diag = np.diag(np.concatenate([np.full(nu, 0.05), np.full(nu, 0.2)]))
    reg = ct.CostTerm.quadratic(
        Qr_diag, np.eye(nu) * 5e-4, x_ref=x.copy(), Qf=Qr_diag * 2.0
    )
    cost.add_stage_term(reg)
    cost.add_terminal_term(reg)

    # 3. Torque-bounded GnmsMPC (RTI default; HPIPM active when bounds are set)
    opts = ct.GnmsMPC.default_options()
    mpc = ct.GnmsMPC(dyn, cost, HORIZON, DT, opts)
    mpc.set_input_bounds(-pin.effort_limits(), pin.effort_limits())

    # 4. Closed-loop tracking rollout
    times_ms, errs_m = [], []
    for k in range(SIM_STEPS):
        t0 = time.perf_counter()
        u0, _ = mpc.step(k * DT, x)
        times_ms.append((time.perf_counter() - t0) * 1e3)
        x = dyn.evaluate(k * DT, x, u0)
        pe, _ = pin.frame_pose(x[:nu], ee_id)
        pr, _ = ref_fn((k + 1) * DT)
        if k > 20:
            errs_m.append(np.linalg.norm(pe - pr))

    print(
        f"[py 03_panda_mpc] avg_mpc={np.mean(times_ms):.2f} ms, "
        f"max_err={max(errs_m):.4f} m"
    )
    assert max(errs_m) < 0.04


if __name__ == "__main__":
    main()
