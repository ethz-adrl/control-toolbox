"""First-party Double Pendulum 1->5.5 Hz chirp tracking benchmark for Control Toolbox (ct)."""

from __future__ import annotations

import argparse
import csv
import math
import time
from pathlib import Path
import numpy as np

import ct

DT = 0.0025
T_TOTAL = 2.0
N = 800
MPC_HORIZON = 40
F0 = 1.0
F1 = 5.5
Q0 = 0.1
AMP = 1.0

ODE_BODY = """
const double m1 = 1.0, m2 = 1.0, l1 = 1.0, lc1 = 0.5, lc2 = 1.0;
const double Ic1 = 0.083, Ic2 = 0.33, g = 9.81, b1 = 0.1, b2 = 0.1;
const double I1 = Ic1 + m1 * lc1 * lc1;
const double I2 = Ic2 + m2 * lc2 * lc2;
const double d1 = I1 + I2 + m2 * l1 * l1;
const double d2 = m2 * l1 * lc2;
const double q1 = x[0], q2 = x[1], qd1 = x[2], qd2 = x[3];
const double c2 = std::cos(q2), s2 = std::sin(q2);
const double m11 = d1 + 2.0 * d2 * c2;
const double m12 = I2 + d2 * c2;
const double m22 = I2;
const double c1_qd = -2.0 * d2 * s2 * qd1 * qd2 - d2 * s2 * qd2 * qd2;
const double c2_qd = d2 * s2 * qd1 * qd1;
const double g1 = -(m1 * lc1 + m2 * l1) * g * std::sin(q1) - m2 * g * lc2 * std::sin(q1 + q2);
const double g2 = -m2 * g * lc2 * std::sin(q1 + q2);
const double rhs1 = u[0] - c1_qd - g1 - b1 * qd1;
const double rhs2 = u[1] - c2_qd - g2 - b2 * qd2;
const double det = m11 * m22 - m12 * m12;
dx[0] = qd1;
dx[1] = qd2;
dx[2] = (m22 * rhs1 - m12 * rhs2) / det;
dx[3] = (-m12 * rhs1 + m11 * rhs2) / det;
"""


def chirp_ref(t: float) -> np.ndarray:
    if t <= 0.0:
        phi = 0.0
        dphi = 2.0 * math.pi * F0
    elif t <= T_TOTAL:
        phi = 2.0 * math.pi * (F0 * t + 0.5 * (F1 - F0) / T_TOTAL * t * t)
        dphi = 2.0 * math.pi * (F0 + (F1 - F0) / T_TOTAL * t)
    else:
        phi_end = 2.0 * math.pi * (F0 * T_TOTAL + 0.5 * (F1 - F0) * T_TOTAL)
        dphi = 2.0 * math.pi * F1
        phi = phi_end + dphi * (t - T_TOTAL)
    qr = Q0 + AMP * math.sin(phi)
    qdr = AMP * math.cos(phi) * dphi
    return np.array([qr, qr, qdr, qdr])


def evaluate_metrics(xs: np.ndarray, us: np.ndarray, Q: np.ndarray, R: np.ndarray, Qf: np.ndarray) -> dict[str, float]:
    refs = np.array([chirp_ref(k * DT) for k in range(N + 1)])
    dx = xs - refs
    idx_steady = round(0.1 / DT)
    cost = 0.0
    for k in range(N):
        cost += 0.5 * float(dx[k] @ Q @ dx[k] + us[k] @ R @ us[k])
    cost += 0.5 * float(dx[N] @ Qf @ dx[N])
    return {
        "rmse_q1": float(np.sqrt(np.mean(dx[:, 0] ** 2))),
        "rmse_q2": float(np.sqrt(np.mean(dx[:, 1] ** 2))),
        "rmse_q1_steady": float(np.sqrt(np.mean(dx[idx_steady:, 0] ** 2))),
        "rmse_q2_steady": float(np.sqrt(np.mean(dx[idx_steady:, 1] ** 2))),
        "max_err_steady": float(np.max(np.abs(dx[idx_steady:, :2]))),
        "max_u1": float(np.max(np.abs(us[:, 0]))),
        "max_u2": float(np.max(np.abs(us[:, 1]))),
        "cost": cost,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, default=None, help="Optional CSV output path")
    args = parser.parse_args()

    Q = np.diag([1e4, 1e4, 50.0, 50.0])
    R = np.eye(2) * 1e-8
    Qf = Q * 5.0
    x0 = np.array([Q0, Q0, 0.0, 0.0])
    u_lb = np.array([-10000.0, -5000.0])
    u_ub = np.array([10000.0, 5000.0])

    x_refs_full = [chirp_ref(k * DT) for k in range(N + 1)]
    u_refs_full = [np.zeros(2) for _ in range(N)]

    t_jit0 = time.perf_counter()
    rk4 = ct.compile_ode(4, 2, body=ODE_BODY)
    dyn = rk4.as_discrete_dynamics(DT, substeps=1)
    jit_ms = (time.perf_counter() - t_jit0) * 1e3
    print(f"[compile_ode] compile/load = {jit_ms:.2f} ms")

    rows: list[dict[str, float | int | str]] = []

    def run_ilqr(name: str, backend: ct.LQOCBackend, bounded: bool) -> None:
        ts0 = time.perf_counter()
        cost = ct.CostModel.quadratic(Q, R, Qf)
        cost.set_trajectory_reference(x_refs_full, u_refs_full)
        opts = ct.ILQROptions()
        opts.max_iterations = 40
        opts.cost_tolerance = 1e-6
        opts.qp_backend = backend
        solver = ct.ILQR(dyn, cost, N, DT, opts)
        if bounded:
            solver.set_input_bounds(u_lb, u_ub)
        ts1 = time.perf_counter()

        t0 = time.perf_counter()
        res, _ = solver.solve(x0, 0.0)
        t1 = time.perf_counter()

        xs = np.array(solver.x_trajectory)
        us = np.array(solver.u_trajectory)
        m = evaluate_metrics(xs, us, Q, R, Qf)
        rows.append(
            {
                "name": name,
                "bounded": int(bounded),
                "converged": int(res.converged),
                "iters": res.iterations,
                "setup_ms": (ts1 - ts0) * 1e3,
                "solve_ms": (t1 - t0) * 1e3,
                **m,
            }
        )

    def run_mpc(name: str, backend: ct.LQOCBackend, bounded: bool) -> None:
        ts0 = time.perf_counter()
        cost = ct.CostModel.quadratic(Q, R, Qf)
        opts = ct.ILQROptions()
        opts.max_iterations = 15
        opts.cost_tolerance = 1e-6
        opts.qp_backend = backend
        mpc = ct.MPC(dyn, cost, MPC_HORIZON, DT, opts)
        if bounded:
            mpc.solver.set_input_bounds(u_lb, u_ub)
        mpc.reset(np.zeros(2))
        ur = [np.zeros(2) for _ in range(MPC_HORIZON)]
        ts1 = time.perf_counter()

        xs = [x0.copy()]
        us = []
        x = x0.copy()
        total_iters = 0
        solve_ms = 0.0
        for k in range(N):
            xr = [chirp_ref((k + j) * DT) for j in range(MPC_HORIZON + 1)]
            mpc.solver.cost_model.set_trajectory_reference(xr, ur)
            t0 = time.perf_counter()
            u0, mres = mpc.step(k * DT, x)
            t1 = time.perf_counter()
            solve_ms += (t1 - t0) * 1e3
            total_iters += mres.iterations
            x = dyn.evaluate(k * DT, x, u0)
            xs.append(x)
            us.append(u0)

        m = evaluate_metrics(np.array(xs), np.array(us), Q, R, Qf)
        rows.append(
            {
                "name": name,
                "bounded": int(bounded),
                "converged": 1,
                "iters": total_iters,
                "setup_ms": (ts1 - ts0) * 1e3,
                "solve_ms": solve_ms,
                **m,
            }
        )

    run_ilqr("Py compile_ode iLQR Riccati", ct.LQOCBackend.Riccati, False)
    if ct.LQOCSolver.has_hpipm_support():
        run_ilqr("Py compile_ode iLQR HPIPM (unconstrained)", ct.LQOCBackend.HPIPM, False)
        run_ilqr("Py compile_ode iLQR HPIPM (bounded)", ct.LQOCBackend.HPIPM, True)
    else:
        run_ilqr("Py compile_ode iLQR BoxRiccati (bounded)", ct.LQOCBackend.BoxRiccati, True)
    run_mpc("Py compile_ode MPC (H=40) Riccati", ct.LQOCBackend.Riccati, False)
    if ct.LQOCSolver.has_hpipm_support():
        run_mpc("Py compile_ode MPC (H=40) HPIPM (bounded)", ct.LQOCBackend.HPIPM, True)
    else:
        run_mpc("Py compile_ode MPC (H=40) BoxRiccati (bounded)", ct.LQOCBackend.BoxRiccati, True)

    for r in rows:
        print(
            f"[{r['name']}] conv={r['converged']} iters={r['iters']} "
            f"solve_ms={r['solve_ms']:.2f} rmse_st=[{r['rmse_q1_steady']:.6f}, "
            f"{r['rmse_q2_steady']:.6f}] max_u=[{r['max_u1']:.1f}, {r['max_u2']:.1f}] "
            f"cost={r['cost']:.2f}"
        )

    if args.csv is not None:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    ok = all(
        r["converged"] == 1 and r["rmse_q1_steady"] < 0.01 and r["rmse_q2_steady"] < 0.01
        for r in rows
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
