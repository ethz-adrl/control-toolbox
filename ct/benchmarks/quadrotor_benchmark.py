"""First-party 12-state Quadrotor positioning & yaw maneuver benchmark for Control Toolbox (ct)."""

from __future__ import annotations

import argparse
import csv
import math
import time
from pathlib import Path
import numpy as np

import ct

M_Q = 0.546
TH_XXYY = 2.32e-3
TH_ZZ = 3.0e-4
G = 9.81
F_HOVER = M_Q * G

K_F = 6.17092e-8 * 3600.0 / (2.0 * math.pi) ** 2
W_MAX = 7800.0 * 2.0 * math.pi / 60.0
W_MIN = 1200.0 * 2.0 * math.pi / 60.0
FSAT_MIN = K_F * W_MIN * W_MIN
FSAT_MAX = K_F * W_MAX * W_MAX

DT = 0.025
N = 240
H = 40
T1 = 2.7
T2 = 2.6

ODE_BODY = """
const double mQ = 0.546;
const double Thxxyy = 2.32e-3;
const double Thzz = 3.0e-4;
const double grav = 9.81;

const double qph = x[3], qth = x[4], qps = x[5];
const double dqx = x[6], dqy = x[7], dqz = x[8];
const double dqph = x[9], dqth = x[10], dqps = x[11];
const double Fz = u[0], Mx = u[1], My = u[2], Mz = u[3];

const double t2 = 1.0 / mQ;
const double t3 = std::cos(qth);
const double t4 = std::sin(qth);
const double t5 = 1.0 / Thxxyy;
const double t6 = std::cos(qps);
const double t7 = std::sin(qps);
const double t8 = dqph * dqph;
const double t10 = std::sin(2.0 * qth);
const double t11 = 1.0 / t3;
const double t12 = Thzz * Thzz;
const double t13 = t3 * t3;

dx[0] = dqx;
dx[1] = dqy;
dx[2] = dqz;
dx[3] = dqph;
dx[4] = dqth;
dx[5] = dqps;
dx[6] = Fz * t2 * t4;
dx[7] = -Fz * t2 * t3 * std::sin(qph);
dx[8] = -grav + Fz * t2 * t3 * std::cos(qph);
dx[9] = -t5 * t11 * (-Mx * t6 + My * t7 + Thzz * dqps * dqth -
                     Thxxyy * dqph * dqth * t4 * 2.0 + Thzz * dqph * dqth * t4);
dx[10] = t5 * (Mx * t7 + My * t6 - Thxxyy * t8 * t10 * 0.5 +
               Thzz * t8 * t10 * 0.5 + Thzz * dqph * dqps * t3);
dx[11] = (t5 * t11 *
          (Mz * Thxxyy * t3 + dqph * dqth * t12 - dqph * dqth * t12 * t13 +
           dqps * dqth * t4 * t12 - Thxxyy * Thzz * dqph * dqth * 2.0 -
           Mx * Thzz * t4 * t6 + My * Thzz * t4 * t7 +
           Thxxyy * Thzz * dqph * dqth * t13)) / Thzz;
"""

LIN_BODY = """
const double mQ = 0.546;
const double Thxxyy = 2.32e-3;
const double Thzz = 3.0e-4;
const double qph = x[3], qth = x[4], qps = x[5];
const double dqph = x[9], dqth = x[10], dqps = x[11];
const double Fz = u[0], Mx = u[1], My = u[2];

const double t2 = 1.0 / mQ;
const double t3 = std::cos(qth);
const double t4 = std::sin(qph);
const double t5 = std::cos(qph);
const double t6 = std::sin(qth);
const double t7 = 1.0 / Thxxyy;
const double t8 = std::cos(qps);
const double t9 = std::sin(qps);
const double t10 = 1.0 / t3;
const double t11 = Thxxyy * 2.0;
const double t12 = Thzz - t11;
const double t13 = qth * 2.0;
const double t14 = std::cos(t13);
const double t15 = My * t9;
const double t16 = std::sin(t13);
const double t17 = 1.0 / (t3 * t3);
const double t18 = qth * 3.0;
const double t19 = std::sin(t18);
const double t20 = My * t8;
const double t21 = Mx * t9;
const double t22 = t20 + t21;
const double t23 = t3 * t3;
const double t24 = t6 * t6;
const double t25 = Thzz * dqps * t6;

for (int i = 0; i < 144; ++i) A[i] = 0.0;
for (int i = 0; i < 48; ++i) B[i] = 0.0;
auto setA = [&](int r, int c, double v) { A[c * 12 + r] = v; };
auto setB = [&](int r, int c, double v) { B[c * 12 + r] = v; };

setA(0, 6, 1.0);
setA(1, 7, 1.0);
setA(2, 8, 1.0);
setA(3, 9, 1.0);
setA(4, 10, 1.0);
setA(5, 11, 1.0);
setA(6, 4, Fz * t2 * t3);
setA(7, 3, -Fz * t2 * t3 * t5);
setA(7, 4, Fz * t2 * t4 * t6);
setA(8, 3, -Fz * t2 * t3 * t4);
setA(8, 4, -Fz * t2 * t5 * t6);
setA(9, 4, -t6 * t7 * t17 *
           (t15 - Mx * t8 + Thzz * dqps * dqth - Thxxyy * dqph * dqth * t6 * 2.0 +
            Thzz * dqph * dqth * t6) - dqph * dqth * t7 * t12);
setA(9, 5, -t7 * t10 * t22);
setA(9, 9, -dqth * t6 * t7 * t10 * t12);
setA(9, 10, -t7 * t10 * (Thzz * dqps - Thxxyy * dqph * t6 * 2.0 + Thzz * dqph * t6));
setA(9, 11, -Thzz * dqth * t7 * t10);
setA(10, 4, -dqph * t7 * (t25 + Thxxyy * dqph * t14 - Thzz * dqph * t14));
setA(10, 5, -t7 * (t15 - Mx * t8));
setA(10, 9, t7 * (-Thxxyy * dqph * t16 + Thzz * dqps * t3 + Thzz * dqph * t16));
setA(10, 11, Thzz * dqph * t3 * t7);
setA(11, 4, t7 * t17 *
            (Mx * t8 * -4.0 + My * t9 * 4.0 + Thzz * dqps * dqth * 4.0 -
             Thxxyy * dqph * dqth * t6 * 9.0 - Thxxyy * dqph * dqth * t19 +
             Thzz * dqph * dqth * t6 * 5.0 + Thzz * dqph * dqth * t19) * 0.25);
setA(11, 5, t6 * t7 * t10 * t22);
setA(11, 9, dqth * t7 * t10 * (Thzz - t11 + Thxxyy * t23 - Thzz * t23));
setA(11, 10, t7 * t10 * (t25 - Thxxyy * dqph - Thxxyy * dqph * t24 + Thzz * dqph * t24));
setA(11, 11, Thzz * dqth * t6 * t7 * t10);

setB(6, 0, t2 * t6);
setB(7, 0, -t2 * t3 * t4);
setB(8, 0, t2 * t3 * t5);
setB(9, 1, t7 * t10 * t8);
setB(9, 2, -t7 * t10 * t9);
setB(10, 1, t7 * t9);
setB(10, 2, t7 * t8);
setB(11, 1, -t7 * t10 * t8 * t6);
setB(11, 2, t7 * t10 * t9 * t6);
setB(11, 3, 1.0 / Thzz);
"""


def quintic(tau: float) -> tuple[float, float]:
    tau = min(max(tau, 0.0), 1.0)
    s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
    ds = 30.0 * tau**2 - 60.0 * tau**3 + 30.0 * tau**4
    return s, ds


def quad_ref(t: float) -> np.ndarray:
    x = np.zeros(12)
    if t <= 3.0:
        s, ds = quintic(t / T1)
        x[1] = 5.0 * s
        x[7] = 5.0 * ds / T1 if t < T1 else 0.0
    else:
        s, ds = quintic((t - 3.0) / T2)
        x[1] = 5.0 - 4.0 * s
        x[5] = 0.5 * math.pi * s
        if t < 3.0 + T2:
            x[7] = -4.0 * ds / T2
            x[11] = 0.5 * math.pi * ds / T2
    return x


def eval_metrics(xs: np.ndarray, us: np.ndarray, refs: np.ndarray, Q: np.ndarray, R: np.ndarray, Qf: np.ndarray, u_hover: np.ndarray) -> dict[str, float]:
    dx = xs - refs
    cost = 0.0
    for k in range(N):
        du = us[k] - u_hover
        cost += 0.5 * float(dx[k] @ Q @ dx[k] + du @ R @ du)
    cost += 0.5 * float(dx[N] @ Qf @ dx[N])
    return {
        "leg1_py": float(xs[120, 1]),
        "final_px": float(xs[N, 0]),
        "final_py": float(xs[N, 1]),
        "final_pz": float(xs[N, 2]),
        "final_psi": float(xs[N, 5]),
        "final_vel_norm": float(np.linalg.norm(xs[N, 6:9])),
        "cost": cost,
        "max_mx": float(np.max(np.abs(us[:, 1]))),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, default=None, help="Optional CSV output path")
    args = parser.parse_args()

    Q = np.diag([50.0, 50.0, 50.0, 2.0, 2.0, 50.0, 8.0, 8.0, 8.0, 0.5, 0.5, 2.0])
    R = np.diag([0.05, 5.0, 5.0, 5.0])
    Qf = np.diag([1000.0, 1000.0, 1000.0, 100.0, 100.0, 1000.0, 100.0, 100.0, 100.0, 10.0, 10.0, 50.0])

    x0 = np.zeros(12)
    u_hover = np.array([F_HOVER, 0.0, 0.0, 0.0])
    u_lb = np.array([4.0 * FSAT_MIN, -0.08, -0.08, -0.05])
    u_ub = np.array([4.0 * FSAT_MAX, 0.08, 0.08, 0.05])

    x_refs_full = [quad_ref(k * DT) for k in range(N + 1)]
    u_refs_full = [u_hover.copy() for _ in range(N)]
    refs_arr = np.array(x_refs_full)

    t_jit0 = time.perf_counter()
    rk4_fd = ct.compile_ode(12, 4, body=ODE_BODY)
    dyn_fd = rk4_fd.as_discrete_dynamics(DT, substeps=1)
    rk4_var = ct.compile_ode(12, 4, body=ODE_BODY, lin_body=LIN_BODY)
    dyn_var = rk4_var.as_discrete_dynamics(DT, substeps=1)
    print(f"[compile_ode(12,4)] compile/load = {(time.perf_counter() - t_jit0) * 1e3:.2f} ms")

    rows: list[dict[str, float | int | str]] = []

    def run_ilqr(name: str, dyn: ct.DiscreteDynamics, backend: ct.LQOCBackend, bounded: bool) -> None:
        ts0 = time.perf_counter()
        cost = ct.CostModel.quadratic(Q, R, Qf)
        cost.set_trajectory_reference(x_refs_full, u_refs_full)
        opts = ct.ILQROptions()
        opts.max_iterations = 40
        opts.cost_tolerance = 1e-7
        opts.qp_backend = backend
        ilqr = ct.ILQR(dyn, cost, N, DT, opts)
        ilqr.set_constant_initial_guess(u_hover)
        if bounded:
            ilqr.set_input_bounds(u_lb, u_ub)
        ts1 = time.perf_counter()

        t0 = time.perf_counter()
        res, _ = ilqr.solve(x0, 0.0)
        t1 = time.perf_counter()
        m = eval_metrics(np.array(ilqr.x_trajectory), np.array(ilqr.u_trajectory), refs_arr, Q, R, Qf, u_hover)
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

    def run_mpc(name: str, dyn: ct.DiscreteDynamics, backend: ct.LQOCBackend, bounded: bool) -> None:
        ts0 = time.perf_counter()
        cost = ct.CostModel.quadratic(Q, R, Qf)
        opts = ct.ILQROptions()
        opts.max_iterations = 8
        opts.cost_tolerance = 1e-6
        opts.qp_backend = backend
        mpc = ct.MPC(dyn, cost, H, DT, opts)
        if bounded:
            mpc.solver.set_input_bounds(u_lb, u_ub)
        mpc.reset(u_hover)
        ur = [u_hover.copy() for _ in range(H)]
        ts1 = time.perf_counter()

        xs = [x0.copy()]
        us = []
        x = x0.copy()
        total_iters = 0
        solve_ms = 0.0
        for k in range(N):
            xr = [quad_ref((k + j) * DT) for j in range(H + 1)]
            mpc.solver.cost_model.set_trajectory_reference(xr, ur)
            t0 = time.perf_counter()
            u0, mres = mpc.step(k * DT, x)
            t1 = time.perf_counter()
            solve_ms += (t1 - t0) * 1e3
            total_iters += mres.iterations
            x = rk4_var.step(k * DT, DT, x, u0, substeps=2)
            xs.append(x)
            us.append(u0)

        m = eval_metrics(np.array(xs), np.array(us), refs_arr, Q, R, Qf, u_hover)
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

    run_ilqr("Py compile_ode iLQR (FD-RK4, Riccati)", dyn_fd, ct.LQOCBackend.Riccati, False)
    run_ilqr("Py compile_ode iLQR (Analytic RK4-Var, Riccati)", dyn_var, ct.LQOCBackend.Riccati, False)
    constrained_backend = (
        ct.LQOCBackend.HPIPM if ct.LQOCSolver.has_hpipm_support() else ct.LQOCBackend.BoxRiccati
    )
    constrained_tag = "HPIPM" if ct.LQOCSolver.has_hpipm_support() else "BoxRiccati"
    run_ilqr(f"Py compile_ode iLQR (FD-RK4, {constrained_tag} bounded)", dyn_fd, constrained_backend, True)
    run_ilqr(f"Py compile_ode iLQR (Analytic RK4-Var, {constrained_tag} bounded)", dyn_var, constrained_backend, True)
    run_mpc("Py compile_ode MPC (H=40, Analytic RK4-Var, Riccati)", dyn_var, ct.LQOCBackend.Riccati, False)
    run_mpc(f"Py compile_ode MPC (H=40, Analytic RK4-Var, {constrained_tag} bounded)", dyn_var, constrained_backend, True)

    for r in rows:
        print(
            f"[{r['name']}] conv={r['converged']} iters={r['iters']} "
            f"solve_ms={r['solve_ms']:.2f} leg1_py={r['leg1_py']:.4f} "
            f"final_py={r['final_py']:.4f} final_psi={r['final_psi']:.4f} cost={r['cost']:.2f}"
        )

    if args.csv is not None:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    ok = all(
        r["converged"] == 1
        and abs(r["leg1_py"] - 5.0) < 0.05
        and abs(r["final_py"] - 1.0) < 0.02
        and abs(r["final_psi"] - 0.5 * math.pi) < 0.02
        for r in rows
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
