"""Input Disturbance Observer on a 2D Planar Robot with Stribeck Stiction.

Demonstrates `ct.DisturbanceObserver` (`ct.DisturbanceMode.InputDisturbance`),
`ct.exact_discretize`, and `ct.dlqr` on a 4-state 2D robot tracking a slow
rounded-square path with repeated velocity reversals:
  1. Baseline DLQR: stalls at every corner due to 5.0 N static breakaway
     friction + 2.6 N Coulomb drag + slope bias.
  2. DLQR + Input DOB (`u = u_ff - K (x_hat - x_ref) - d_est`): cancels the
     estimated input-channel friction/stiction online.

Run:
  python3 ct/python/examples/dob_stiction_robot.py [--csv dob_stiction.csv]
"""

from __future__ import annotations

import argparse
import csv
import math
import numpy as np
import ct

DT = 0.01
STEPS = 1600  # 16.0 s
MASS = 4.0
C_NOM = 0.8
F_STATIC = 5.0
F_COULOMB = 2.6
V_STRIBECK = 0.07
C_EXTRA = 0.45
SLOPE_BIAS = np.array([0.60, -0.45])
SIGMA_POS = 0.0015
SIGMA_VEL = 0.015


def reference_at(t: float) -> tuple[np.ndarray, np.ndarray]:
    w = math.pi / 4.0
    s1, c1 = math.sin(w * t), math.cos(w * t)
    s3, c3 = math.sin(3.0 * w * t), math.cos(3.0 * w * t)
    amp, shape = 0.70, 0.16
    x_ref = np.array(
        [
            amp * (c1 + shape * c3),
            amp * (s1 - shape * s3),
            amp * (-w * s1 - 3.0 * w * shape * s3),
            amp * (w * c1 - 3.0 * w * shape * c3),
        ]
    )
    a_ref = np.array(
        [
            amp * (-w * w * c1 - 9.0 * w * w * shape * c3),
            amp * (-w * w * s1 + 9.0 * w * w * shape * s3),
        ]
    )
    return x_ref, a_ref


def nonlinear_friction_disturbance(x: np.ndarray, u: np.ndarray) -> np.ndarray:
    vx, vy = float(x[2]), float(x[3])
    v_mag = math.hypot(vx, vy)
    f_env = F_COULOMB + (F_STATIC - F_COULOMB) * math.exp(-((v_mag / V_STRIBECK) ** 2))
    u_net = u + SLOPE_BIAS
    if v_mag < 0.005 and float(np.linalg.norm(u_net)) <= F_STATIC:
        f_fric = -u_net
    else:
        denom = math.sqrt(vx * vx + vy * vy + 0.004**2)
        f_fric = -f_env * np.array([vx / denom, vy / denom]) - C_EXTRA * np.array([vx, vy])
    return f_fric + SLOPE_BIAS


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", default="", help="Optional CSV output path")
    args = parser.parse_args()

    # 1. Exact ZOH discretization & DLQR design for nominal 2D damped mass
    A_c = np.zeros((4, 4))
    A_c[0, 2] = 1.0
    A_c[1, 3] = 1.0
    A_c[2, 2] = -C_NOM / MASS
    A_c[3, 3] = -C_NOM / MASS
    B_c = np.zeros((4, 2))
    B_c[2, 0] = 1.0 / MASS
    B_c[3, 1] = 1.0 / MASS

    disc = ct.exact_discretize(A_c, B_c, DT)
    A_d, B_d = disc.A_d, disc.B_d

    lqr = ct.dlqr(A_d, B_d, np.diag([140.0, 140.0, 18.0, 18.0]), np.eye(2) * 0.12)
    assert lqr.converged
    K = lqr.K

    # 2. Input Disturbance Observer
    Q_x = np.diag([1e-6, 1e-6, 5e-4, 5e-4])
    Q_d = np.eye(2) * 0.45
    R_meas = np.diag([SIGMA_POS**2, SIGMA_POS**2, SIGMA_VEL**2, SIGMA_VEL**2])
    x_init, _ = reference_at(0.0)
    P0 = np.eye(6)
    P0[:4, :4] *= 0.01
    P0[4:, 4:] *= 10.0

    dob = ct.DisturbanceObserver()
    dob.configure_linear(
        A_d, B_d, np.eye(4), Q_x, Q_d, R_meas, x_init, np.zeros(2), P0,
        mode=ct.DisturbanceMode.InputDisturbance, forgetting_factor=0.999,
    )

    rng = np.random.default_rng(7)
    x_base = x_init.copy()
    x_dob = x_init.copy()
    base_sq = dob_sq = d_err_sq = 0.0
    base_max = dob_max = 0.0
    rows = []

    for k in range(STEPS):
        t = k * DT
        x_ref, a_ref = reference_at(t)
        noise = rng.normal(0.0, [SIGMA_POS, SIGMA_POS, SIGMA_VEL, SIGMA_VEL])
        u_ff = MASS * a_ref + C_NOM * x_ref[2:]

        u_base = u_ff - K @ ((x_base + noise) - x_ref)
        d_true_base = nonlinear_friction_disturbance(x_base, u_base)
        x_base = A_d @ x_base + B_d @ (u_base + d_true_base)

        u_dob = u_ff - K @ (dob.state - x_ref) - dob.disturbance
        d_true_dob = nonlinear_friction_disturbance(x_dob, u_dob)
        dob.predict(t, u_dob)
        x_dob = A_d @ x_dob + B_d @ (u_dob + d_true_dob)

        for x_s, u_s in ((x_dob, u_dob), (x_base, u_base)):
            if np.linalg.norm(x_s[2:]) < 0.002 and np.linalg.norm(u_s + SLOPE_BIAS) <= F_STATIC:
                x_s[2:] = 0.0
        dob.update(t + DT, x_dob + noise)

        x_ref_next, _ = reference_at(t + DT)
        eb = float(np.linalg.norm(x_base[:2] - x_ref_next[:2]))
        ed = float(np.linalg.norm(x_dob[:2] - x_ref_next[:2]))
        base_sq += eb * eb
        dob_sq += ed * ed
        base_max = max(base_max, eb)
        dob_max = max(dob_max, ed)
        if k > 30:
            d_err_sq += float(np.sum((dob.disturbance - d_true_dob) ** 2))
        if args.csv:
            rows.append(
                [
                    t + DT, x_ref_next[0], x_ref_next[1],
                    x_base[0], x_base[1], x_dob[0], x_dob[1],
                    d_true_dob[0], d_true_dob[1], dob.disturbance[0], dob.disturbance[1],
                ]
            )

    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(
                [
                    "t", "ref_x", "ref_y", "base_x", "base_y", "dob_x", "dob_y",
                    "d_true_x", "d_true_y", "d_est_x", "d_est_y",
                ]
            )
            w.writerows(rows)

    rmse_base = math.sqrt(base_sq / STEPS)
    rmse_dob = math.sqrt(dob_sq / STEPS)
    rmse_dist = math.sqrt(d_err_sq / (STEPS - 31))
    print("dob_stiction_robot.py:")
    print(f"  Baseline DLQR: pos RMSE={rmse_base*100:.4f} cm, max={base_max*100:.4f} cm")
    print(f"  DLQR + DOB:    pos RMSE={rmse_dob*100:.4f} cm, max={dob_max*100:.4f} cm")
    print(f"  Disturbance RMSE ||d_est - d_true||={rmse_dist:.4f} N")
    assert rmse_dob < 0.4 * rmse_base


if __name__ == "__main__":
    main()
