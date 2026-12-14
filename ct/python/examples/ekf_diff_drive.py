"""Joint Pose + Parameter EKF on a 2D Differential Drive Robot.

Demonstrates `ct.ExtendedKalmanFilter` with C-compiled zero-GIL `ct.compile_ode`
dynamics (`auto_jacobian=True`) on a differential-drive robot with:
  - Unknown true wheelbase (b_true = 0.58 m vs nominal b_nom = 0.50 m)
  - Asymmetric tire traction (sR = 0.96, sL dropping 0.93 -> 0.78 at t = 9.0 s)
  - Two noisy UWB range beacons + noisy compass heading

Compares open-loop dead-reckoning, pose-only 3-state EKF, and augmented
6-state joint pose + parameter EKF ([px, py, theta, b, sL, sR]).

Run:
  python3 ct/python/examples/ekf_diff_drive.py [--csv ekf_diff_drive.csv]
"""

from __future__ import annotations

import argparse
import csv
import math
import numpy as np
import ct

DT = 0.02
STEPS = 900  # 18.0 s slalom
R_WHEEL = 0.10
B_NOM = 0.50
B_TRUE = 0.58
SL_PRE = 0.93
SL_POST = 0.78
T_SLIP = 9.0
SR_TRUE = 0.96
BEACON_1 = (3.5, 2.5)
BEACON_2 = (-2.5, 2.0)
SIGMA_RANGE = 0.07
SIGMA_HEADING = 0.035


def diff_drive_cmd(t: float) -> np.ndarray:
    v_cmd = 0.70 + 0.35 * math.sin(0.45 * t)
    w_cmd = 1.35 * math.sin(0.85 * t) + 0.45 * math.cos(1.50 * t)
    return np.array(
        [(v_cmd - 0.5 * B_NOM * w_cmd) / R_WHEEL, (v_cmd + 0.5 * B_NOM * w_cmd) / R_WHEEL]
    )


def meas_fn(_t: float, x: np.ndarray) -> np.ndarray:
    return np.array(
        [
            math.hypot(x[0] - BEACON_1[0], x[1] - BEACON_1[1]),
            math.hypot(x[0] - BEACON_2[0], x[1] - BEACON_2[1]),
            x[2],
        ]
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", default="", help="Optional CSV output path")
    args = parser.parse_args()

    # 1. Ground-truth continuous dynamics (discrete step integrates sL slip switch)
    def true_step(t: float, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        def ode(tt: float, xx: np.ndarray) -> np.ndarray:
            sL = SL_POST if tt >= T_SLIP else SL_PRE
            vL = sL * R_WHEEL * u[0]
            vR = SR_TRUE * R_WHEEL * u[1]
            v = 0.5 * (vL + vR)
            w = (vR - vL) / B_TRUE
            return np.array([v * math.cos(xx[2]), v * math.sin(xx[2]), w])

        k1 = ode(t, x)
        k2 = ode(t + 0.5 * DT, x + 0.5 * DT * k1)
        k3 = ode(t + 0.5 * DT, x + 0.5 * DT * k2)
        k4 = ode(t + DT, x + DT * k3)
        return x + (DT / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    # 2. C-compiled nominal (3-state) and parameter-augmented (6-state) dynamics
    nom_rk4 = ct.compile_ode(
        nx=3,
        nu=2,
        body=f"""
          const auto vL = {R_WHEEL} * u[0];
          const auto vR = {R_WHEEL} * u[1];
          const auto v = 0.5 * (vL + vR);
          const auto w = (vR - vL) / {B_NOM};
          dx[0] = v * cos(x[2]);
          dx[1] = v * sin(x[2]);
          dx[2] = w;
        """,
        auto_jacobian=True,
    )
    nom_dyn = nom_rk4.as_discrete_dynamics(DT, substeps=2)

    aug_rk4 = ct.compile_ode(
        nx=6,
        nu=2,
        body=f"""
          const auto vL = x[4] * {R_WHEEL} * u[0];
          const auto vR = x[5] * {R_WHEEL} * u[1];
          const auto v = 0.5 * (vL + vR);
          const auto w = (vR - vL) / x[3];
          dx[0] = v * cos(x[2]);
          dx[1] = v * sin(x[2]);
          dx[2] = w;
          dx[3] = 0.0;
          dx[4] = 0.0;
          dx[5] = 0.0;
        """,
        auto_jacobian=True,
    )
    aug_dyn = aug_rk4.as_discrete_dynamics(DT, substeps=2)

    R = np.diag([SIGMA_RANGE**2, SIGMA_RANGE**2, SIGMA_HEADING**2])

    x0_3 = np.array([0.0, 0.0, 0.25])
    ekf3 = ct.ExtendedKalmanFilter(
        nom_dyn, 3, meas_fn, np.diag([2e-4, 2e-4, 2e-4]), R, x0_3, np.diag([0.04, 0.04, 0.02])
    )

    x0_6 = np.array([0.0, 0.0, 0.25, B_NOM, 1.0, 1.0])
    Q6 = np.diag([1e-5, 1e-5, 1e-5, 2e-6, 1.5e-5, 1.5e-5])
    P0_6 = np.diag([0.04, 0.04, 0.02, 0.015, 0.025, 0.025])
    ekf6 = ct.ExtendedKalmanFilter(aug_dyn, 3, meas_fn, Q6, R, x0_6, P0_6)

    rng = np.random.default_rng(42)
    x_true = x0_3.copy()
    x_odom = x0_3.copy()
    odom_sq = ekf3_sq = ekf6_sq = 0.0

    rows = []
    for k in range(STEPS):
        t = k * DT
        u = diff_drive_cmd(t)
        x_true = true_step(t, x_true, u)
        x_odom = nom_dyn.evaluate(t, x_odom, u)

        y = meas_fn(t + DT, x_true) + rng.normal(
            [0.0, 0.0, 0.0], [SIGMA_RANGE, SIGMA_RANGE, SIGMA_HEADING]
        )

        ekf3.predict(t, u)
        ekf3.update(t + DT, y)
        ekf6.predict(t, u)
        ekf6.update(t + DT, y)

        odom_sq += float(np.sum((x_odom[:2] - x_true[:2]) ** 2))
        ekf3_sq += float(np.sum((ekf3.state[:2] - x_true[:2]) ** 2))
        ekf6_sq += float(np.sum((ekf6.state[:2] - x_true[:2]) ** 2))

        if args.csv:
            s6 = ekf6.state
            p6 = ekf6.covariance
            sL_t = SL_POST if (t + DT >= T_SLIP) else SL_PRE
            rows.append(
                [
                    t + DT, x_true[0], x_true[1], x_true[2], B_TRUE, sL_t, SR_TRUE,
                    x_odom[0], x_odom[1], ekf3.state[0], ekf3.state[1],
                    s6[0], s6[1], s6[3], s6[4], s6[5],
                    math.sqrt(max(0.0, p6[3, 3])),
                    math.sqrt(max(0.0, p6[4, 4])),
                    math.sqrt(max(0.0, p6[5, 5])),
                ]
            )

    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(
                [
                    "t", "true_x", "true_y", "true_th", "true_b", "true_sL", "true_sR",
                    "odom_x", "odom_y", "ekf3_x", "ekf3_y",
                    "ekf6_x", "ekf6_y", "ekf6_b", "ekf6_sL", "ekf6_sR",
                    "std_b", "std_sL", "std_sR",
                ]
            )
            w.writerows(rows)

    s6 = ekf6.state
    rmse_odom = math.sqrt(odom_sq / STEPS)
    rmse_ekf3 = math.sqrt(ekf3_sq / STEPS)
    rmse_ekf6 = math.sqrt(ekf6_sq / STEPS)
    print("ekf_diff_drive.py:")
    print(f"  Pose RMSE: odometry={rmse_odom:.4f} m, EKF(3)={rmse_ekf3:.4f} m, EKF(6)={rmse_ekf6:.4f} m")
    print(f"  Params (true vs est): b={B_TRUE:.4f} vs {s6[3]:.4f} m, sL={SL_POST:.4f} vs {s6[4]:.4f}, sR={SR_TRUE:.4f} vs {s6[5]:.4f}")
    assert rmse_ekf6 < rmse_ekf3
    assert abs(s6[3] - B_TRUE) < 0.03
    assert abs(s6[4] - SL_POST) < 0.05
    assert abs(s6[5] - SR_TRUE) < 0.05


if __name__ == "__main__":
    main()
