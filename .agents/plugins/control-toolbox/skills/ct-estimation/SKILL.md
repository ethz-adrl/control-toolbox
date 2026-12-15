---
name: ct-estimation
description: Tune and deploy ExtendedKalmanFilter, UnscentedKalmanFilter, SteadyStateKalmanFilter, DisturbanceObserver, PlaneEstimator, and QuantizationNoise in Control Toolbox v4.
---

# Control Toolbox Estimation & Disturbance Rejection

Use this skill when estimating states, unknown model parameters, terrain geometry, or external/stiction disturbances with `ct::ct` (`import ct`).

## 1. Joint State + Parameter EKF (`ExtendedKalmanFilter`)
- Augment the physical state `x` with unknown parameters (`theta_p`, e.g., wheel base `b`, wheel slip scales `s_L`, `s_R`) with zero derivative (`dx[param] = 0`) inside `ct.compile_ode(..., auto_jacobian=True)` or `ct::MakeAutoDiffOde`.
- **Observability rule**: Static or straight-line motion leaves slip/kinematic parameters unobservable. Ensure persistent angular + forward excitation when calibrating parameters online.
- Use `Predict(t, u)` then `TryUpdate(t, y)` (zero heap allocations when constructed up front).

## 2. Input Disturbance Observer (`DisturbanceObserver`)
- Select `ct.DisturbanceMode.InputDisturbance` (`Mode::kInputDisturbance` in C++) when modeling unknown input torques, dry Coulomb friction, or stiction (`x_{k+1} = f(x, u + d)`).
- Feed forward `-d_est` in the closed loop (`u = u_nom - d_est`).
- **Tuning `Q_d` vs `R`**: Higher disturbance process covariance `Q_d` tracks abrupt stiction breakaway faster at the cost of velocity-reversal noise amplification; keep measurement `R` matched to real encoder/IMU noise.

## 3. Terrain & Signal Utilities
- `PlaneEstimator.estimate(points)` fits `z = a x + b y + c` (`solve_z`, `distance`, surface slopes for locomotion/Pinocchio terrain).
- `Ellipsoid` tests obstacle clearance and smooth distance gradients (`is_inside`, `gradient`).
- `QuantizationNoise` models finite-resolution encoders/DACs in closed-loop benchmarks.
