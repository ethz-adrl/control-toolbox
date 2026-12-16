---
name: control-toolbox
description: Design and solve LQR/DARE, constrained LQOC, iLQR, GNMS (Funnel+SOC), sparse IPOPT DMS, receding-horizon MPC (GnmsMPC/MPC), PID, Kalman/disturbance estimation, and MuJoCo control in C++20 or zero-GIL Python using Control Toolbox v4 (ct::ct / ct).
---

# Control Toolbox (CT v4) Skill

Always use **`ct::ct`** (`#include "ct/ct.hpp"`, namespace `ct::`), **`ct::pinocchio`** (`ct/include/ct/pinocchio.hpp`), and the **`ct::models`** asset library (`ct_models/include/ct/models/models.hpp` / `ct.models`) in C++ or **`import ct`** in Python. Ignore legacy v3 code under `archive/` if present.

## 0. Live Plugin MCP Tools

When the `control-toolbox-mcp` server is running, use its tools for immediate grounding instead of guessing:
- `ct_inspect_env`: Verify compiled backend flags (`HAS_MUJOCO`, `HAS_IPOPT`, `HAS_PINOCCHIO`), `ct-solve` path, and model assets directory.
- `ct_list_models`: Inspect available URDF/MJCF robot models (`pendulum`, `double_pendulum`, `quadrotor`, `quadrotor_with_load`, `panda`, `anymal_c`, `humanoid_dual_arm`), joint counts, operational frames, effort limits, and open **CT Workbench** (`aux_pane` / `global` UI).
- `ct_solve_lqr`: Solve continuous `lqr` or discrete `dlqr` gains `(K, P)` directly via `ct-solve` / `ct`.
- `ct_solve_lqoc`: Solve finite-horizon constrained `lqoc` problems (`horizon`, `A`, `B`, `Q`, `R`, bounds) via `ct-solve` / `ct.LQOCSolver`.
- `ct_validate_ode`: Compile a `ct.compile_ode(..., auto_jacobian=True)` snippet and verify its dual-number Jacobians against centered finite differences.
- `ct_solve_gnms`: Solve a finite-horizon nonlinear OCP via `ct.compile_ode` + `ct.GNMS` (`offline`, `mpc`, or `mpc_rti`) with optional state/input bounds (renders interactive trajectory/bounds plots). Always pass `viz_spec: {state_labels, input_labels}` for non-robot ODEs, and add `nodes`/`ports` (`expr` using `x[i]`, `u[i]`) when modeling coupled thermal/fluid/power compartments.
- `ct_solve_ilqr`: Solve a finite-horizon nonlinear OCP via `ct.compile_ode` + `ct.ILQR` (single-shooting DDP) with optional state/input bounds and optional `viz_spec`.
- `ct_solve_dms`: Solve a finite-horizon nonlinear OCP via `ct.compile_ode` + IPOPT `ct.DmsSolver` (`exact` or `lbfgs`) when `HAS_IPOPT` is true (renders interactive trajectory/bounds plots + optional `viz_spec`).
- `ct_solve_robot`: Solve finite-horizon OCP or closed-loop MPC (`ilqr_mpc`, `gnms_mpc`, `ilqr`, `gnms`) on `panda`, `humanoid_dual_arm`, `double_pendulum`, `pendulum`, or `point_mass` with 3D/2D link kinematics and interactive playback.
- `ct_run_estimation`: Run `ExtendedKalmanFilter` (`ekf_diff_drive`) or `DisturbanceObserver` (`dob_stiction`) experiments with interactive estimation/uncertainty overlays and noise covariance (`Q`, `Q_d`, `R`) tuning.
- `ct_codegen_template`: Generate starter zero-GIL Python (`compile_ode`, `panda_mpc`, `ekf_diff_drive`, `dob_stiction`) or C++20 `ct::MakeAutoDiffOde` boilerplate.

## 1. Choose the Right Tool

| Problem Type | Recommended API (C++ / Python) | Why |
| :--- | :--- | :--- |
| Infinite-horizon LTI regulation | `ct::Lqr` / `ct::Dlqr` / `ct.lqr` / `ct.dlqr` / `ct-solve` | Direct algebraic Riccati (`CARE`/`DARE`) |
| Constrained linear-quadratic OCP | `ct::LQOCSolver` / `ct.LQOCSolver` (`kAuto`/`kHpipm`) | Stagewise Riccati or HPIPM IPM |
| Smooth OCP with stable rollout | `ct::ILQR` / `ct.ILQR` | Fast single-shooting Gauss-Newton DDP |
| **Unstable, contact-rich, constrained, or infeasible-start OCP** | **`ct::GNMS` (`GNMS::Options::Offline()`) / `ct.GNMS`** | **Funnel + 1-step SOC globalization; closes shooting defects without penalty ratcheting** |
| Hard general NLP / tight path & terminal inequalities | `ct::DmsSolver` / `ct.DmsSolver` | Banded sparse IPOPT (`CT_USE_IPOPT`) |
| **Online receding-horizon NMPC (multiple shooting)** | **`ct::GnmsMPC` (`DefaultOptions()` or `DefaultRtiOptions()`)** | **Bounded Funnel MPC or 1-iter `Prepare`/`Feedback` RTI with `ShiftWarmStart`** |
| Online receding-horizon MPC (single shooting) | `ct::MPC` / `ct.MPC` | `ILQR`-backed warm-started horizon |
| Physics simulator control | `ct::mujoco::MuJoCoDynamics` / `ct.MuJoCoDynamics` | Native `mj_step` + `mjd_transitionFD` |
| State / disturbance estimation | `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `DisturbanceObserver` | Zero-malloc `Predict` / `TryUpdate` |

## 2. Integrators & Automatic Differentiation

- **Python (`ct.compile_ode` — strongly preferred over Python callbacks)**:
  Compiles a C/C++ ODE string into a native shared library with **zero GIL overhead**:
  ```python
  rk4 = ct.compile_ode(
      nx=2, nu=1,
      body="dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) - 0.1 * x[1] + u[0];",
      auto_jacobian=True,       # zero-dep forward dual numbers (use `auto` for temps!)
      integrator="rk4",         # or "semi_implicit", "implicit", "ode45"
  )
  dyn = rk4.as_discrete_dynamics(dt=0.02, substeps=2)
  ```
- **C++ (`ct/ad.hpp`)**:
  Use `ct::MakeAutoDiffOde<Nx, Nu>(templated_fn)` or `ct::MakeAutoDiffDiscrete<Nx, Nu>(templated_fn)` for zero-allocation exact dual-number Jacobians, or pass explicit `OdeJacFn` to `RK4Integrator`, `SemiImplicitEulerIntegrator`, `ImplicitEulerIntegrator`, or `ODE45Integrator`.
- **Hybrid / Contact-Scheduled Dynamics**:
  Wrap phase-specific dynamics in `ct::PhaseSequence` + `ct::SwitchedDiscreteDynamics`.

## 3. Costs, Soft Constraints & Time Activations

Use `CostModel::Composite(nx, nu)` to combine modular terms with `TimeActivation` windows (`Constant`, `Single`, `Barrier`, `Linear`, `Periodic`, `RBFGauss`, `Custom`):
- `CostTerm::Quadratic(...)` / `CostTerm::QuadraticTimeVarying(...)`
- `CostTerm::SmoothAbs(...)` (pseudo-Huber tracking)
- `CostTerm::StateBarrier(x_lb, x_ub, weight, margin, softness)`
- **`CostTerm::ControlBarrier(u_lb, u_ub, weight, margin, softness)`** — keeps joint torques/actuators smooth inside realistic soft envelopes without hitting hard box rails.
- `CostTerm::TaskSpacePosition(...)` / `CostTerm::TaskSpacePose(...)` (plus `TimeVarying` variants and `PinocchioDynamics::CreateTaskSpace*Cost`)
- `CostTerm::Custom(...)` — supply `stage_quad_fn` / `terminal_quad_fn` (analytic Gauss-Newton Hessians!) to avoid finite differences.

## 4. Minimal End-to-End Recipes

### Python: Offline `GNMS` (Funnel+SOC) + Online `GnmsMPC` with `ControlBarrier`
```python
import numpy as np
import ct

dt = 0.04
rk4 = ct.compile_ode(
    2, 1,
    body="dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) - 0.1 * x[1] + u[0];",
    auto_jacobian=True,
)
dyn = rk4.as_discrete_dynamics(dt, substeps=2)

cost = ct.CostModel.composite(2, 1)
Q, R, Qf = np.diag([15.0, 1.5]), np.array([[0.05]]), np.diag([30.0, 3.0])
cost.add_stage_term(ct.CostTerm.quadratic(Q, R, Qf=Qf))
cost.add_terminal_term(ct.CostTerm.quadratic(Q, R, Qf=Qf))
cost.add_stage_term(
    ct.CostTerm.control_barrier(np.array([-7.0]), np.array([7.0]), weight=5.0, margin=0.5, softness=0.25)
)

# 1) Offline trajectory optimization from infeasible state guess
gnms = ct.GNMS(dyn, cost, horizon=40, dt=dt, options=ct.GNMSOptions.offline())
gnms.set_input_bounds(np.array([-12.0]), np.array([12.0]))
res, policy = gnms.solve(np.array([1.1, 0.0]))

# 2) Online receding-horizon MPC warm-started from offline shooting trajectory
mpc = ct.GnmsMPC(dyn, cost, horizon=25, dt=dt, options=ct.GNMSOptions.mpc())
mpc.set_input_bounds(np.array([-12.0]), np.array([12.0]))
mpc.reset_shooting_guess(gnms.x_trajectory[:26], gnms.u_trajectory[:25])
u0, mpc_res = mpc.step(t_now=0.0, x_now=np.array([1.1, 0.0]))
```

### Python / C++: Joint-Parameter EKF & Input Disturbance Observer
- **Joint Pose + Parameter EKF (`ekf_diff_drive.py` / `.cpp`)**: Augment state with unknown parameters (`x = [px, py, theta, b, s_L, s_R]`) inside `ct.compile_ode(..., auto_jacobian=True)` and pass to `ct.ExtendedKalmanFilter(...)`. Requires persistent turning + forward excitation for `(b, s_L, s_R)` observability.
- **Input Disturbance Observer (`dob_stiction_robot.py` / `.cpp`)**: Use `ct.DisturbanceObserver` with `ct.DisturbanceMode.InputDisturbance` (`Mode::kInputDisturbance` in C++) to estimate unmodeled forces/torques `d_est` (`x_{k+1} = f(x, u + d)`), then feed forward `-d_est` in control (`u = u_nom - d_est`). Tune `Q_d` vs `R` for disturbance bandwidth vs sensor noise at `v = 0` reversals.

### C++ (`#include "ct/ct.hpp"`): Split-Phase RTI `GnmsMPC`
```cpp
ct::GnmsMPC mpc(dyn, cost, /*horizon=*/25, dt, ct::GnmsMPC::DefaultRtiOptions());
mpc.solver().SetInputBounds(u_lb, u_ub);
mpc.Reset(x_init_slice, u_init_slice);  // multiple-shooting warm start

// Real-time loop (zero heap allocations when options().num_threads == 1):
mpc.Prepare(t_now);          // shifts warm start & solves 1 RTI SQP step
mpc.Feedback(x_now, u_cmd);  // O(nx * nu) policy evaluation + input clamp
```

## 5. Critical Pitfalls to Avoid

1. **Argument order mismatch (`CostModel` vs `CostTerm`)**:
   - `CostModel::Quadratic(Q, R, Qf, x_ref, u_ref, P)` puts `Qf` **3rd**.
   - `CostTerm::Quadratic(Q, R, x_ref, u_ref, P, Qf)` puts `Qf` **6th** (prefer keyword args `Qf=...` in Python).
2. **Never use Python ODE closures in hot MPC/GNMS loops**: Always use `ct.compile_ode(..., auto_jacobian=True)` or `ct.compile_discrete_dynamics(...)`. Inside `auto_jacobian=True` bodies, use **unqualified** math calls (`sin`, `cos`, `sqrt`, NOT `std::sin`) and `auto` for temporaries.
3. **Zero-allocation real-time loops**: Construct/configure solvers before entering control loops; even multi-threaded `GNMS` (`WorkerPool`) and `Reset()`/`Set*Bounds()` are zero-allocation at runtime. `LQOCSolver::Options::freeze_allocations = true` can optionally guard solver sizing.
4. **Offline vs MPC `GNMS` presets**: Keep `GNMSOptions.offline()` (`max_iterations = 80, kFunnel, soft_x_bounds = False`) for offline planning; use `GNMSOptions.mpc()` (RTI: `max_iterations = 1, kNone, soft_x_bounds = True, x_slack_l1 = 500, x_slack_l2 = 100`) online. `Backend.Auto` uses unconstrained `Riccati` when no bounds are set and `HPIPM` (`u` hard, `x` soft) whenever any constraint is active.
5. **Quick shell linear solves**: Pipe JSON (`{"mode":"dlqr","A":...,"B":...,"Q":...,"R":...}`) into `ct-solve`, or call `ct_solve_lqr` / `ct_solve_lqoc` directly via MCP.
