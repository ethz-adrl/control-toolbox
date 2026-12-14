# Control Toolbox (CT v4) Agent Guide

## Preferred Stack: `ct::ct` + `ct::pinocchio` + `ct::models`
For all C++, embedded, Pinocchio, MuJoCo, or Python robotics tasks, use **`ct::ct`** (`ct/include/ct/ct.hpp`, namespace `ct::`, Python `import ct`) and the modern **`ct::models`** asset library (`ct_models/include/ct/models/models.hpp`, Python `ct.models`) instead of legacy `ct_core`/`ct_optcon` templates (`-DCT_BUILD_LEGACY=ON`). Legacy `ct_rbd` has been retired into `ct::pinocchio` and `ct::CostTerm` task-space costs.

- **Fast build**: Standalone `ct::ct` depends only on `Eigen3::Eigen` (plus optional static `HPIPM`/`BLASFEO` in `libct.a`). Optional `ct::pinocchio` adds Pinocchio v3 (`./ct/install_pinocchio.sh`) behind a Pimpl boundary (`ct/include/ct/pinocchio.hpp`) so downstream translation units pay zero Pinocchio template cost.
- **Curated Entry Points (`ct/examples/01..06`, `ct/python/examples/`)**: Start from `01_zero_to_mpc_pendulum`, `02_quadrotor_swung_load`, `03_panda_taskspace_mpc`, `04_dual_arm_bimanual_mpc`, `05_anymal_canyon_jump`, or `06_mujoco_panda_push`.
- **Solver selection**:
  - `ct::Lqr` / `ct::Dlqr` / `ct::CARE` / `ct::DARE` / `ct::FHDTLQR`: linear regulation.
  - `ct::LQOCSolver` (`kAuto`, `kRiccati`, `kHpipm`, `SolveWithFixedFactorization`): linear-quadratic OCPs.
  - `ct::ILQR` & `ct::MPC`: single-shooting DDP/iLQR and warm-started single-shooting MPC.
  - **`ct::GNMS` & `ct::GnmsMPC`**: multi-threaded Gauss-Newton Multiple Shooting with **`kFunnel` + 1-step SOC** globalization (`Options::Offline()`, `Options::Mpc()`, `Options::MpcRti()`).
  - `ct::DmsSolver`: banded sparse Direct Multiple Shooting backed by IPOPT (`CT_USE_IPOPT`).
- **Estimation & disturbance rejection (`ct/include/ct/filter.hpp`)**:
  - `ct::ExtendedKalmanFilter`, `ct::UnscentedKalmanFilter`, `ct::SteadyStateKalmanFilter`, and `ct::DisturbanceObserver` (`kStateDisturbance`, `kInputDisturbance`, `kAffineDisturbance`) allocate zero heap memory in `Predict()`/`Update()`.
  - See `ekf_diff_drive.{cpp,py}` (6-state joint pose + wheelbase/slip EKF) and `dob_stiction_robot.{cpp,py}` (`kInputDisturbance` cancelling Stribeck stiction).
- **Costs & modeling**:
  - `CostModel::Composite(nx, nu)` with `TimeActivation` (`Constant`, `Single`, `Barrier`, `Linear`, `Periodic`, `RBFGauss`, `Custom`) and `CostTerm` (`Quadratic`, `QuadraticTimeVarying`, `SmoothAbs`, `StateBarrier`, `ControlBarrier`, `Mixed`, `Linear`, `TaskSpacePosition`, `TaskSpacePose`, `Custom`).
  - Integrators: `RK4Integrator` (analytic variational Jacobian), `SemiImplicitEulerIntegrator`, `ImplicitEulerIntegrator`, `ODE45Integrator`, `SwitchedDiscreteDynamics` + `PhaseSequence`, and stack-allocated AD (`ct/ad.hpp`: `MakeAutoDiffOde<Nx, Nu>`, `MakeAutoDiffDiscrete<Nx, Nu>`).
- **Real-time zero-malloc**: `Evaluate`, `Linearize`, `AsDiscreteDynamics`, `TaskSpacePose`, `Solve`, and `Step` (`num_threads == 1`) allocate zero heap memory (`ct_rt_no_malloc_test`, `ct_pinocchio_test`).
- **Hot loops & Python**: Use `ct.compile_ode(..., auto_jacobian=True)` or `PinocchioDynamics` (zero-GIL C++ `computeABADerivatives`), and remember Pinocchio floating-base convention: `q = [px, py, pz, qx, qy, qz, qw, q_joints]` (`xyzw`) and `v = [v_body, omega_body, dq_joints]`. Look up Pinocchio URDF joint indices via `pin.joint_names()` rather than assuming sibling link XML order.

## Build, Lint & Test Commands
- Fast preset: `cmake --preset ct && cmake --build --preset ct && ctest --preset ct --timeout 60 --output-on-failure`
- Full repo build (incl. legacy `ct_core`/`ct_optcon`): `cmake --preset dev && cmake --build --preset dev && ctest --preset dev --timeout 60 --output-on-failure`
- Sanitizers & Clang: `cmake --preset asan && cmake --build --preset asan && ctest --preset asan` and `cmake --preset clang && cmake --build --preset clang && ctest --preset clang`
- Format & static analysis: `cmake --build build/ct --target check-format check-tidy`
- Python package: `pip install --no-build-isolation --no-deps -e . && pytest -v ct/python/tests`

## Style & Guardrails
- Enforce `-Wall -Wextra -Wpedantic -Wshadow -Werror`, Google C++20 style (`.clang-format`), and `.clang-tidy` (`check-tidy`).
- Avoid unpreallocated Eigen temporary expressions inside `.dot()` or compound expressions in hot loops.
