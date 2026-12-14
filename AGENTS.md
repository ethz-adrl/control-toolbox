# Control Toolbox (CT v4) Agent Guide

## Preferred Target: `ct::ct`
For all C++, embedded, MuJoCo, or Python robotics tasks, use **`ct::ct`** (`ct/include/ct/ct.hpp`, namespace `ct::`, Python `import ct`) instead of legacy header templates (`ct_core`, `ct_optcon`, `ct_rbd`, `ct_models`, which are excluded unless `-DCT_BUILD_LEGACY=ON`).

- **Fast build**: Standalone C++ apps linking `ct::ct` depend only on `Eigen3::Eigen` (plus optional static `HPIPM`/`BLASFEO` inside `libct.a`).
- **Solver selection**:
  - `ct::Lqr` / `ct::Dlqr` / `ct::CARE` / `ct::DARE` / `ct::FHDTLQR`: linear regulation.
  - `ct::LQOCSolver` (`kAuto`, `kRiccati`, `kHpipm`, `SolveWithFixedFactorization`): linear-quadratic OCPs.
  - `ct::ILQR` & `ct::MPC`: single-shooting DDP/iLQR and warm-started single-shooting MPC.
  - **`ct::GNMS` & `ct::GnmsMPC`**: multi-threaded Gauss-Newton Multiple Shooting with **`kFunnel` + 1-step Second-Order Correction (SOC)** globalization (`Options::Offline()`, `Options::Mpc()`, `Options::MpcRti()` with split `Prepare`/`Feedback` RTI, optional `dx_trust_radius`, and `kL1Merit`/`kNone`). Use `GNMS` for unstable, contact-rich, constrained, or infeasible-start OCPs.
  - `ct::DmsSolver`: banded sparse Direct Multiple Shooting backed by IPOPT (`CT_USE_IPOPT`).
- **Costs & modeling**:
  - `CostModel::Composite(nx, nu)` with `TimeActivation` (`Constant`, `Single`, `Barrier`, `Linear`, `Periodic`, `RBFGauss`, `Custom`) and `CostTerm` (`Quadratic`, `QuadraticTimeVarying`, `SmoothAbs`, `StateBarrier`, `ControlBarrier`, `Mixed`, `Linear`, `Custom`).
  - Integrators: `RK4Integrator` (analytic variational Jacobian), `SemiImplicitEulerIntegrator`, `ImplicitEulerIntegrator` (Newton+IFT), `ODE45Integrator`, `SwitchedDiscreteDynamics` + `PhaseSequence`, and stack-allocated AD (`ct/ad.hpp`: `MakeAutoDiffOde<Nx, Nu>`, `MakeAutoDiffDiscrete<Nx, Nu>`).
- **Real-time zero-malloc**: Configure `PID`, `StateFeedbackPolicy`, `RK4Integrator`, `CARE`, `DARE`, `LQOCSolver`, `ILQR`, `GNMS` (`num_threads == 1`), `MPC`, `GnmsMPC`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `SteadyStateKalmanFilter`, and `DisturbanceObserver` at init; runtime `Solve` / `Step` / `Prepare` / `Feedback` / `Predict` / `TryUpdate` paths allocate zero heap memory.
- **Hot loops & Python**: Use `ct.compile_ode(..., auto_jacobian=True)` / `ct.compile_discrete_dynamics(...)` (zero-GIL C++ shared lib) and update trajectory targets via `cost_model.set_trajectory_reference(...)` instead of Python callbacks. Watch arg order: `CostModel::Quadratic(Q, R, Qf, x_ref, u_ref, P)` vs `CostTerm::Quadratic(Q, R, x_ref, u_ref, P, Qf)`.

## Build, Lint & Test Commands
- Fast `ct::ct` preset (GCC, strict warnings): `cmake --preset ct && cmake --build --preset ct && ctest --preset ct --timeout 60 --output-on-failure`
- Full repo build (incl. legacy `ct_core`/`ct_optcon`): `cmake --preset dev && cmake --build --preset dev && ctest --preset dev --timeout 60 --output-on-failure`
- Sanitizers (ASan+UBSan) & Clang: `cmake --preset asan && cmake --build --preset asan && ctest --preset asan` and `cmake --preset clang && cmake --build --preset clang && ctest --preset clang`
- Format & static analysis gates: `cmake --build build/ct --target check-format check-tidy`
- Standalone `ct` build: `cmake -S ct -B build/ct_standalone -DCMAKE_BUILD_TYPE=Release && cmake --build build/ct_standalone`
- Python package (`nanobind` + `.pyi` stubs; requires `scikit-build-core>=0.10`, `nanobind>=2.4`, `numpy>=1.24`, `pytest`): `pip install --no-build-isolation --no-deps -e . && pytest -v ct/python/tests`
- CLI JSON solver (`lqr`, `dlqr`, `lqoc`): `ct-solve --mode dlqr < prob.json`
- MuJoCo bridge: link `ct::mujoco` (`ct/include/ct/mujoco.hpp`) or use `ct.MuJoCoDynamics` in Python.

## Style & Guardrails
- `ct::ct` enforces `-Wall -Wextra -Wpedantic -Wshadow -Werror`, Google C++20 style (`.clang-format`), and `.clang-tidy` (`check-tidy`). Never edit `ct_rbd` or `ct_models`.
- Avoid unpreallocated Eigen temporary expressions inside `.dot()` or 3-matrix products in hot paths.
