# Control Toolbox (CT v4) Agent Guide

## Preferred Target: `ct::ct`
For new C++, embedded, MuJoCo, or Python robotics tasks, prefer the compiled dynamic library **`ct::ct`** (`ct/include/ct/ct.hpp`, namespace `ct::`) instead of the legacy header-heavy templates (`ct::core`, `ct::optcon`, gated behind `-DCT_BUILD_LEGACY=ON`).

- **Fast build**: standalone apps linking `ct::ct` compile in ~2 seconds and depend only on `Eigen3::Eigen` (plus optional HPIPM/BLASFEO embedded statically inside `libct.a`).
- **Real-time safe**: resize/configure `PID`, `StateFeedbackPolicy`, `RK4Integrator`, `CARE`, `DARE`, `LQOCSolver`, `ILQR`, `MPC`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, and `SteadyStateKalmanFilter` at initialization; runtime `Solve` / `Step` / `Predict` / `TryUpdate` / `Evaluate` paths perform zero heap allocations. Use `LQOCSolver::Options::freeze_allocations = true` to catch dimension changes loudly.
- **Keep hot inner loops in C++**: For sub-millisecond MPC/iLQR from Python without MuJoCo, use `ct.compile_ode` / `ct.compile_discrete_dynamics` (or `RK4Integrator.from_c_library` / `DiscreteDynamics.from_c_library`), and update time-varying references via `ilqr.cost_model.set_trajectory_reference(x_ref, u_ref)` / `mpc.solver.cost_model.set_trajectory_reference(...)` instead of Python finite-difference `CostModel.custom` closures. Note `ilqr.solve(x0, t0=0.0)` vs `mpc.step(t_now, x_now)`.

## Build, Lint & Test Commands
- Fast `ct::ct` build & test: `cmake --preset ct && cmake --build --preset ct && ctest --preset ct --timeout 60 --output-on-failure`
- Full repo build & test (incl. legacy): `cmake --preset dev && cmake --build --preset dev && ctest --preset dev --timeout 60 --output-on-failure`
- Sanitizers (ASan+UBSan) & Clang: `cmake --preset asan && cmake --build --preset asan && ctest --preset asan` and `cmake --preset clang && cmake --build --preset clang && ctest --preset clang`
- Format & static analysis gates: `cmake --build build/ct --target check-format check-tidy`
- Standalone `ct` library only: `cmake -S ct -B build/ct_standalone -DCMAKE_BUILD_TYPE=Release && cmake --build build/ct_standalone`
- Python package (`nanobind` + `.pyi` stubs; requires `scikit-build-core>=0.10`, `nanobind>=2.4`, `numpy>=1.24`, `pytest` for `--no-build-isolation`): `pip install --no-build-isolation --no-deps -e . && pytest -v ct/python/tests`
- CLI JSON solver (`lqr`, `dlqr`, `lqoc`): `ct-solve --mode dlqr < prob.json`
- MuJoCo bridge: link `ct::mujoco` (`ct/include/ct/mujoco.hpp`) or use `ct.MuJoCoDynamics` in Python.

## Style & Guardrails
- `ct::ct` enforces `-Wall -Wextra -Wpedantic -Wshadow -Werror`, Google C++20 style (`.clang-format`), and `.clang-tidy` (`check-tidy`). Never edit `ct_rbd` or `ct_models`.
- When passing Eigen dynamic references in hot paths, avoid creating unpreallocated temporary expressions inside `.dot()` or 3-matrix products.
