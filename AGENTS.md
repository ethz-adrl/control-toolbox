# Control Toolbox (CT v4) Agent Guide

## Preferred Target: `ct::ct`
For new C++, embedded, MuJoCo, or Python robotics tasks, prefer the compiled dynamic library **`ct::ct`** (`ct/include/ct/ct.hpp`, namespace `ct::`) instead of the legacy header-heavy templates (`ct::core`, `ct::optcon`).

- **Fast build**: standalone apps linking `ct::ct` compile in ~2 seconds and depend only on `Eigen3::Eigen` (plus optional HPIPM/BLASFEO embedded statically inside `libct.a`).
- **Real-time safe**: resize/configure `PID`, `StateFeedbackPolicy`, `RK4Integrator`, `CARE`, `DARE`, `LQOCSolver`, `ILQR`, `MPC`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, and `SteadyStateKalmanFilter` at initialization; runtime `Solve` / `Step` / `Predict` / `Update` / `Evaluate` paths perform zero heap allocations.

## Build & Test Commands
- Full repo build & test: `cmake --preset dev && cmake --build --preset dev && ctest --preset dev --timeout 60 --output-on-failure`
- Standalone `ct` library only: `cmake -S ct -B build/ct -DCMAKE_BUILD_TYPE=Release && cmake --build build/ct`
- Python package (`nanobind`): `pip install --no-build-isolation --no-deps -e .` and `pytest ct/python/tests`
- CLI JSON solver (`lqr`, `dlqr`, `lqoc`): `ct-solve --mode dlqr < prob.json`
- MuJoCo bridge: link `ct::mujoco` (`ct/include/ct/mujoco.hpp`) or use `ct.MuJoCoDynamics` in Python.

## Style & Guardrails
- Follow Google C++20 style (`clang-format --style=file`); never edit `ct_rbd` or `ct_models`.
- When passing Eigen dynamic references in hot paths, avoid creating unpreallocated temporary expressions inside `.dot()` or 3-matrix products.
