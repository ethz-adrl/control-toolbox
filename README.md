# Control Toolbox (CT v4)

Fast, modular C++20 optimal control, estimation, and robotics library with Python bindings (`nanobind` + `.pyi` stubs), C/C++ JIT dynamics helper (`ct.compile_ode`), CLI solver (`ct-solve`), and optional MuJoCo integration.

## Modules
- **`ct::ct`** (`ct/`): Modern compiled dynamic API (`PID`, `StateFeedbackPolicy`, `DiscreteDynamics`, `RK4Integrator`, `SemiImplicitEulerIntegrator`, `ImplicitEulerIntegrator`, `FiniteDiffLinearizer`, `CARE`/`DARE`/`Lqr`/`Dlqr`, `LQOCProblem`/`LQOCSolver` with Riccati & HPIPM, `ILQR`, `MPC`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `SteadyStateKalmanFilter`) with pre-allocated real-time zero-malloc execution paths and C-ABI shared-library loading (`FromCLibrary`).
- **`ct::mujoco`** (`ct/include/ct/mujoco.hpp`): Optional native MuJoCo bridge (`mj_step` + `mjd_transitionFD`).
- **`ct` Python package**: `nanobind` bindings for NumPy with typed `_ct.pyi` stubs plus `ct.compile_ode` / `ct.compile_discrete_dynamics` for zero-GIL C-speed dynamics.
- **`ct-solve`**: Standalone zero-dependency JSON CLI for LQR, DLQR, and bounded LQOC solves.
- **`ct::core` & `ct::optcon`**: Legacy fixed-dimension templated optimal control modules behind `-DCT_BUILD_LEGACY=ON` (`ct_rbd` and `ct_models` excluded from build).

## Quick Start

### Dependencies
- Minimal `ct::ct` dependencies (`Eigen3` + `cmake`): `./ct/install_deps.sh --minimal` (plus optional `./ct/install_hpipm.sh` for BLASFEO `0.1.4.3` + HPIPM `0.1.4`).
- Full dependencies including legacy `ct_core`/`ct_optcon` (`CppAD 20260000.0`, `CppADCodeGen v2.5.0`, `IPOPT`, header-only `Boost`): `./ct/install_deps.sh --full`.

### Standalone CMake (`ct::ct`)
```cmake
find_package(ct REQUIRED) # or add_subdirectory(ct)
target_link_libraries(my_app PRIVATE ct::ct)
```

### Build & Run Tests
```bash
# Fast ct::ct preset (GCC, strict warnings)
cmake --preset ct && cmake --build --preset ct && ctest --preset ct --output-on-failure

# Full ct::ct + legacy ct_core/ct_optcon preset
cmake --preset dev && cmake --build --preset dev && ctest --preset dev --timeout 60 --output-on-failure

# Clang / ASan+UBSan presets and lint targets
cmake --preset clang && cmake --build --preset clang && ctest --preset clang
cmake --preset asan && cmake --build --preset asan && ctest --preset asan
cmake --build build/ct --target check-format check-tidy
```

### Python Installation & Quick Example
If installing with `--no-build-isolation` (offline or fast dev builds), make sure build/test dependencies are present first:
```bash
pip install "scikit-build-core>=0.10" "nanobind>=2.4" "numpy>=1.24" pytest
pip install --no-build-isolation --no-deps .   # or -e . for editable development
pytest -v ct/python/tests
```

```python
import numpy as np
import ct

res = ct.lqr(np.array([[0., 1.], [-2., -0.3]]), np.array([[0.], [1.]]), np.diag([10., 1.]), np.array([[0.5]]))
print(res.K)

# Zero-GIL compiled ODE in Python (no MuJoCo needed, runs at C++ speed):
rk4 = ct.compile_ode(2, 1, body="dx[0] = x[1]; dx[1] = -9.81 * std::sin(x[0]) - 0.1 * x[1] + u[0];")
dyn = rk4.as_discrete_dynamics(0.02, substeps=2)
cost = ct.CostModel.quadratic(np.diag([20.0, 2.0]), np.array([[0.05]]), np.diag([200.0, 20.0]))
ilqr = ct.ILQR(dyn, cost, 50, 0.02)
sol, policy = ilqr.solve(np.array([0.8, 0.0]))
```

### Standard Benchmarks (`Double Pendulum` & `Quadrotor`)
First-party C++ and Python (`ct.compile_ode`) benchmarks are included in `ct/benchmarks/` and built when `CT_BUILD_BENCHMARKS=ON` (enabled by `ct`, `dev`, `clang`, and `asan` presets):
```bash
# C++ benchmarks (also executed by CTest)
./build/dev/ct/ct_bench_double_pendulum
./build/dev/ct/ct_bench_quadrotor
./build/dev/ct/ct_bench_integrators

# Python JIT benchmarks (requires built/installed ct package + g++/clang++)
python3 ct/benchmarks/double_pendulum_benchmark.py
python3 ct/benchmarks/quadrotor_benchmark.py
```

See [TODO.md](TODO.md) for tracked solver optimization items (including bounded Box-DDP / warm-started QP backends).
