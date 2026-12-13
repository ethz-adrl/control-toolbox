# Control Toolbox (CT v4)

Fast, modular C++20 optimal control, estimation, and robotics library with Python bindings (`nanobind` + `.pyi` stubs), CLI solver (`ct-solve`), and optional MuJoCo integration.

## Modules
- **`ct::ct`** (`ct/`): Modern compiled dynamic API (`PID`, `StateFeedbackPolicy`, `DiscreteDynamics`, `RK4Integrator`, `FiniteDiffLinearizer`, `CARE`/`DARE`/`Lqr`/`Dlqr`, `LQOCProblem`/`LQOCSolver` with Riccati & HPIPM, `ILQR`, `MPC`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `SteadyStateKalmanFilter`) with pre-allocated real-time zero-malloc execution paths.
- **`ct::mujoco`** (`ct/include/ct/mujoco.hpp`): Optional native MuJoCo bridge (`mj_step` + `mjd_transitionFD`).
- **`ct` Python package**: `nanobind` bindings for NumPy with typed `.pyi` stubs (`pip install --no-build-isolation .`).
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

### Python Quick Example
```python
import numpy as np
import ct

res = ct.lqr(np.array([[0., 1.], [-2., -0.3]]), np.array([[0.], [1.]]), np.diag([10., 1.]), np.array([[0.5]]))
print(res.K)
```
