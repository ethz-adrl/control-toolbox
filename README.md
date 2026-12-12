# Control Toolbox (CT v4)

Fast, modular C++20 optimal control, estimation, and robotics library with Python bindings (`nanobind`), CLI solver (`ct-solve`), and optional MuJoCo integration.

## Modules
- **`ct::ct`** (`ct/`): Recommended modern compiled dynamic API (`PID`, `StateFeedbackPolicy`, `DiscreteDynamics`, `RK4Integrator`, `FiniteDiffLinearizer`, `CARE`/`DARE`/`Lqr`/`Dlqr`, `LQOCProblem`/`LQOCSolver` with Riccati & HPIPM, `ILQR`, `MPC`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `SteadyStateKalmanFilter`) with pre-allocated real-time zero-malloc execution paths.
- **`ct::mujoco`** (`ct/include/ct/mujoco.hpp`): Optional native MuJoCo bridge (`mj_step` + `mjd_transitionFD`).
- **`ct` Python package**: `nanobind` bindings for NumPy (`pip install --no-build-isolation .`).
- **`ct-solve`**: Standalone zero-dependency JSON CLI for LQR, DLQR, and bounded LQOC solves.
- **`ct::core` & `ct::optcon`**: Legacy fixed-dimension templated optimal control modules preserved alongside `ct::ct` (`ct_rbd` and `ct_models` excluded from build).

## Quick Start

### Standalone CMake (`ct::ct`)
```cmake
find_package(ct REQUIRED) # or add_subdirectory(ct)
target_link_libraries(my_app PRIVATE ct::ct)
```

### Build & Run Tests
```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev --timeout 60 --output-on-failure
```

### Python + MuJoCo Quick Example
```python
import numpy as np
import ct

res = ct.lqr(np.array([[0., 1.], [-2., -0.3]]), np.array([[0.], [1.]]), np.diag([10., 1.]), np.array([[0.5]]))
print(res.K)
```
