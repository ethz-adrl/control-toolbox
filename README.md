# Control Toolbox (CT v4)

Fast, zero-allocation C++20 optimal control, trajectory optimization, MPC, and estimation library with Python bindings (`nanobind` + `.pyi` stubs), zero-GIL C/C++ JIT dynamics (`ct.compile_ode`), CLI solver (`ct-solve`), and optional MuJoCo integration.

> **For AI coding agents:** See [AGENTS.md](AGENTS.md), [skills/control-toolbox/SKILL.md](skills/control-toolbox/SKILL.md), and [llms.txt](llms.txt).

## Modules
- **`ct::ct`** (`ct/`): Modern compiled C++20 API:
  - **Modeling & Integration**: `DiscreteDynamics`, `RK4Integrator` (variational Jacobians), `SemiImplicitEulerIntegrator`, `ImplicitEulerIntegrator`, `ODE45Integrator`, `SwitchedDiscreteDynamics`, `PhaseSequence`, `ExactDiscretize`, `FiniteDiffLinearizer`, `FromCLibrary`, and stack-allocated AD (`ct/ad.hpp`: `Dual<N>`, `MakeAutoDiffOde`, `MakeAutoDiffDiscrete`).
  - **Optimal Control & MPC**: `Lqr`/`Dlqr`/`CARE`/`DARE`/`FHDTLQR`, `LQOCSolver` (Riccati + HPIPM IPM with `SolveWithFixedFactorization`), `ILQR`, **`GNMS`** (multi-threaded Gauss-Newton Multiple Shooting with **Funnel + 1-step SOC** globalization, `Options::Offline()`, `Mpc()`, `MpcRti()`), **`DmsSolver`** (sparse IPOPT DMS), `MPC`, and **`GnmsMPC`** (split `Prepare`/`Feedback` RTI + bounded Funnel MPC).
  - **Composite Time-Varying Costs & Constraints**: `CostModel::Composite`, `TimeActivation` (`Constant`, `Single`, `Barrier`, `Linear`, `Periodic`, `RBFGauss`, `Custom`), `CostTerm` (`Quadratic`, `QuadraticTimeVarying`, `SmoothAbs`, `StateBarrier`, `ControlBarrier`, `Mixed`, `Linear`, `Custom`), and `ConstraintSet`.
  - **Control & Estimation**: `PID`, `StateFeedbackPolicy`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `SteadyStateKalmanFilter`, `DisturbanceObserver`.
- **`ct::mujoco`** (`ct/include/ct/mujoco.hpp`): Optional native MuJoCo bridge (`mj_step` + `mjd_transitionFD`).
- **`ct` Python package**: `nanobind` bindings for NumPy with `.pyi` stubs plus `ct.compile_ode` / `ct.compile_discrete_dynamics` (supports `auto_jacobian=True`).
- **`ct-solve`**: Standalone zero-dependency JSON CLI for `lqr`, `dlqr`, and `lqoc`.
- **`ct::core` & `ct::optcon`**: Legacy fixed-dimension templated modules behind `-DCT_BUILD_LEGACY=ON` (`ct_rbd` and `ct_models` excluded).

## Quick Start

### Dependencies
- Minimal `ct::ct` (`Eigen3` + `cmake`): `./ct/install_deps.sh --minimal` (optional `./ct/install_hpipm.sh` for BLASFEO `0.1.4.3` + HPIPM `0.1.4`).
- Full dependencies incl. IPOPT + legacy modules: `./ct/install_deps.sh --full`.

### CMake `FetchContent` / `find_package` (`ct::ct`)
```cmake
include(FetchContent)
FetchContent_Declare(
  ct
  GIT_REPOSITORY https://github.com/ethz-adrl/control-toolbox.git
  GIT_TAG v4-modernize
  SOURCE_SUBDIR ct
)
FetchContent_MakeAvailable(ct)
target_link_libraries(my_app PRIVATE ct::ct)
```
Or if installed locally: `find_package(ct REQUIRED)` and `target_link_libraries(my_app PRIVATE ct::ct)`.

### Build & Run Tests
```bash
# Fast ct::ct preset (GCC, strict warnings + HPIPM + benchmarks)
cmake --preset ct && cmake --build --preset ct && ctest --preset ct --output-on-failure

# Full ct::ct + legacy ct_core/ct_optcon preset
cmake --preset dev && cmake --build --preset dev && ctest --preset dev --timeout 60 --output-on-failure

# Clang / ASan+UBSan presets and lint targets
cmake --preset clang && cmake --build --preset clang && ctest --preset clang
cmake --preset asan && cmake --build --preset asan && ctest --preset asan
cmake --build build/ct --target check-format check-tidy
```

### Python Installation & Quick Example
```bash
pip install "scikit-build-core>=0.10" "nanobind>=2.4" "numpy>=1.24" pytest
pip install --no-build-isolation --no-deps .   # or -e . for editable development
pytest -v ct/python/tests
```

```python
import numpy as np
import ct

# Zero-GIL compiled ODE + forward dual-number AD in Python:
rk4 = ct.compile_ode(
    2, 1,
    body="dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) - 0.1 * x[1] + u[0];",
    auto_jacobian=True,
)
dyn = rk4.as_discrete_dynamics(0.04, substeps=2)

cost = ct.CostModel.composite(2, 1)
Q, R, Qf = np.diag([15.0, 1.5]), np.array([[0.05]]), np.diag([30.0, 3.0])
cost.add_stage_term(ct.CostTerm.quadratic(Q, R, Qf=Qf))
cost.add_terminal_term(ct.CostTerm.quadratic(Q, R, Qf=Qf))
cost.add_stage_term(
    ct.CostTerm.control_barrier(np.array([-7.0]), np.array([7.0]), weight=5.0, margin=0.5, softness=0.25)
)

# Multiple-shooting GNMS (Funnel + SOC) offline solve + GnmsMPC online loop:
gnms = ct.GNMS(dyn, cost, 40, 0.04, ct.GNMSOptions.offline())
gnms.set_input_bounds(np.array([-12.0]), np.array([12.0]))
res, policy = gnms.solve(np.array([1.1, 0.0]))

mpc = ct.GnmsMPC(dyn, cost, 25, 0.04, ct.GNMSOptions.mpc())
mpc.set_input_bounds(np.array([-12.0]), np.array([12.0]))
mpc.reset_shooting_guess(gnms.x_trajectory[:26], gnms.u_trajectory[:25])
u0, _ = mpc.step(0.0, np.array([1.1, 0.0]))
```

### Standard Benchmarks
First-party C++ and Python benchmarks in `ct/benchmarks/` (built when `CT_BUILD_BENCHMARKS=ON`):
```bash
./build/ct/ct/ct_bench_double_pendulum
./build/ct/ct/ct_bench_quadrotor
./build/ct/ct/ct_bench_integrators
./build/ct/ct/ct_bench_gnms_globalization   # Cart-Pole, Acrobot, Unicycle, 2D Rocket, Quadrotor

python3 ct/benchmarks/double_pendulum_benchmark.py
python3 ct/benchmarks/quadrotor_benchmark.py
```

See [TODO.md](TODO.md) for tracked solver optimization items (Box-DDP / HPIPM primal-dual warm-starting).
