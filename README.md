# Control Toolbox (CT v4)

Fast, zero-allocation C++20 optimal control, trajectory optimization, MPC, and estimation library with Python bindings (`nanobind` + `.pyi` stubs), zero-GIL C/C++ JIT dynamics (`ct.compile_ode`), curated 7-robot asset library (`ct::models`), optional **Pinocchio** (`ct::pinocchio`) and **MuJoCo** (`ct::mujoco`) rigid-body engines, and CLI solver (`ct-solve`).

> **For AI coding agents:** See [AGENTS.md](AGENTS.md), [skills/control-toolbox/SKILL.md](skills/control-toolbox/SKILL.md), and [llms.txt](llms.txt).

## Gallery: Zero-to-MPC & Multi-Body Robotics

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/anymal_canyon.gif" alt="ANYmal C 1.1m Canyon Leap"/><br/>
      <b>ANYmal C 1.1m Canyon Leap (37-state, 12-DOF)</b><br/>
      <code>ct::pinocchio</code> ABA + analytical contact derivatives (<code>21.66 s</code> total)
    </td>
    <td align="center" width="50%">
      <img src="docs/media/dual_arm_bimanual.gif" alt="15-DOF G1 Dual-Arm Bimanual GNMS"/><br/>
      <b>Unitree G1 Switched-System Handover (15-DOF)</b><br/>
      2.0 kg payload <code>FromSwitched</code> transfer in <code>192 ms</code>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/panda_mpc.gif" alt="Franka Panda Task-Space MPC"/><br/>
      <b>Franka Emika Panda SE(3) MPC (7-DOF)</b><br/>
      Receding-horizon <code>GnmsMPC</code> at <code>1.33 ms/step</code>, <code>1.28 cm</code> error
    </td>
    <td align="center" width="50%">
      <img src="docs/media/quadrotor_load.gif" alt="Quadrotor with Slung Load"/><br/>
      <b>Quadrotor + Cable-Suspended Payload (16-state)</b><br/>
      Agile 3D transport & swing suppression in <code>78.6 ms</code>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2">
      <img src="docs/media/pendulum_mpc.gif" alt="Zero-to-MPC Pendulum Swing-Up" width="72%"/><br/>
      <b>Zero-to-MPC Pendulum Swing-Up</b> — <code>GnmsMPC</code> at <code>0.11 ms/step</code>
    </td>
  </tr>
</table>

## Modules
- **`ct::ct`** (`ct/`): Modern compiled C++20 optimal control core:
  - **Modeling & Integration**: `DiscreteDynamics`, `RK4Integrator` (variational Jacobians), `SemiImplicitEulerIntegrator`, `ImplicitEulerIntegrator`, `ODE45Integrator`, `SwitchedDiscreteDynamics`, `PhaseSequence`, `ExactDiscretize`, `FiniteDiffLinearizer`, `FromCLibrary`, and stack-allocated AD (`ct/ad.hpp`: `Dual<N>`, `MakeAutoDiffOde`, `MakeAutoDiffDiscrete`).
  - **Optimal Control & MPC**: `Lqr`/`Dlqr`/`CARE`/`DARE`/`FHDTLQR`, `LQOCSolver` (Riccati + HPIPM IPM with `SolveWithFixedFactorization`), `ILQR`, **`GNMS`** (multi-threaded Gauss-Newton Multiple Shooting with **Funnel + 1-step SOC** globalization, `Options::Offline()`, `Mpc()`, `MpcRti()`), **`DmsSolver`** (sparse IPOPT DMS), `MPC`, and **`GnmsMPC`** (split `Prepare`/`Feedback` RTI + bounded Funnel MPC).
  - **Composite Time-Varying & Task-Space Costs**: `CostModel::Composite`, `TimeActivation` (`Constant`, `Single`, `Barrier`, `Linear`, `Periodic`, `RBFGauss`, `Custom`), `CostTerm` (`Quadratic`, `QuadraticTimeVarying`, `SmoothAbs`, `StateBarrier`, `ControlBarrier`, `Mixed`, `Linear`, **`TaskSpacePosition`**, **`TaskSpacePose`** using exact $SO(3)$ left inverse Jacobian, `Custom`), and `ConstraintSet`.
  - **Control & Estimation**: `PID`, `StateFeedbackPolicy`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `SteadyStateKalmanFilter`, `DisturbanceObserver`.
- **`ct::pinocchio`** (`ct/include/ct/pinocchio.hpp`): Optional **Pinocchio v3** bridge (`PinocchioDynamics`) supporting URDF and MJCF models (`FromUrdf`, `FromUrdfString`, `FromMjcf`), **analytical `computeABADerivatives`** + exact free-flyer quaternion chain rule + smooth multi-terrain contact model (`TerrainKind::kFlat`, `kCanyon`, `kStairs`, `kCustom`) + operational frame `CreateTaskSpacePositionCost` / `CreateTaskSpacePoseCost`.
- **`ct::mujoco`** (`ct/include/ct/mujoco.hpp`): Optional native MuJoCo bridge (`mj_step` + `mjd_transitionFD`).
- **`ct::models`** (`ct_models/`): Lightweight, RobCoGen-free **Example Asset Library** of 7 models (`pendulum`, `double_pendulum`, `quadrotor`, `quadrotor_with_load`, `panda`, `anymal_c`, `humanoid_dual_arm`) with standalone C++20 headers plus self-contained URDF + MJCF descriptions and `ct.models` in Python.
- **`ct` Python package**: `nanobind` bindings for NumPy with `.pyi` stubs plus `ct.compile_ode` / `ct.compile_discrete_dynamics` (supports `auto_jacobian=True`).
- **`ct-solve`**: Standalone zero-dependency JSON CLI for `lqr`, `dlqr`, and `lqoc`.
- **`ct::core` & `ct::optcon`**: Legacy fixed-dimension templated modules behind `-DCT_BUILD_LEGACY=ON`.

## Zero to MPC: 5 Curated Starting Points

Build and run all 5 curated examples (or start directly from their Python equivalents in [`ct/python/examples/`](ct/python/examples/)):

```bash
cmake --preset ct && cmake --build --preset ct
./build/ct/ct_ex_01_pendulum_mpc      # Closed-loop swing-up MPC (0.11 ms/step)
./build/ct/ct_ex_02_quadrotor_load    # 16-state coupled quadrotor + cable payload
./build/ct/ct_ex_03_panda_mpc         # 7-DOF Franka Panda SE(3) TaskSpacePose MPC
./build/ct/ct_ex_04_dual_arm_mpc      # 15-DOF G1 switched-system 2kg payload handover
./build/ct/ct_ex_05_anymal_canyon     # 37-state ANYmal C 1.1m canyon jump
```

| Example | Model (`ct_models`) | Engine & Algorithm | Measured Result |
| --- | --- | --- | --- |
| [`01_zero_to_mpc_pendulum.cpp`](ct/examples/01_zero_to_mpc_pendulum.cpp) | `pendulum` | Standalone C++ header + `GnmsMPC` (`BoxRiccati`) | `0.111 ms/step`, upright within `0.0001 rad` |
| [`02_quadrotor_swung_load.cpp`](ct/examples/02_quadrotor_swung_load.cpp) | `quadrotor_with_load` | 16-state Euler-Lagrange cable ODE + `GNMS` | `78.6 ms` (37 iters), `0.92 cm` pos err, `0.014 rad` swing |
| [`03_panda_taskspace_mpc.cpp`](ct/examples/03_panda_taskspace_mpc.cpp) | `panda` | `PinocchioDynamics` + `TaskSpacePoseTimeVarying` + `GnmsMPC` | `1.33 ms/step`, `1.28 cm` SE(3) figure-8 error |
| [`04_dual_arm_bimanual_mpc.cpp`](ct/examples/04_dual_arm_bimanual_mpc.cpp) | `humanoid_dual_arm` | `FromSwitched` 2.0 kg Pinocchio modes + `GNMS` | `192 ms` (21 iters), `7.3 mm` handover gap, `3.9 cm` dropoff err |
| [`05_anymal_canyon_jump.cpp`](ct/examples/05_anymal_canyon_jump.cpp) | `anymal_c` | 37-state URDF + `Pinocchio` ABA + analytical contact derivs | **`21.66 s`** (160 iters), `def = 0.041`, `||x_cl - x*|| = 1.73e-6` |

> **Pinocchio vs Legacy RobCoGen Performance:** On the 2.6 s (`N = 260`) quadruped 1.1 m canyon jump benchmark, `PinocchioDynamics` loading `anymal_c.urdf` at runtime with analytical `computeABADerivatives` + analytical contact derivatives solves in **`21.66 s`** (`135.4 ms/iter`) vs **`35.72 s`** (`162.4 ms/iter`) for the earlier compiled RobCoGen + finite-difference HyQ baseline — faster with zero codegen.

## Model Asset Library (`ct_models`)

See [`ct_models/README.md`](ct_models/README.md) for full asset details, operational frame names, and upstream permissive licenses:

| Model | Kind | `nx` | `nu` | Assets & Analytical Headers |
| --- | --- | :---: | :---: | --- |
| `pendulum` | Standalone | 2 | 1 | `ct/models/pendulum.hpp`, `pendulum.urdf`, `pendulum.xml` |
| `double_pendulum` | Standalone | 4 | 2 | `ct/models/double_pendulum.hpp`, `double_pendulum.urdf`, `double_pendulum.xml` |
| `quadrotor` | Standalone | 12 | 4 | `ct/models/quadrotor.hpp`, `quadrotor.urdf`, `quadrotor.xml` |
| `quadrotor_with_load` | Standalone | 16 | 4 | `ct/models/quadrotor_with_load.hpp`, `quadrotor_with_load.urdf`, `quadrotor_with_load.xml` |
| `panda` | Manipulator (Apache-2.0) | 14 | 7 | `panda.urdf`, `panda.xml` (`ee_frame`) |
| `anymal_c` | Quadruped (BSD-3-Clause) | 37 | 12 | `anymal_c.urdf`, `anymal_c.xml` (`LF/RF/LH/RH_FOOT`) |
| `humanoid_dual_arm` | 15-DOF G1 Upper Body (BSD-3-Clause) | 30 | 15 | `humanoid_dual_arm.urdf`, `humanoid_dual_arm.xml` (`left/right_rubber_hand`) |

## Quick Start

### Dependencies
- Minimal `ct::ct` (`Eigen3` + `cmake`): `./ct/install_deps.sh --minimal` (optional `./ct/install_hpipm.sh` for BLASFEO `0.1.4.3` + HPIPM `0.1.4`).
- Optional **Pinocchio v3** (`ct::pinocchio`): `./ct/install_pinocchio.sh` (installs Pinocchio `v3.9.0` to `/opt/pinocchio`).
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
Or if installed locally: `find_package(ct REQUIRED)` and link `ct::ct` (plus optional `ct::pinocchio`, `ct::mujoco`, and `find_package(ct_models)` -> `ct::models`).

### Build & Run Tests
```bash
# Fast ct::ct + ct::pinocchio + ct::models preset (GCC, strict warnings + HPIPM)
cmake --preset ct && cmake --build --preset ct && ctest --preset ct --output-on-failure

# Full repo build (incl. legacy ct_core/ct_optcon)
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

# Load any robot model from ct.models into PinocchioDynamics:
pin = ct.PinocchioDynamics.from_urdf(ct.models.urdf_path("panda"))
dyn = pin.as_discrete_dynamics(0.02, substeps=1, use_semi_implicit=True)

x0 = np.zeros(pin.nx)
x0[:pin.nu] = [0.0, -0.55, 0.0, -2.15, 0.0, 1.60, 0.785]
p_goal, R_goal = pin.frame_pose(x0[:pin.nu], pin.frame_id("ee_frame"))
p_goal = p_goal + np.array([0.10, 0.12, -0.05])

cost = ct.CostModel.composite(pin.nx, pin.nu)
ts = pin.create_task_space_pose_cost("ee_frame", np.eye(3) * 400.0, np.eye(3) * 20.0, p_goal, R_goal)
cost.add_stage_term(ts)
cost.add_terminal_term(ts)
cost.add_stage_term(ct.CostTerm.quadratic(np.eye(pin.nx) * 0.05, np.eye(pin.nu) * 1e-3, x_ref=x0))

mpc = ct.GnmsMPC(dyn, cost, 20, 0.02, ct.GnmsMPC.default_options())
mpc.set_input_bounds(-pin.effort_limits(), pin.effort_limits())
u0, res = mpc.step(0.0, x0)
```

### Standard Benchmarks
```bash
./build/ct/ct/ct_bench_double_pendulum
./build/ct/ct/ct_bench_quadrotor
./build/ct/ct/ct_bench_integrators
./build/ct/ct/ct_bench_gnms_globalization
./build/ct/ct_ex_05_anymal_canyon
```

See [TODO.md](TODO.md) for tracked solver optimization items (Box-DDP / HPIPM primal-dual warm-starting).
