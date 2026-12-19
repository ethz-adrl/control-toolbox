# Control Toolbox (CT v4)

Fast, zero-allocation C++20 optimal control, trajectory optimization, MPC, and estimation library with Python bindings (`nanobind` + `.pyi` stubs), zero-GIL C/C++ JIT dynamics (`ct.compile_ode`), curated 7-robot asset library (`ct::models`), optional **Pinocchio** (`ct::pinocchio`) and **MuJoCo** (`ct::mujoco`) rigid-body engines, and CLI solver (`ct-solve`).

> **Supported Platforms:** **Ubuntu 22.04 / 24.04 LTS** (`x86_64`, `aarch64`) and **macOS 15+ / OS X** (`arm64` Apple Silicon & Intel Homebrew) — full native support for AppleClang, BLASFEO/HPIPM, IPOPT, Pinocchio v3, MuJoCo (`mujoco.framework`), CTest/ASan, `ct-solve`, and Python `ct.compile_ode`. See [Quick Start](#dependencies-ubuntu-22042404-lts--macos-15).
>
> **Original Paper:** Giftthaler et al., *"The Control Toolbox — An Open-Source C++ Library for Robotics, Optimal and Model Predictive Control,"* IEEE SIMPAR 2018 ([arXiv:1801.04290](https://arxiv.org/abs/1801.04290)) — see [How to Cite](#how-to-cite).
>
> **For AI coding agents:** See [AGENTS.md](AGENTS.md), [skills/control-toolbox/SKILL.md](skills/control-toolbox/SKILL.md), and [llms.txt](llms.txt).

## Examples

All flagship examples follow a consistent, self-documenting structure (`Config` block at the top, numbered setup stages, `--help`, and `--csv` export) so both humans and agents can read, run, and modify them in minutes.

<table>
  <tr>
    <td align="center" colspan="2">
      <a href="ct/examples/07_panda_gaze_mpc.cpp"><img src="docs/media/panda_gaze.gif" alt="Franka Panda Reactive Visual Gaze Tracking and Range Corridor" width="76%"/></a><br/>
      <b>07 · Franka Panda Reactive Visual Gaze + Hard Range Corridor</b> (<a href="ct/examples/07_panda_gaze_mpc.cpp">C++</a>)<br/>
      7-DOF arm · Causal <code>GnmsMPC</code> optical aiming on stochastic 3D target + HPIPM <code>[0.28, 0.44] m</code> corridor (<code>8.6 ms</code> med, <code>0.30°</code> RMS gaze)
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="ct/examples/06_mujoco_panda_push.cpp"><img src="docs/media/mujoco_panda_push.gif" alt="MuJoCo Panda URDF Tabletop Crate Push"/></a><br/>
      <b>06 · MuJoCo Panda Cluttered Tabletop Push</b> (<a href="ct/examples/06_mujoco_panda_push.cpp">C++</a>)<br/>
      Real <code>panda.urdf</code> in MuJoCo <code>mjSpec</code> · <code>mjd_transitionFD</code> contact gradients (<code>15.2 ms/step</code>, <code>2.7 cm</code> goal error)
    </td>
    <td align="center" width="50%">
      <a href="ct/examples/05_anymal_canyon_jump.cpp"><img src="docs/media/anymal_canyon.gif" alt="ANYmal C 1.1m Canyon Leap"/></a><br/>
      <b>05 · ANYmal C 1.1 m Canyon Leap</b> (<a href="ct/examples/05_anymal_canyon_jump.cpp">C++</a>)<br/>
      37-state floating base · <code>ct::pinocchio</code> ABA + analytical contact derivs (<code>21.5 s</code>)
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="ct/examples/04_dual_arm_bimanual_mpc.cpp"><img src="docs/media/dual_arm_bimanual.gif" alt="15-DOF G1 Switched-System Handover"/></a><br/>
      <b>04 · Unitree G1 Switched-System Handover</b> (<a href="ct/examples/04_dual_arm_bimanual_mpc.cpp">C++</a> · <a href="ct/python/examples/04_dual_arm_handover.py">Python</a>)<br/>
      15-DOF upper body · <code>FromSwitched</code> 2.0 kg payload transfer (<code>192 ms</code>)
    </td>
    <td align="center" width="50%">
      <a href="ct/examples/03_panda_taskspace_mpc.cpp"><img src="docs/media/panda_mpc.gif" alt="Franka Panda Task-Space MPC"/></a><br/>
      <b>03 · Franka Panda SE(3) MPC</b> (<a href="ct/examples/03_panda_taskspace_mpc.cpp">C++</a> · <a href="ct/python/examples/03_panda_taskspace_mpc.py">Python</a>)<br/>
      7-DOF arm · <code>TaskSpacePoseTimeVarying</code> + <code>GnmsMPC</code> (<code>1.3 ms/step</code>, <code>1.3 cm</code> error)
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="ct/examples/02_quadrotor_swung_load.cpp"><img src="docs/media/quadrotor_load.gif" alt="Quadrotor with Slung Load"/></a><br/>
      <b>02 · Quadrotor + Cable-Suspended Load</b> (<a href="ct/examples/02_quadrotor_swung_load.cpp">C++</a>)<br/>
      16-state coupled Euler-Lagrange ODE · multi-threaded <code>GNMS</code> (<code>78 ms</code>)
    </td>
    <td align="center" width="50%">
      <a href="ct/examples/01_zero_to_mpc_pendulum.cpp"><img src="docs/media/pendulum_mpc.gif" alt="Zero-to-MPC Pendulum Swing-Up"/></a><br/>
      <b>01 · Constrained Double Pendulum Swing-Up</b> (<a href="ct/examples/01_zero_to_mpc_pendulum.cpp">C++</a> · <a href="ct/python/examples/01_zero_to_mpc_pendulum.py">Python</a>)<br/>
      <code>GnmsMPC</code> + HPIPM (|τ₁|≤2.8, |τ₂|≤1.1 Nm, <code>125/160</code> saturated)
    </td>
  </tr>
</table>

### Build & Run Examples

```bash
# C++ curated examples (each also accepts --csv out.csv and --help)
cmake --preset ct && cmake --build --preset ct
./build/ct/ct_ex_01_pendulum_mpc      # Constrained double pendulum swing-up MPC
./build/ct/ct_ex_02_quadrotor_load    # 16-state quadrotor + cable-suspended payload
./build/ct/ct_ex_03_panda_mpc         # 7-DOF Franka Panda SE(3) figure-8 MPC
./build/ct/ct_ex_04_dual_arm_mpc      # 15-DOF Unitree G1 switched-system 2 kg handover
./build/ct/ct_ex_05_anymal_canyon     # 37-state ANYmal C 1.1 m canyon jump
./build/ct/ct_ex_06_mujoco_panda_push  # Real Panda URDF cluttered pushing in MuJoCo (mjd_transitionFD)
./build/ct/ct_ex_07_panda_gaze         # 7-DOF Panda causal optical gaze + HPIPM [0.28, 0.44] m corridor

# Python equivalents (after installing the Python package)
python3 ct/python/examples/01_zero_to_mpc_pendulum.py
python3 ct/python/examples/03_panda_taskspace_mpc.py
python3 ct/python/examples/04_dual_arm_handover.py
```

| Example | Model (`ct_models`) | Core CT Features Demonstrated | Tunable `Config` Knobs |
| --- | --- | --- | --- |
| [`01_zero_to_mpc_pendulum.cpp`](ct/examples/01_zero_to_mpc_pendulum.cpp) | `double_pendulum` | 4-state `double_pendulum.hpp`, `GnmsMPC`, HPIPM bounds | `tau1_max`, `tau2_max`, `horizon`, `dt` |
| [`02_quadrotor_swung_load.cpp`](ct/examples/02_quadrotor_swung_load.cpp) | `quadrotor_with_load` | 16-state coupled ODE, multi-threaded `GNMS`, `HPIPM` | `goal_x/y/z`, `horizon`, `u_lb/u_ub` |
| [`03_panda_taskspace_mpc.cpp`](ct/examples/03_panda_taskspace_mpc.cpp) | `panda` | `PinocchioDynamics`, `TaskSpacePoseTimeVarying`, `GnmsMPC` | `w_lissajous`, `q_pos`, `q_rot`, `horizon` |
| [`04_dual_arm_bimanual_mpc.cpp`](ct/examples/04_dual_arm_bimanual_mpc.cpp) | `humanoid_dual_arm` | `FromUrdfString`, `FromSwitched`, `PhaseSequence`, `RBFGauss` | `payload_mass_kg`, `t_handover`, `q_meet` |
| [`05_anymal_canyon_jump.cpp`](ct/examples/05_anymal_canyon_jump.cpp) | `anymal_c` | Free-flyer Pinocchio ABA, `TerrainKind::kCanyon`, `StateBarrier` | `canyon_x0/x1`, `x_land`, `t_takeoff/land` |
| [`06_mujoco_panda_push.cpp`](ct/examples/06_mujoco_panda_push.cpp) | `panda` | MuJoCo `FromSpec` URDF, `mjd_transitionFD`, `BodyPositionAndJacobian` | `goal_x/y`, `horizon` |
| [`07_panda_gaze_mpc.cpp`](ct/examples/07_panda_gaze_mpc.cpp) | `panda` | `PinocchioDynamics`, `CostTerm::Custom` Gauss-Newton gaze, `HPIPM` range path constraints | `d_min/d_max`, `w_gaze_xy`, `seed`, `horizon` |

Minimal single-file starters are also included in `ct/examples/` (and `ct/python/examples/`): [`lqr_pendulum.cpp`](ct/examples/lqr_pendulum.cpp) (`ct_ex_lqr_pendulum`), [`ilqr_box_pendulum.cpp`](ct/examples/ilqr_box_pendulum.cpp) (`ct_ex_ilqr_box_pendulum`), [`mujoco_cartpole_mpc.cpp`](ct/examples/mujoco_cartpole_mpc.cpp) (`ct_ex_mujoco_cartpole_mpc`), [`ekf_diff_drive.cpp`](ct/examples/ekf_diff_drive.cpp) / [`.py`](ct/python/examples/ekf_diff_drive.py) (`ct_ex_ekf_diff_drive`), and [`dob_stiction_robot.cpp`](ct/examples/dob_stiction_robot.cpp) / [`.py`](ct/python/examples/dob_stiction_robot.py) (`ct_ex_dob_stiction_robot`).

> **Pinocchio Analytical Contact Dynamics (`ct::pinocchio`):** On the 2.6 s (`N = 260`) quadruped 1.1 m canyon jump benchmark (`05_anymal_canyon_jump`), `PinocchioDynamics` loading `anymal_c.urdf` at runtime with analytical `computeABADerivatives` + analytical contact derivatives solves in **`~21.5 s`** with zero codegen.
>
> **MuJoCo Contact Physics (`ct::mujoco`):** `06_mujoco_panda_push` parses `panda.urdf` via `mj_parseXML` into an `mjSpec` cluttered tabletop with 3 physical obstacle pillars (`nx=18, nu=7`) and runs `GnmsMPC` at **`15.2 ms/step`** (`2.7 cm` goal error, `0` obstacle hits) using thread-local `mjd_transitionFD` workspaces. Solver scope: out-of-contact steps have `||d(crate)/du|| == 0`, so pushing tasks need explicit end-effector-to-object alignment costs plus soft contact compliance (`solref[0] >= 3*dt`).

## Modules
- **`ct::ct`** (`ct/`): Modern compiled C++20 optimal control core:
  - **Modeling & Integration**: `DiscreteDynamics`, `RK4Integrator` (variational Jacobians), `SemiImplicitEulerIntegrator`, `ImplicitEulerIntegrator`, `ODE45Integrator`, `SwitchedDiscreteDynamics`, `PhaseSequence`, `ExactDiscretize`, `FiniteDiffLinearizer`, `FromCLibrary`, and stack-allocated AD (`ct/ad.hpp`: `Dual<N>`, `MakeAutoDiffOde`, `MakeAutoDiffDiscrete`).
  - **Optimal Control & MPC**: `Lqr`/`Dlqr`/`CARE`/`DARE`/`FHDTLQR`, `LQOCSolver` (unconstrained Riccati + constrained HPIPM IPM with `SolveWithFixedFactorization`), `ILQR`, **`GNMS`** (multi-threaded Gauss-Newton Multiple Shooting with `Options::Offline()` and RTI `Mpc()`, plus toggleable **Funnel + 1-step SOC** globalization), **`DmsSolver`** (sparse IPOPT DMS), `MPC`, and **`GnmsMPC`** (split `Prepare`/`Feedback` RTI + optional Funnel MPC).
  - **Composite Time-Varying & Task-Space Costs**: `CostModel::Composite`, `TimeActivation` (`Constant`, `Single`, `Barrier`, `Linear`, `Periodic`, `RBFGauss`, `Custom`), `CostTerm` (`Quadratic`, `QuadraticTimeVarying`, `SmoothAbs`, `StateBarrier`, `ControlBarrier`, `Mixed`, `Linear`, **`TaskSpacePosition`**, **`TaskSpacePose`** using exact $SO(3)$ left inverse Jacobian, `Custom`), and `ConstraintSet`.
  - **Control & Estimation**: `PID`, `StateFeedbackPolicy`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `SteadyStateKalmanFilter`, `DisturbanceObserver`.
- **`ct::pinocchio`** (`ct/include/ct/pinocchio.hpp`): Optional **Pinocchio v3** bridge (`PinocchioDynamics`) supporting URDF and MJCF models (`FromUrdf`, `FromUrdfString`, `FromMjcf`), **analytical `computeABADerivatives`** + exact free-flyer quaternion chain rule + smooth multi-terrain contact model (`TerrainKind::kFlat`, `kCanyon`, `kStairs`, `kCustom`) + operational frame `CreateTaskSpacePositionCost` / `CreateTaskSpacePoseCost`.
- **`ct::mujoco`** (`ct/include/ct/mujoco.hpp`): Optional native MuJoCo bridge (`mj_step` + `mjd_transitionFD`).
- **`ct::models`** (`ct_models/`): Lightweight, self-contained **Example Asset Library** of 7 models (`pendulum`, `double_pendulum`, `quadrotor`, `quadrotor_with_load`, `panda`, `anymal_c`, `humanoid_dual_arm`) with standalone C++20 headers plus URDF + MJCF descriptions and `ct.models` in Python.
- **`ct` Python package**: `nanobind` bindings for NumPy with `.pyi` stubs plus `ct.compile_ode` / `ct.compile_discrete_dynamics` (supports `auto_jacobian=True`).
- **`ct-solve`**: Standalone zero-dependency JSON CLI for `lqr`, `dlqr`, and `lqoc`.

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

### Dependencies (Ubuntu 22.04/24.04 LTS & macOS 15+)
- **Ubuntu (`x86_64` / `aarch64`)**:
  - Minimal `ct::ct` (`Eigen3` + `cmake` ≥ 3.20 + C++20): `./ct/install_deps.sh --minimal` (optional `./ct/install_hpipm.sh` for BLASFEO `0.1.4.3` + HPIPM `0.1.4`).
  - Full C++/Python dependencies (adds Clang, IPOPT, GTest, Python ≥ 3.10): `./ct/install_deps.sh --full` (append `--cppadcg` only if building CppADCodeGen).
- **macOS (`arm64` Apple Silicon & `x86_64`, Xcode Command Line Tools + Homebrew)**:
  - Install Xcode CLT (`xcode-select --install`), then `./ct/install_deps.sh --minimal` (or `--full` for Homebrew `eigen@3`, `ipopt`, `pkgconf`, `googletest`, `python`, `numpy`), plus `./ct/install_hpipm.sh`.
  - If installing your own downstream C++ executables against shared backends on macOS, set `set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)` in your `CMakeLists.txt`.
  - Optional lint targets (`check-format`, `check-tidy`) use `clang-format` / `clang-tidy` (on macOS, install via `brew install clang-format llvm`).
- **Optional Pinocchio v3 (`ct::pinocchio`) & MuJoCo 3.5 (`ct::mujoco`)**: `./ct/install_pinocchio.sh` and `./ct/install_mujoco.sh` (installs DMG `mujoco.framework` on macOS).

### CMake `FetchContent` / `find_package` (`ct::ct`)
```cmake
include(FetchContent)
FetchContent_Declare(
  ct
  GIT_REPOSITORY https://github.com/ethz-adrl/control-toolbox.git
  GIT_TAG v4.0.1-beta
  SOURCE_SUBDIR ct
)
FetchContent_MakeAvailable(ct)
target_link_libraries(my_app PRIVATE ct::ct)
```
Or if installed locally: `find_package(ct REQUIRED)` and link `ct::ct` (plus optional `ct::pinocchio`, `ct::mujoco`, and `find_package(ct_models)` -> `ct::models`).

### Build & Run Tests
```bash
# Fast ct::ct + ct::pinocchio + ct::models preset (GCC/AppleClang, strict warnings + HPIPM)
cmake --preset ct && cmake --build --preset ct && ctest --preset ct --output-on-failure

# Release build with full optional backends
cmake --preset dev && cmake --build --preset dev && ctest --preset dev --timeout 60 --output-on-failure

# Clang / ASan+UBSan presets and lint targets
cmake --preset clang && cmake --build --preset clang && ctest --preset clang
cmake --preset asan && cmake --build --preset asan && ctest --preset asan
cmake --build build/ct --target check-format check-tidy
```

### Python Installation & Quick Example
The Python package bundles `ct._ct`, `ct.models` URDF/MJCF assets, and the `ct-solve` CLI (`ct-solve --mode lqr`):
```bash
pip install "scikit-build-core>=0.10" "nanobind>=2.4" "numpy>=1.24" pytest
pip install --no-build-isolation --no-deps .   # or -e . for editable development
# With uv / isolated dependencies in custom prefixes:
# uv pip install --no-build-isolation --no-deps -C "cmake.define.CMAKE_PREFIX_PATH=/opt/blasfeo;/opt/hpipm;/opt/pinocchio;/opt/mujoco" .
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

## How to Cite

If you use the Control Toolbox in academic work, please cite the original CT paper:

- Markus Giftthaler, Michael Neunert, Markus Stäuble, and Jonas Buchli, *"The Control Toolbox — An Open-Source C++ Library for Robotics, Optimal and Model Predictive Control,"* **2018 IEEE International Conference on Simulation, Modeling, and Programming for Autonomous Robots (SIMPAR)**, pp. 123–129 (Best Student Paper Award, [arXiv:1801.04290](https://arxiv.org/abs/1801.04290)).

```bibtex
@article{adrlCT,
  title={The control toolbox -- An open-source C++ library for robotics, optimal and model predictive control},
  author={Markus Giftthaler and Michael Neunert and Markus St{\"a}uble and Jonas Buchli},
  journal={2018 IEEE International Conference on Simulation, Modeling, and Programming for Autonomous Robots (SIMPAR)},
  year={2018},
  pages={123-129}
}
```
