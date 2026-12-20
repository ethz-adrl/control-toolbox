# Control Toolbox (CT v4)

**Zero-allocation C++20 optimal control, trajectory optimization, model predictive control (MPC), and estimation for robotics**, with Python (`nanobind`) bindings, zero-GIL JIT ODE compilation (`ct.compile_ode`), analytical **Pinocchio** & **MuJoCo** rigid-body dynamics, and a standalone CLI solver (`ct-solve`).

- **Supported Platforms:** Ubuntu 22.04 / 24.04 LTS (`x86_64`, `aarch64`) and macOS 15+ (`arm64` Apple Silicon & Intel Homebrew).
- **Original Paper:** Giftthaler et al., *"The Control Toolbox — An Open-Source C++ Library for Robotics, Optimal and Model Predictive Control,"* IEEE SIMPAR 2018 ([arXiv:1801.04290](https://arxiv.org/abs/1801.04290)) — see [How to Cite](#how-to-cite).
- **Agent & Tooling Docs:** [AGENTS.md](AGENTS.md) · [skills/control-toolbox/SKILL.md](skills/control-toolbox/SKILL.md) · [llms.txt](llms.txt)

---

## Key Capabilities

| Area | Highlights |
| --- | --- |
| **Trajectory Optimization & MPC** | `GNMS` (multi-threaded Gauss-Newton Multiple Shooting with **Funnel + 1-step SOC** globalization), `ILQR` (parallel closed-loop rollout), `DmsSolver` (sparse IPOPT DMS), and sub-millisecond `GnmsMPC` / `MPC` (split `Prepare` / `Feedback` Real-Time Iteration). |
| **LQOC / QP Backends** | Analytical Riccati (`Lqr` / `Dlqr` / `CARE` / `DARE` / `FHDTLQR`), projected-Newton active-set **Box-Riccati**, and warm-started sparse **HPIPM** interior-point QP (`LQOCSolver` + `SolveWithFixedFactorization`). |
| **Unified Solver Presets** | Single `SolverOptions` configuration (`ILQROptions` / `GNMSOptions` aliases) with four scenarios: `Offline()`, `Mpc()` (RTI + soft state bounds), `MpcGlobalized()`, and `MpcBox()`. |
| **Rigid-Body Physics (`ct::pinocchio`, `ct::mujoco`)** | Runtime URDF/MJCF loading with Pinocchio v3 ABA + analytical `computeABADerivatives` + smooth analytical terrain contacts (`kFlat`, `kCanyon`, `kStairs`, `kCustom`), or native MuJoCo (`mj_step` + `mjd_transitionFD`). |
| **Custom Dynamics & Stack AD** | `RK4`, `SemiImplicitEuler`, `ImplicitEuler`, adaptive `ODE45`, `FromSwitched` / `PhaseSequence`, C library plugins (`FromCLibrary`), stack-allocated AD (`Dual<N>`, `MakeAutoDiffOde`), and Python `ct.compile_ode(..., auto_jacobian=True)`. |
| **Cost & Estimation** | `CostModel::Composite` with `TimeActivation` profiles and task-space $SE(3)$ tracking (`TaskSpacePosition`, `TaskSpacePose` via exact $SO(3)$ left inverse Jacobian), plus `PID`, `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `SteadyStateKalmanFilter`, and `DisturbanceObserver`. |

---

## Examples

Flagship examples follow a uniform structure (`Config` struct at the top, numbered setup stages, `--help`, and `--csv` export).

<table>
  <tr>
    <td align="center" width="50%">
      <a href="ct/examples/06_mujoco_panda_push.cpp"><img src="docs/media/mujoco_panda_push.gif" alt="MuJoCo Panda Tabletop Crate Push"/></a><br/>
      <b>06 · MuJoCo Panda Cluttered Tabletop Push</b> (<a href="ct/examples/06_mujoco_panda_push.cpp">C++</a>)<br/>
      <code>panda.urdf</code> + obstacles in MuJoCo <code>mjSpec</code> · <code>mjd_transitionFD</code> contact gradients
    </td>
    <td align="center" width="50%">
      <a href="ct/examples/05_anymal_canyon_jump.cpp"><img src="docs/media/anymal_canyon.gif" alt="ANYmal C 1.1 m Canyon Leap"/></a><br/>
      <b>05 · ANYmal C 1.1 m Canyon Leap</b> (<a href="ct/examples/05_anymal_canyon_jump.cpp">C++</a>)<br/>
      37-state floating base · <code>ct::pinocchio</code> ABA + analytical terrain contact derivatives
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="ct/examples/04_dual_arm_bimanual_mpc.cpp"><img src="docs/media/dual_arm_bimanual.gif" alt="15-DOF G1 Switched-System Handover"/></a><br/>
      <b>04 · Unitree G1 Switched-System Handover</b> (<a href="ct/examples/04_dual_arm_bimanual_mpc.cpp">C++</a> · <a href="ct/python/examples/04_dual_arm_handover.py">Python</a>)<br/>
      15-DOF upper body · <code>FromSwitched</code> 2.0 kg payload transfer
    </td>
    <td align="center" width="50%">
      <a href="ct/examples/03_panda_taskspace_mpc.cpp"><img src="docs/media/panda_mpc.gif" alt="Franka Panda Task-Space MPC"/></a><br/>
      <b>03 · Franka Panda SE(3) MPC</b> (<a href="ct/examples/03_panda_taskspace_mpc.cpp">C++</a> · <a href="ct/python/examples/03_panda_taskspace_mpc.py">Python</a>)<br/>
      7-DOF arm · <code>TaskSpacePoseTimeVarying</code> + <code>GnmsMPC</code> torque limits
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="ct/examples/02_quadrotor_swung_load.cpp"><img src="docs/media/quadrotor_load.gif" alt="Quadrotor with Slung Load"/></a><br/>
      <b>02 · Quadrotor + Cable-Suspended Load</b> (<a href="ct/examples/02_quadrotor_swung_load.cpp">C++</a>)<br/>
      16-state coupled Euler-Lagrange ODE · multi-threaded <code>GNMS</code> + HPIPM
    </td>
    <td align="center" width="50%">
      <a href="ct/examples/01_zero_to_mpc_pendulum.cpp"><img src="docs/media/pendulum_mpc.gif" alt="Zero-to-MPC Pendulum Swing-Up"/></a><br/>
      <b>01 · Constrained Double Pendulum Swing-Up</b> (<a href="ct/examples/01_zero_to_mpc_pendulum.cpp">C++</a> · <a href="ct/python/examples/01_zero_to_mpc_pendulum.py">Python</a>)<br/>
      <code>GnmsMPC</code> + HPIPM actuator saturation (|τ₁| ≤ 2.8, |τ₂| ≤ 1.1 Nm)
    </td>
  </tr>
</table>

<details>
<summary><b>Example Index & Run Commands (01–07 + Starters)</b></summary>

| Target | Model (`ct_models`) | Demonstrates | Source |
| --- | --- | --- | --- |
| `ct_ex_01_pendulum_mpc` | `double_pendulum` | `double_pendulum.hpp`, `GnmsMPC`, HPIPM bounds | [C++](ct/examples/01_zero_to_mpc_pendulum.cpp) · [Py](ct/python/examples/01_zero_to_mpc_pendulum.py) |
| `ct_ex_02_quadrotor_load` | `quadrotor_with_load` | 16-state ODE, multi-threaded `GNMS`, `HPIPM` | [C++](ct/examples/02_quadrotor_swung_load.cpp) |
| `ct_ex_03_panda_mpc` | `panda` | `PinocchioDynamics`, `TaskSpacePoseTimeVarying`, `GnmsMPC` | [C++](ct/examples/03_panda_taskspace_mpc.cpp) · [Py](ct/python/examples/03_panda_taskspace_mpc.py) |
| `ct_ex_04_dual_arm_mpc` | `humanoid_dual_arm` | `FromUrdfString`, `FromSwitched`, `PhaseSequence`, `RBFGauss` | [C++](ct/examples/04_dual_arm_bimanual_mpc.cpp) · [Py](ct/python/examples/04_dual_arm_handover.py) |
| `ct_ex_05_anymal_canyon` | `anymal_c` | Free-flyer Pinocchio ABA, `TerrainKind::kCanyon`, `StateBarrier` | [C++](ct/examples/05_anymal_canyon_jump.cpp) |
| `ct_ex_06_mujoco_panda_push` | `panda` | MuJoCo `FromSpec` URDF, `mjd_transitionFD`, `BodyPositionAndJacobian` | [C++](ct/examples/06_mujoco_panda_push.cpp) |
| `ct_ex_07_panda_gaze` | `panda` | Optical gaze `CostTerm::Custom` + HPIPM `[0.28, 0.44] m` range corridor | [C++](ct/examples/07_panda_gaze_mpc.cpp) · [Preview](ct/examples/README.md) |

Additional single-file starters in `ct/examples/` and `ct/python/examples/`: [`lqr_pendulum.cpp`](ct/examples/lqr_pendulum.cpp), [`ilqr_box_pendulum.cpp`](ct/examples/ilqr_box_pendulum.cpp), [`mujoco_cartpole_mpc.cpp`](ct/examples/mujoco_cartpole_mpc.cpp), [`ekf_diff_drive.cpp`](ct/examples/ekf_diff_drive.cpp) / [`.py`](ct/python/examples/ekf_diff_drive.py), and [`dob_stiction_robot.cpp`](ct/examples/dob_stiction_robot.cpp) / [`.py`](ct/python/examples/dob_stiction_robot.py).

```bash
cmake --preset ct && cmake --build --preset ct
./build/ct/ct_ex_03_panda_mpc          # pass --csv out.csv or --help to any flagship example
python3 ct/python/examples/03_panda_taskspace_mpc.py
```

</details>

---

## Repository Layout & Assets

| Component | Target | Contents |
| --- | --- | --- |
| Core Library | `ct::ct` | [ct/](ct/) — Dynamics, integrators, stack AD, LQOC (`HPIPM` + Box-Riccati), `ILQR`, `GNMS`, `MPC`, `GnmsMPC`, estimation, and `ct-solve` CLI. |
| Pinocchio Bridge | `ct::pinocchio` | [pinocchio.hpp](ct/include/ct/pinocchio.hpp) — Analytical ABA + derivatives, free-flyer quaternions, terrain contact, task-space costs. |
| MuJoCo Bridge | `ct::mujoco` | [mujoco.hpp](ct/include/ct/mujoco.hpp) — Native `mj_step`, `mjd_transitionFD`, body/site Jacobians, contact diagnostics. |
| IPOPT DMS | `ct::dms` | Sparse Nonlinear Programming Direct Multiple Shooting (`DmsSolver`). |
| Robot Assets | `ct::models` | [ct_models/](ct_models/) — Header-only ODEs + URDF/MJCF assets (`pendulum`, `double_pendulum`, `quadrotor`, `quadrotor_with_load`, `panda`, `anymal_c`, `humanoid_dual_arm`; see [`ct_models/README.md`](ct_models/README.md)). |

---

## Quick Start

### 1. Dependencies

* **Ubuntu 22.04 / 24.04 (`x86_64` / `aarch64`):**
  * Core (`Eigen3` + CMake ≥ 3.20 + C++20): [`./ct/install_deps.sh`](ct/install_deps.sh) `--minimal`
  * Optional BLASFEO + HPIPM: [`./ct/install_hpipm.sh`](ct/install_hpipm.sh)
  * Full dev tools (Clang, IPOPT, GTest, Python ≥ 3.10): [`./ct/install_deps.sh`](ct/install_deps.sh) `--full`
* **macOS 15+ (Xcode CLT + Homebrew):**
  * Run `xcode-select --install`, then [`./ct/install_deps.sh`](ct/install_deps.sh) `--minimal` (or `--full`) and [`./ct/install_hpipm.sh`](ct/install_hpipm.sh).
  * For downstream C++ installs linked to shared backends, set `set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)`.
* **Optional Rigid-Body Engines (Ubuntu & macOS):**
  * Pinocchio v3: [`./ct/install_pinocchio.sh`](ct/install_pinocchio.sh)
  * MuJoCo 3.5: [`./ct/install_mujoco.sh`](ct/install_mujoco.sh)

### 2. Build, Test, and Lint

```bash
# Release build (ct::ct + enabled optional backends) and CTest
cmake --preset ct && cmake --build --preset ct && ctest --preset ct --output-on-failure

# Full-feature Release, Clang, or ASan+UBSan presets
cmake --preset dev && cmake --build --preset dev && ctest --preset dev
cmake --preset clang && cmake --build --preset clang && ctest --preset clang
cmake --preset asan && cmake --build --preset asan && ctest --preset asan

# Formatting and static checks (requires clang-format / clang-tidy)
cmake --build build/ct --target check-format check-tidy
```

### 3. CMake Integration (`FetchContent` or `find_package`)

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

For local installs, use `find_package(ct REQUIRED)` (`ct::ct`, optional `ct::pinocchio`, `ct::mujoco`, `ct::dms`) and `find_package(ct_models)` (`ct::models`).

### 4. Python Package & Minimal MPC Example

The Python distribution bundles `ct._ct`, `ct.models` assets, and the `ct-solve` CLI (`ct-solve --mode lqr`):

```bash
pip install "scikit-build-core>=0.10" "nanobind>=2.4" "numpy>=1.24" pytest
pip install --no-build-isolation --no-deps .   # or -e . for editable development
# With custom backend prefixes (e.g. /opt/hpipm):
# uv pip install --no-build-isolation --no-deps -C "cmake.define.CMAKE_PREFIX_PATH=/opt/blasfeo;/opt/hpipm;/opt/pinocchio;/opt/mujoco" .
pytest -v ct/python/tests
```

```python
import numpy as np
import ct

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

mpc = ct.GnmsMPC(dyn, cost, 20, 0.02, ct.SolverOptions.mpc())
mpc.set_input_bounds(-pin.effort_limits(), pin.effort_limits())
u0, res = mpc.step(0.0, x0)
```

### 5. Benchmarks

```bash
./build/ct/ct/ct_bench_double_pendulum
./build/ct/ct/ct_bench_quadrotor
./build/ct/ct/ct_bench_integrators
./build/ct/ct/ct_bench_gnms_globalization
./build/ct/ct_ex_05_anymal_canyon
```

---

## How to Cite

If you use the Control Toolbox in academic work, please cite the original CT paper:

> Markus Giftthaler, Michael Neunert, Markus Stäuble, and Jonas Buchli, *"The Control Toolbox — An Open-Source C++ Library for Robotics, Optimal and Model Predictive Control,"* **2018 IEEE International Conference on Simulation, Modeling, and Programming for Autonomous Robots (SIMPAR)**, pp. 123–129 (Best Student Paper Award, [arXiv:1801.04290](https://arxiv.org/abs/1801.04290)).

```bibtex
@inproceedings{adrlCT,
  title     = {The Control Toolbox -- An Open-Source C++ Library for Robotics, Optimal and Model Predictive Control},
  author    = {Giftthaler, Markus and Neunert, Michael and St{\"a}uble, Markus and Buchli, Jonas},
  booktitle = {2018 IEEE International Conference on Simulation, Modeling, and Programming for Autonomous Robots (SIMPAR)},
  year      = {2018},
  pages     = {123--129}
}
```
