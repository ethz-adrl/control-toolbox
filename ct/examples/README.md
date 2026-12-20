# C++ Examples

## Curated Zero-to-MPC Examples
- [`01_zero_to_mpc_pendulum.cpp`](01_zero_to_mpc_pendulum.cpp) — Constrained double pendulum swing-up (`GnmsMPC` + HPIPM)
- [`02_quadrotor_swung_load.cpp`](02_quadrotor_swung_load.cpp) — 16-state quadrotor + cable-suspended payload (`GNMS`)
- [`03_panda_taskspace_mpc.cpp`](03_panda_taskspace_mpc.cpp) — 7-DOF Franka Panda SE(3) figure-8 tracking (`PinocchioDynamics`)
- [`04_dual_arm_bimanual_mpc.cpp`](04_dual_arm_bimanual_mpc.cpp) — 15-DOF Unitree G1 switched-system bimanual handover (`FromSwitched`)
- [`05_anymal_canyon_jump.cpp`](05_anymal_canyon_jump.cpp) — 37-state ANYmal C canyon jump (`PinocchioDynamics` + `TerrainKind::kCanyon`)
- [`06_mujoco_panda_push.cpp`](06_mujoco_panda_push.cpp) — Cluttered tabletop object pushing in MuJoCo (`MuJoCoDynamics`)
- [`07_panda_gaze_mpc.cpp`](07_panda_gaze_mpc.cpp) — Reactive 7-DOF Panda visual gaze tracking + hard `[0.28, 0.44] m` range corridor on a stochastic 3D target

## Single-File Starters
- [`lqr_pendulum.cpp`](lqr_pendulum.cpp), [`ilqr_box_pendulum.cpp`](ilqr_box_pendulum.cpp), [`mujoco_cartpole_mpc.cpp`](mujoco_cartpole_mpc.cpp), [`ekf_diff_drive.cpp`](ekf_diff_drive.cpp), [`dob_stiction_robot.cpp`](dob_stiction_robot.cpp)

---

## 07 · Franka Panda Reactive Visual Gaze Preview ([`07_panda_gaze_mpc.cpp`](07_panda_gaze_mpc.cpp))

Causal optical aiming (`ee_frame +Z`) + HPIPM hard nonlinear `[0.28, 0.44] m` stand-off path constraints tracking an unpredictable stochastic 3D target:

![7-DOF Franka Panda Reactive Gaze & Range Corridor](panda_gaze.gif)

```bash
cmake --preset ct && cmake --build --preset ct --target ct_ex_07_panda_gaze
./build/ct/ct_ex_07_panda_gaze
```
