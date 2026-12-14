# ct_models — Curated Robotics Asset & Benchmark Model Library

`ct_models` is a lightweight, RobCoGen-free collection of **7 standard optimal control & robotics models**, combining standalone analytical ODEs/Jacobians (`pendulum`, `double_pendulum`, `quadrotor`, `quadrotor_with_load`) with self-contained URDF + MJCF descriptions for Pinocchio and MuJoCo (`panda`, `anymal_c`, `humanoid_dual_arm`).

| Model | Domain | State (`nx`) | Control (`nu`) | Formats | Key Operational Frames |
| --- | --- | :---: | :---: | --- | --- |
| `pendulum` | Standalone / Underactuated | 2 | 1 | C++ header, URDF, MJCF | `tip` |
| `double_pendulum` | Standalone / Acrobot-Pendubot | 4 | 2 | C++ header, URDF, MJCF | `tip` |
| `quadrotor` | Standalone / Aerial 6-DOF | 12 | 4 | C++ header, URDF, MJCF | `body` |
| `quadrotor_with_load` | Standalone / Cable Payload | 16 | 4 | C++ header, URDF, MJCF | `body`, `load_center` |
| `panda` | 7-DOF Manipulator (Apache-2.0) | 14 | 7 | URDF, MJCF | `ee_frame` |
| `anymal_c` | 12-DOF Quadruped (BSD-3-Clause) | 37 | 12 | URDF, MJCF | `LF_FOOT`, `RF_FOOT`, `LH_FOOT`, `RH_FOOT` |
| `humanoid_dual_arm` | 15-DOF G1 Upper Body (BSD-3-Clause) | 30 | 15 | URDF, MJCF | `left_rubber_hand`, `right_rubber_hand`, `head_link` |
