---
name: ct-robotics-models
description: Configure PinocchioDynamics (URDF/MJCF, floating-base xyzw quaternions, analytical ABA & terrain contact derivatives) and MuJoCoDynamics (mjSpec, mjd_transitionFD, contact-rich MPC) with ct_models.
---

# Control Toolbox Robotics & Physics Engines

Use this skill when optimizing trajectories or running MPC on `ct_models` (`panda`, `anymal_c`, `humanoid_dual_arm`, `quadrotor_with_load`) with **Pinocchio** or **MuJoCo**.

## 1. Asset Discovery (`ct_models` / `ct.models`)
- List or inspect models via MCP tool `ct_list_models`, `ct.models.urdf_path(name)` / `ct::models::UrdfPath(name)`, and `ct.models.mjcf_path(name)` / `ct::models::MjcfPath(name)`.

## 2. Pinocchio (`ct::pinocchio` / `ct.PinocchioDynamics`)
- **Include**: `"ct/pinocchio.hpp"` (`PinocchioDynamics` lives in `namespace ct::`, not `ct::pinocchio::`).
- **Floating-base convention**:
  - `q = [px, py, pz, qx, qy, qz, qw, q_joints...]` (**`xyzw` quaternion order**)
  - `v = [v_body(3), w_body(3), q_dot_joints...]`
  - `nu = nv - 6` (unactuated 6-DOF base)
- **Thread safety**: Copying `PinocchioDynamics` shares the immutable model with an independent `Data` workspace per copy (`GNMS` multi-threading safe).
- **Analytical contact & task space**: Configure `ContactParams` (`TerrainKind::kFlat`, `kCanyon`, `kStairs`, `kCustom`) and use `create_task_space_position_cost` / `create_task_space_pose_cost` for `ee_frame` or `left/right_rubber_hand`.

## 3. MuJoCo (`ct::mujoco` / `ct.MuJoCoDynamics`)
- State ordering is `[qpos; qvel; act]` (`nx = nq + nv + na`, `nu = ctrl`).
- Uses native `mjd_transitionFD` when `nq == nv && substeps == 1`, falling back cleanly to centered FD otherwise.
- **Contact-rich manipulation**: When out of contact, `||d(object)/du|| == 0`; include an end-effector-to-object reaching term and keep `solref[0] >= 3 * dt` for informative finite-difference contact gradients.
