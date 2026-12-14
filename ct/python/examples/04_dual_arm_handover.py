"""Zero-to-MPC 04: Switched-system 15-DOF Unitree G1 bimanual payload handover.

Model:   `humanoid_dual_arm` (nx=30, nu=15: waist_yaw + 7 left + 7 right)
Physics: `ct.DiscreteDynamics.from_switched` switches between two Pinocchio
         URDF models (`from_urdf_string`):
           - Mode 0 (t < t_handover):  2.0 kg payload attached to left hand
           - Mode 1 (t >= t_handover): 2.0 kg payload attached to right hand

Run:
  python3 ct/python/examples/04_dual_arm_handover.py
"""

from __future__ import annotations

import time
import numpy as np
import ct


# Key tunable parameters
DT = 0.025
HORIZON = 100
T_HANDOVER = 1.25
PAYLOAD_MASS_KG = 2.0


def attach_payload_to_hand(urdf_xml: str, hand_link: str, mass_kg: float) -> str:
    """Appends a rigid payload link onto `hand_link` in URDF XML."""
    addon = f"""
  <link name="handover_payload">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <mass value="{mass_kg}" />
      <inertia ixx="0.004" ixy="0" ixz="0" iyy="0.004" iyz="0" izz="0.004" />
    </inertial>
  </link>
  <joint name="handover_payload_joint" type="fixed">
    <origin xyz="0.045 0 0" rpy="0 0 0" />
    <parent link="{hand_link}" />
    <child link="handover_payload" />
  </joint>
</robot>
"""
    pos = urdf_xml.rfind("</robot>")
    assert pos != -1, "Invalid URDF XML: missing </robot>"
    return urdf_xml[:pos] + addon


def main() -> None:
    assert ct.HAS_PINOCCHIO, "Build with Pinocchio enabled to run handover example"

    # 1. Mode 0 (left carry) and Mode 1 (right carry) via from_urdf_string
    with open(ct.models.urdf_path("humanoid_dual_arm"), encoding="utf-8") as f:
        base_urdf = f.read()

    pin_left = ct.PinocchioDynamics.from_urdf_string(
        attach_payload_to_hand(base_urdf, "left_rubber_hand", PAYLOAD_MASS_KG)
    )
    pin_right = ct.PinocchioDynamics.from_urdf_string(
        attach_payload_to_hand(base_urdf, "right_rubber_hand", PAYLOAD_MASS_KG)
    )
    pin_left.joint_damping = 0.30
    pin_right.joint_damping = 0.30
    nx, nu = pin_left.nx, pin_left.nu

    schedule = ct.PhaseSequence(0)
    schedule.add_switch(T_HANDOVER, 1)
    dyn = ct.DiscreteDynamics.from_switched(
        nx,
        nu,
        [
            pin_left.as_discrete_dynamics(DT, 1, use_semi_implicit=True),
            pin_right.as_discrete_dynamics(DT, 1, use_semi_implicit=True),
        ],
        schedule,
    )

    x0 = np.zeros(nx)
    x0[[0, 1, 2, 4, 8, 9, 11]] = [0.48, 0.25, 0.65, 0.25, 0.30, -0.25, 0.35]
    x_rest = np.zeros(nx)
    x_rest[[1, 2, 4, 8, 9, 11]] = [0.20, 0.25, 0.55, 0.20, -0.25, 0.55]

    l_id = pin_left.frame_id("left_rubber_hand")
    r_id = pin_left.frame_id("right_rubber_hand")
    p_pickup, _ = pin_left.frame_pose(x0[:nu], l_id)
    p_meet_l = np.array([0.28, 0.035, 0.22])
    p_meet_r = np.array([0.28, -0.035, 0.22])
    p_dropoff = np.array([0.20, -0.35, 0.44])
    p_left_retract = np.array([0.16, 0.32, 0.04])

    # 2. Time-activated handover & placement objective
    cost = ct.CostModel.composite(nx, nu)
    Q_meet = np.eye(3) * 1400.0
    cost.add_stage_term(
        pin_left.create_task_space_position_cost("left_rubber_hand", Q_meet, p_meet_l),
        ct.TimeActivation.rbf_gauss([T_HANDOVER], 0.09, 1.0),
    )
    cost.add_stage_term(
        pin_left.create_task_space_position_cost("right_rubber_hand", Q_meet, p_meet_r),
        ct.TimeActivation.rbf_gauss([T_HANDOVER], 0.09, 1.0),
    )
    cost.add_stage_term(
        pin_left.create_task_space_position_cost(
            "left_rubber_hand", np.eye(3) * 180.0, p_pickup
        ),
        ct.TimeActivation.single(0.0, 0.25, 1.0),
    )

    Q_place = np.eye(3) * 420.0
    place_term = pin_right.create_task_space_position_cost(
        "right_rubber_hand", Q_place, p_dropoff, Q_place * 3.0
    )
    cost.add_stage_term(place_term, ct.TimeActivation.barrier(1.85, 2.55, 12.0, 1.0))
    cost.add_terminal_term(place_term)

    retract_term = pin_left.create_task_space_position_cost(
        "left_rubber_hand", np.eye(3) * 90.0, p_left_retract, np.eye(3) * 180.0
    )
    cost.add_stage_term(retract_term, ct.TimeActivation.barrier(1.85, 2.55, 12.0, 1.0))
    cost.add_terminal_term(retract_term)

    q_diag = np.concatenate([np.full(nu, 0.25), np.full(nu, 0.15)])
    q_diag[0] = 0.05
    reg = ct.CostTerm.quadratic(np.diag(q_diag), np.eye(nu) * 4e-3, x_ref=x_rest)
    cost.add_stage_term(reg)
    cost.add_terminal_term(reg)

    # 3. Solve with multi-threaded GNMS
    opts = ct.GnmsMPC.default_options()
    opts.max_iterations = 50
    opts.num_threads = 4
    opts.lm_init = 1e-2
    gnms = ct.GNMS(dyn, cost, HORIZON, DT, opts)
    gnms.set_input_bounds(-pin_left.effort_limits(), pin_left.effort_limits())

    t0 = time.perf_counter()
    res, _ = gnms.solve(x0)
    ms = (time.perf_counter() - t0) * 1e3

    xt = gnms.x_trajectory
    k_h = round(T_HANDOVER / DT)
    pl_h, _ = pin_left.frame_pose(xt[k_h][:nu], l_id)
    pr_h, _ = pin_left.frame_pose(xt[k_h][:nu], r_id)
    gap = np.linalg.norm((pl_h - pr_h) - np.array([0.0, 0.07, 0.0]))
    pr_f, _ = pin_right.frame_pose(xt[-1][:nu], r_id)
    dropoff_err = np.linalg.norm(pr_f - p_dropoff)

    print(
        f"[py 04_dual_arm_handover] converged={res.converged}, iters={res.iterations}, "
        f"time={ms:.1f} ms, handover_gap={gap:.4f} m, dropoff_err={dropoff_err:.4f} m"
    )
    assert res.converged and gap < 0.05 and dropoff_err < 0.05


if __name__ == "__main__":
    main()
