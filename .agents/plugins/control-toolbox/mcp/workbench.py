"""Robotics, estimation, live MPC session, and codegen helpers for Control Toolbox MCP."""

from __future__ import annotations

import ast
import math
import operator
import threading
import time
import uuid
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

# Visual link geometry & operational frames for ct_models visualization.
ROBOT_SPECS: dict[str, dict[str, Any]] = {
    "panda": {
        "display": "Franka Emika Panda (7-DOF)",
        "kind": "pinocchio",
        "ee_frame": "ee_frame",
        "frames": [
            "link0", "link1", "link2", "link3", "link4",
            "link5", "link6", "link7", "ee_frame",
        ],
        "segments": [
            [0, 1, 0.062, "base"],
            [2, 3, 0.052, "arm"],
            [3, 4, 0.048, "elbow"],
            [4, 5, 0.044, "forearm"],
            [6, 7, 0.036, "wrist"],
            [7, 8, 0.028, "flange"],
        ],
        "home_q": [0.0, -0.55, 0.0, -2.15, 0.0, 1.60, 0.785],
        "workspace_center": [0.0, 0.0, 0.333],
        "workspace_r_min": 0.22,
        "workspace_r_max": 0.78,
        "z_min": 0.12,
        "z_max": 1.05,
        "cam": {"yaw": 0.72, "pitch": 0.42, "dist": 1.85, "lookAt": [0.16, 0.0, 0.44]},
        "joint_damping": 0.35,
        "default_weights": {
            "w_pos": 1600.0, "w_ori": 0.0, "w_q": 0.01,
            "w_dq": 0.06, "w_tau": 4e-4, "qf_scale": 2.5,
        },
    },
    "humanoid_dual_arm": {
        "display": "Unitree G1 Upper Body (15-DOF)",
        "kind": "pinocchio",
        "ee_frame": "right_rubber_hand",
        "frames": [
            "pelvis", "torso_link",
            "left_shoulder_pitch_link", "left_elbow_link", "left_wrist_yaw_link", "left_rubber_hand",
            "right_shoulder_pitch_link", "right_elbow_link", "right_wrist_yaw_link", "right_rubber_hand",
        ],
        "segments": [
            [0, 1, 0.070, "base"],
            [1, 2, 0.045, "arm"],
            [2, 3, 0.036, "arm"],
            [3, 4, 0.028, "forearm"],
            [4, 5, 0.022, "flange"],
            [1, 6, 0.045, "arm"],
            [6, 7, 0.036, "arm"],
            [7, 8, 0.028, "forearm"],
            [8, 9, 0.022, "flange"],
        ],
        "home_q": [
            0.0,
            0.25, 0.22, 0.0, 0.75, 0.0, 0.0, 0.0,
            0.25, -0.22, 0.0, 0.75, 0.0, 0.0, 0.0,
        ],
        "workspace_center": [0.12, -0.18, 0.18],
        "workspace_r_min": 0.10,
        "workspace_r_max": 0.65,
        "z_min": -0.25,
        "z_max": 0.75,
        "cam": {"yaw": 0.55, "pitch": 0.35, "dist": 1.35, "lookAt": [0.10, 0.0, 0.12]},
        "joint_damping": 0.25,
        "default_weights": {
            "w_pos": 1400.0, "w_ori": 0.0, "w_q": 0.08,
            "w_dq": 0.08, "w_tau": 1e-3, "qf_scale": 2.5,
        },
    },
    "anymal_c": {
        "display": "ANYmal C Quadruped (12-DOF Floating Base)",
        "kind": "pinocchio_info",
        "ee_frame": "LF_FOOT",
        "frames": ["base", "LF_FOOT", "RF_FOOT", "LH_FOOT", "RH_FOOT"],
    },
    "double_pendulum": {
        "display": "Double Pendulum (2-DOF Underactuated/Boxed)",
        "kind": "planar_2link",
        "l1": 0.45,
        "l2": 0.45,
        "u_limit": [5.0, 2.5],
        "default_weights": {
            "w_pos": 25.0, "w_ori": 0.0, "w_q": 18.0,
            "w_dq": 1.5, "w_tau": 0.05, "qf_scale": 3.0,
        },
    },
    "pendulum": {
        "display": "Simple Pendulum (1-DOF Swing-Up)",
        "kind": "planar_1link",
        "l1": 0.65,
        "u_limit": [8.0],
        "default_weights": {
            "w_pos": 20.0, "w_ori": 0.0, "w_q": 15.0,
            "w_dq": 1.5, "w_tau": 0.05, "qf_scale": 2.5,
        },
    },
    "point_mass": {
        "display": "2D Damped Point Mass (Planar Force Control)",
        "kind": "planar_point",
        "u_limit": [12.0, 12.0],
        "default_weights": {
            "w_pos": 25.0, "w_ori": 0.0, "w_q": 25.0,
            "w_dq": 2.0, "w_tau": 0.25, "qf_scale": 2.5,
        },
    },
    "quadrotor": {
        "display": "12-State Quadrotor (Hover & Waypoint)",
        "kind": "standalone",
        "nx": 12,
        "nu": 4,
    },
    "quadrotor_with_load": {
        "display": "16-State Quadrotor + Cable-Suspended Load",
        "kind": "standalone",
        "nx": 16,
        "nu": 4,
    },
}

WEIGHT_PRESETS: dict[str, dict[str, float]] = {
    "balanced": {"w_pos": 1600.0, "w_ori": 0.0, "w_q": 0.01, "w_dq": 0.06, "w_tau": 4e-4, "qf_scale": 2.5},
    "precision": {"w_pos": 3200.0, "w_ori": 10.0, "w_q": 0.0, "w_dq": 0.03, "w_tau": 1.5e-4, "qf_scale": 3.0},
    "eco": {"w_pos": 600.0, "w_ori": 0.0, "w_q": 0.02, "w_dq": 0.18, "w_tau": 6e-3, "qf_scale": 2.0},
    "compliant": {"w_pos": 250.0, "w_ori": 0.0, "w_q": 0.04, "w_dq": 0.30, "w_tau": 3e-3, "qf_scale": 1.5},
}

_MODEL_META_CACHE: dict[str, dict[str, Any]] = {}
_PIN_CACHE: dict[str, Any] = {}
_SESSIONS: dict[str, Any] = {}
_SESSION_LOCK = threading.Lock()
_MAX_SESSIONS = 12


def _urdf_path_for(name: str, ct_mod: Any, assets_dir: Path | None) -> Path | None:
    if assets_dir:
        cand = assets_dir / name / f"{name}.urdf"
        if cand.is_file():
            return cand
    if ct_mod is not None and hasattr(ct_mod, "models"):
        try:
            cand = Path(ct_mod.models.urdf_path(name))
            if cand.is_file():
                return cand
        except Exception:
            pass
    return None


def get_kinematics_metadata(name: str, ct_mod: Any, np_mod: Any, assets_dir: Path | None) -> dict[str, Any] | None:
    """Return Pinocchio or analytic state/joint/frame metadata for ct_models entries."""
    if name in _MODEL_META_CACHE:
        return _MODEL_META_CACHE[name]

    spec = ROBOT_SPECS.get(name, {})
    if spec.get("kind") == "standalone":
        meta = {
            "nx": spec["nx"],
            "nu": spec["nu"],
            "floating_base": True,
            "operational_frames": [],
        }
        _MODEL_META_CACHE[name] = meta
        return meta

    if ct_mod is None or np_mod is None or not getattr(ct_mod, "HAS_PINOCCHIO", False):
        if name == "pendulum":
            return {"nx": 2, "nq": 1, "nv": 1, "nu": 1, "floating_base": False, "operational_frames": ["tip"]}
        if name == "double_pendulum":
            return {"nx": 4, "nq": 2, "nv": 2, "nu": 2, "floating_base": False, "operational_frames": ["link3"]}
        return None

    urdf = _urdf_path_for(name, ct_mod, assets_dir)
    if not urdf:
        return None

    floating = name == "anymal_c"
    try:
        cache_key = f"{name}:{floating}"
        pin = _PIN_CACHE.get(cache_key)
        if pin is None:
            pin = ct_mod.PinocchioDynamics.from_urdf(str(urdf), floating)
            _PIN_CACHE[cache_key] = pin
        meta = {
            "nx": int(pin.nx),
            "nq": int(pin.nq),
            "nv": int(pin.nv),
            "nu": int(pin.nu),
            "floating_base": bool(pin.is_floating_base),
            "total_mass_kg": round(float(pin.total_mass), 4),
            "joint_names": list(pin.joint_names),
            "effort_limits": [round(float(v), 4) for v in np_mod.asarray(pin.effort_limits(), dtype=float)],
            "q_lb": [round(float(v), 4) for v in np_mod.asarray(pin.lower_position_limits(), dtype=float)],
            "q_ub": [round(float(v), 4) for v in np_mod.asarray(pin.upper_position_limits(), dtype=float)],
            "v_lim": [round(float(v), 4) for v in np_mod.asarray(pin.velocity_limits(), dtype=float)],
            "operational_frames": list(spec.get("frames", [])),
        }
        _MODEL_META_CACHE[name] = meta
        return meta
    except Exception:
        return None


def _double_pendulum_ode_body() -> str:
    return """
      auto m1 = 1.0, m2 = 1.0, l1 = 0.5, l2 = 0.5, lc1 = 0.25, lc2 = 0.25;
      auto I1 = 0.025, I2 = 0.025, g = 9.81, damp = 0.08;
      auto q1 = x[0], q2 = x[1], dq1 = x[2], dq2 = x[3];
      auto c2 = cos(q2), s2 = sin(q2);
      auto M11 = I1 + I2 + m1 * lc1 * lc1 + m2 * (l1 * l1 + lc2 * lc2 + 2.0 * l1 * lc2 * c2);
      auto M12 = I2 + m2 * (lc2 * lc2 + l1 * lc2 * c2);
      auto M22 = I2 + m2 * lc2 * lc2;
      auto h = -m2 * l1 * lc2 * s2;
      auto C1 = h * dq2 * (2.0 * dq1 + dq2);
      auto C2 = -h * dq1 * dq1;
      auto G1 = (m1 * lc1 + m2 * l1) * g * sin(q1) + m2 * lc2 * g * sin(q1 + q2);
      auto G2 = m2 * lc2 * g * sin(q1 + q2);
      auto det = M11 * M22 - M12 * M12;
      auto rhs1 = u[0] - damp * dq1 - C1 - G1;
      auto rhs2 = u[1] - damp * dq2 - C2 - G2;
      dx[0] = dq1;
      dx[1] = dq2;
      dx[2] = (M22 * rhs1 - M12 * rhs2) / det;
      dx[3] = (-M12 * rhs1 + M11 * rhs2) / det;
    """


def _point_mass_ode_body(damping: float = 0.35) -> str:
    return f"""
      dx[0] = x[2];
      dx[1] = x[3];
      dx[2] = -{damping} * x[2] + u[0];
      dx[3] = -{damping} * x[3] + u[1];
    """


@dataclass
class _Weights:
    w_pos: float = 1600.0
    w_ori: float = 0.0
    w_q: float = 0.01
    w_dq: float = 0.06
    w_tau: float = 4e-4
    qf_scale: float = 2.5

    def clamped(self) -> "_Weights":
        return _Weights(
            w_pos=max(1.0, min(5000.0, float(self.w_pos))),
            w_ori=max(0.0, min(300.0, float(self.w_ori))),
            w_q=max(0.0, min(200.0, float(self.w_q))),
            w_dq=max(0.001, min(20.0, float(self.w_dq))),
            w_tau=max(1e-5, min(5.0, float(self.w_tau))),
            qf_scale=max(1.0, min(8.0, float(self.qf_scale))),
        )


class InteractiveRobotSession:
    """Stateful closed-loop MPC simulation session for the MCP App Workbench."""

    def __init__(
        self,
        ct_mod: Any,
        np_mod: Any,
        assets_dir: Path | None,
        *,
        robot: str = "panda",
        solver: str = "ilqr",
        horizon: int = 20,
        dt: float = 0.02,
        weights: dict[str, Any] | None = None,
        use_gravity_comp: bool = True,
        target: list[float] | None = None,
    ) -> None:
        self.ct = ct_mod
        self.np = np_mod
        self.robot = robot
        self.solver_kind = solver if solver in ("ilqr", "gnms") else "ilqr"
        self.horizon = max(5, min(80, int(horizon)))
        self.dt = max(0.005, min(0.08, float(dt)))
        self.use_gravity_comp = bool(use_gravity_comp)
        self._lock = threading.Lock()

        spec = ROBOT_SPECS.get(robot)
        if not spec or spec.get("kind") not in ("pinocchio", "planar_2link", "planar_1link", "planar_point"):
            raise ValueError(f"Interactive MPC Lab supports: panda, humanoid_dual_arm, double_pendulum, pendulum, point_mass (got '{robot}').")

        defaults = dict(spec.get("default_weights", WEIGHT_PRESETS["balanced"]))
        if weights:
            for k in defaults:
                if k in weights and weights[k] is not None:
                    defaults[k] = float(weights[k])
        self.weights = _Weights(**defaults).clamped()

        self.kind = spec["kind"]
        self.spec = spec
        self.pin = None
        self.frame_ids: list[int] = []
        self.ee_id = -1

        if self.kind == "pinocchio":
            if not getattr(ct_mod, "HAS_PINOCCHIO", False):
                raise RuntimeError(f"Robot '{robot}' requires Pinocchio (HAS_PINOCCHIO=True).")
            urdf = _urdf_path_for(robot, ct_mod, assets_dir)
            if not urdf:
                raise FileNotFoundError(f"URDF for '{robot}' not found.")
            self.pin = ct_mod.PinocchioDynamics.from_urdf(str(urdf), False)
            self.pin.joint_damping = float(spec.get("joint_damping", 0.3))
            self.nx = int(self.pin.nx)
            self.nu = int(self.pin.nu)
            self.dyn = self.pin.as_discrete_dynamics(self.dt, substeps=1, use_semi_implicit=True)
            self.frame_ids = [self.pin.frame_id(fn) for fn in spec["frames"]]
            self.ee_id = self.frame_ids[-1]
            self.effort_limits = np_mod.asarray(self.pin.effort_limits(), dtype=float)
            self.q_lb = np_mod.asarray(self.pin.lower_position_limits(), dtype=float)
            self.q_ub = np_mod.asarray(self.pin.upper_position_limits(), dtype=float)
            self.v_lim = np_mod.asarray(self.pin.velocity_limits(), dtype=float)
            self.x_lb = np_mod.concatenate([self.q_lb, -self.v_lim])
            self.x_ub = np_mod.concatenate([self.q_ub, self.v_lim])
            self.q_home = np_mod.asarray(spec["home_q"], dtype=float)
            self.x_nom = np_mod.zeros(self.nx, dtype=float)
            self.x_nom[: self.nu] = self.q_home
            p0, R0 = self.pin.frame_pose(self.q_home, self.ee_id)
            self.p_home = np_mod.asarray(p0, dtype=float).copy()
            self.R_home = np_mod.asarray(R0, dtype=float).copy()
            self._grav_ref = np_mod.asarray(self.pin.gravity_torque(self.q_home), dtype=float)
            self.link_names = list(spec["frames"])
            self.link_segments = [list(s) for s in spec["segments"]]
        elif self.kind == "planar_2link":
            self.nx, self.nu = 4, 2
            rk4 = ct_mod.compile_ode(nx=4, nu=2, body=_double_pendulum_ode_body(), auto_jacobian=True, integrator="rk4")
            self.dyn = rk4.as_discrete_dynamics(self.dt, substeps=2)
            self.effort_limits = np_mod.asarray(spec["u_limit"], dtype=float)
            self.x_lb = np_mod.array([-2.0 * math.pi, -2.0 * math.pi, -15.0, -15.0])
            self.x_ub = -self.x_lb
            self.q_home = np_mod.array([math.pi, 0.0])  # goal upright; start hanging down
            self.x_nom = np_mod.array([0.1, -0.05, 0.0, 0.0])
            self.p_home = np_mod.array([0.0, 0.0, 0.5 + 0.45 * 2.0])
            self.R_home = np_mod.eye(3)
            self._grav_ref = np_mod.zeros(2)
            self.link_names = ["base", "elbow", "tip"]
            self.link_segments = [[0, 1, 0.035, "arm"], [1, 2, 0.028, "flange"]]
        elif self.kind == "planar_1link":
            self.nx, self.nu = 2, 1
            rk4 = ct_mod.compile_ode(
                nx=2, nu=1,
                body="dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) - 0.12 * x[1] + u[0];",
                auto_jacobian=True, integrator="rk4",
            )
            self.dyn = rk4.as_discrete_dynamics(self.dt, substeps=2)
            self.effort_limits = np_mod.asarray(spec["u_limit"], dtype=float)
            self.x_lb = np_mod.array([-2.0 * math.pi, -20.0])
            self.x_ub = -self.x_lb
            self.q_home = np_mod.array([0.0])
            self.x_nom = np_mod.array([math.pi - 0.15, 0.0])
            self.p_home = np_mod.array([0.0, 0.0, 0.70 + spec["l1"]])
            self.R_home = np_mod.eye(3)
            self._grav_ref = np_mod.zeros(1)
            self.link_names = ["pivot", "bob"]
            self.link_segments = [[0, 1, 0.032, "arm"]]
        else:  # planar_point
            self.nx, self.nu = 4, 2
            rk4 = ct_mod.compile_ode(nx=4, nu=2, body=_point_mass_ode_body(), auto_jacobian=True, integrator="rk4")
            self.dyn = rk4.as_discrete_dynamics(self.dt, substeps=2)
            self.effort_limits = np_mod.asarray(spec["u_limit"], dtype=float)
            self.x_lb = np_mod.array([-2.0, -2.0, -8.0, -8.0])
            self.x_ub = -self.x_lb
            self.q_home = np_mod.zeros(2)
            self.x_nom = np_mod.zeros(4)
            self.p_home = np_mod.array([0.0, 0.0, 0.35])
            self.R_home = np_mod.eye(3)
            self._grav_ref = np_mod.zeros(2)
            self.link_names = ["origin", "mass"]
            self.link_segments = [[0, 1, 0.015, "base"]]

        self.t = 0.0
        self.state = self.x_nom.copy()
        self.target = self._clamp_target(np_mod.asarray(target, dtype=float) if target is not None else self.p_home.copy())
        self.target_vel = np_mod.zeros(3, dtype=float)
        self._last_raw_target = self.target.copy()
        self.last_tau = np_mod.zeros(self.nu, dtype=float)
        self.last_solve_ms = 0.0
        self.last_iters = 0
        self.last_converged = True
        self.last_cost = 0.0
        self.last_violation = 0.0
        self._mpc: Any = None
        self._cost: Any = None
        self._rebuild_mpc(warm_start=False)

    def _clamp_target(self, t_vec: Any) -> Any:
        np = self.np
        if self.kind == "pinocchio":
            x, y, z = float(t_vec[0]), float(t_vec[1]), float(t_vec[2])
            z = float(np.clip(z, self.spec["z_min"], self.spec["z_max"]))
            cx, cy, cz = self.spec["workspace_center"]
            dx, dy, dz = x - cx, y - cy, z - cz
            r = math.sqrt(dx * dx + dy * dy + dz * dz)
            r_max = self.spec["workspace_r_max"]
            r_min = self.spec["workspace_r_min"]
            if r > r_max:
                s = r_max / r
                dx, dy, dz = dx * s, dy * s, dz * s
            elif r < r_min:
                if r < 1e-6:
                    dx, dy, dz = r_min, 0.0, 0.0
                else:
                    s = r_min / r
                    dx, dy, dz = dx * s, dy * s, dz * s
            z = float(np.clip(cz + dz, self.spec["z_min"], self.spec["z_max"]))
            return np.array([cx + dx, cy + dy, z], dtype=float)
        if self.kind == "planar_2link":
            # Target angle goal projected into XZ plane for visualization.
            return np.array([
                float(np.clip(t_vec[0], -0.9, 0.9)),
                0.0,
                float(np.clip(t_vec[2], 0.05, 1.45)),
            ], dtype=float)
        if self.kind == "planar_1link":
            return np.array([float(np.clip(t_vec[0], -0.7, 0.7)), 0.0, float(np.clip(t_vec[2], 0.05, 1.45))], dtype=float)
        return np.array([
            float(np.clip(t_vec[0], -1.2, 1.2)),
            float(np.clip(t_vec[1], -1.2, 1.2)),
            0.35,
        ], dtype=float)

    def _preview_target(self, t_query: float) -> Any:
        dt_ahead = max(0.0, min(0.14, float(t_query - self.t), self.horizon * self.dt))
        if float(self.np.linalg.norm(self.target_vel)) < 1e-4 or dt_ahead <= 0.0:
            return self.target.copy()
        return self._clamp_target(self.target + self.target_vel * dt_ahead)

    def _planar_target_state(self) -> Any:
        np = self.np
        if self.kind == "planar_point":
            return np.array([self.target[0], self.target[1], 0.0, 0.0], dtype=float)
        if self.kind == "planar_1link":
            # Vertical pivot at (0, 0, 0.70): target angle from +Z axis
            dx = float(self.target[0])
            dz = float(self.target[2]) - 0.70
            theta = math.atan2(dx, dz)
            return np.array([theta, 0.0], dtype=float)
        # planar_2link: 2-link analytical IK in XZ around base (0, 0, 0.50)
        l1, l2 = float(self.spec["l1"]), float(self.spec["l2"])
        dx = float(self.target[0])
        dz = float(self.target[2]) - 0.50
        d = min(l1 + l2 - 0.02, max(0.05, math.hypot(dx, dz)))
        cos_q2 = max(-1.0, min(1.0, (d * d - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)))
        q2 = math.acos(cos_q2)
        q1 = math.atan2(dx, dz) - math.atan2(l2 * math.sin(q2), l1 + l2 * cos_q2)
        return np.array([q1, q2, 0.0, 0.0], dtype=float)

    def _rebuild_mpc(self, warm_start: bool = True) -> None:
        ct, np = self.ct, self.np
        x_warm = None
        u_warm = None
        if warm_start and self._mpc is not None:
            try:
                x_warm = [
                    np.clip(np.asarray(x, dtype=float), self.x_lb, self.x_ub).copy()
                    for x in self._mpc.solver.x_trajectory
                ]
                u_warm = [
                    np.clip(np.asarray(u, dtype=float), -self.effort_limits, self.effort_limits).copy()
                    for u in self._mpc.solver.u_trajectory
                ]
            except Exception:
                x_warm = None
                u_warm = None

        w = self.weights.clamped()
        self.weights = w
        cost = ct.CostModel.composite(self.nx, self.nu)

        if self.kind == "pinocchio":
            assert self.pin is not None
            Qp = np.eye(3, dtype=float) * w.w_pos
            Qp_f = Qp * w.qf_scale
            if w.w_ori > 0.0:
                Qr = np.eye(3, dtype=float) * w.w_ori
                ts = self.pin.create_task_space_pose_time_varying_cost(
                    self.spec["ee_frame"], Qp, Qr,
                    lambda tq: (self._preview_target(tq), self.R_home),
                    Qp_f, Qr * w.qf_scale,
                )
            else:
                ts = self.pin.create_task_space_position_time_varying_cost(
                    self.spec["ee_frame"], Qp, lambda tq: self._preview_target(tq), Qp_f
                )
            cost.add_stage_term(ts)
            cost.add_terminal_term(ts)

            Q_reg = np.diag(np.concatenate([np.full(self.nu, w.w_q), np.full(self.nu, w.w_dq)]))
            R_reg = np.eye(self.nu, dtype=float) * w.w_tau
            if self.use_gravity_comp and hasattr(self.pin, "create_gravity_comp_cost"):
                st_reg = ct.CostTerm.quadratic(Q_reg, np.zeros((self.nu, self.nu)), x_ref=self.x_nom, Qf=Q_reg * w.qf_scale)
                cost.add_stage_term(st_reg)
                cost.add_terminal_term(st_reg)
                cost.add_stage_term(self.pin.create_gravity_comp_cost(R_reg, include_jacobian=True))
            else:
                u_ref = self._grav_ref if self.use_gravity_comp else np.zeros(self.nu)
                reg = ct.CostTerm.quadratic(Q_reg, R_reg, x_ref=self.x_nom, u_ref=u_ref, Qf=Q_reg * w.qf_scale)
                cost.add_stage_term(reg)
                cost.add_terminal_term(reg)
        else:
            nq = self.nu
            Q_diag = np.concatenate([np.full(nq, w.w_q), np.full(self.nx - nq, w.w_dq)])
            Q = np.diag(Q_diag)
            R = np.eye(self.nu, dtype=float) * w.w_tau
            Qf = Q * w.qf_scale
            term = ct.CostTerm.quadratic_time_varying(
                Q, R, lambda _tq: (self._planar_target_state(), np.zeros(self.nu)), Qf=Qf
            )
            cost.add_stage_term(term)
            cost.add_terminal_term(term)

        if self.solver_kind == "gnms":
            opts = ct.GNMSOptions.mpc()
            opts.max_iterations = 4
            opts.num_threads = 1
            mpc = ct.GnmsMPC(self.dyn, cost, self.horizon, self.dt, opts)
        else:
            opts = ct.MPC.default_options()
            opts.max_iterations = 4
            mpc = ct.MPC(self.dyn, cost, self.horizon, self.dt, opts)

        mpc.set_input_bounds(-self.effort_limits, self.effort_limits)
        mpc.set_state_bounds(self.x_lb, self.x_ub)

        if self.solver_kind == "gnms":
            # Always seed GnmsMPC shooting states around current state (avoid GnmsMPC.reset() rollout from x=0).
            x_guess = (
                x_warm
                if x_warm is not None and len(x_warm) == self.horizon + 1
                else [np.clip(self.state.copy(), self.x_lb, self.x_ub) for _ in range(self.horizon + 1)]
            )
            u_base = np.clip(self._grav_ref.copy(), -self.effort_limits, self.effort_limits)
            u_guess = (
                u_warm
                if u_warm is not None and len(u_warm) == self.horizon
                else [u_base.copy() for _ in range(self.horizon)]
            )
            mpc.reset_shooting_guess(x_guess, u_guess)
        elif u_warm is not None and len(u_warm) == self.horizon:
            if hasattr(mpc.solver, "set_initial_guess"):
                mpc.solver.set_initial_guess(u_warm)
            elif hasattr(mpc, "reset_trajectory"):
                mpc.reset_trajectory(u_warm)
            else:
                mpc.reset(self._grav_ref.copy())
        else:
            mpc.reset(self._grav_ref.copy())

        self._cost = cost
        self._mpc = mpc

    def _link_positions_for(self, q_vec: Any) -> tuple[list[list[float]], list[list[float]]]:
        if self.kind == "pinocchio":
            assert self.pin is not None
            pts: list[list[float]] = []
            rot: list[list[float]] = []
            for idx, fid in enumerate(self.frame_ids):
                p, R = self.pin.frame_pose(q_vec, fid)
                pts.append([float(p[0]), float(p[1]), float(p[2])])
                if idx == len(self.frame_ids) - 1:
                    rot = [[float(v) for v in row] for row in R]
            return pts, rot
        if self.kind == "planar_2link":
            l1, l2 = float(self.spec["l1"]), float(self.spec["l2"])
            q1, q2 = float(q_vec[0]), float(q_vec[1])
            p0 = [0.0, 0.0, 0.50]
            p1 = [l1 * math.sin(q1), 0.0, 0.50 + l1 * math.cos(q1)]
            p2 = [p1[0] + l2 * math.sin(q1 + q2), 0.0, p1[2] + l2 * math.cos(q1 + q2)]
            return [p0, p1, p2], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        if self.kind == "planar_1link":
            l1 = float(self.spec["l1"])
            th = float(q_vec[0])
            p0 = [0.0, 0.0, 0.70]
            p1 = [l1 * math.sin(th), 0.0, 0.70 + l1 * math.cos(th)]
            return [p0, p1], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        px, py = float(q_vec[0]), float(q_vec[1])
        return [[0.0, 0.0, 0.35], [px, py, 0.35]], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]

    def step(
        self,
        *,
        steps: int = 1,
        target: list[float] | None = None,
        weights: dict[str, Any] | None = None,
        preset: str | None = None,
        solver: str | None = None,
        use_gravity_comp: bool | None = None,
        reset: bool = False,
    ) -> dict[str, Any]:
        with self._lock:
            np = self.np
            if reset:
                self.t = 0.0
                self.state = self.x_nom.copy()
                self.target = self.p_home.copy()
                self.target_vel = np.zeros(3, dtype=float)
                self._last_raw_target = self.target.copy()
                self.last_tau = np.zeros(self.nu, dtype=float)
                self._rebuild_mpc(warm_start=False)

            need_rebuild = False
            if preset and preset in WEIGHT_PRESETS:
                self.weights = _Weights(**WEIGHT_PRESETS[preset]).clamped()
                need_rebuild = True
            if weights:
                cur = asdict(self.weights)
                for k in cur:
                    if k in weights and weights[k] is not None:
                        val = float(weights[k])
                        if abs(val - cur[k]) > 1e-12:
                            cur[k] = val
                            need_rebuild = True
                if need_rebuild:
                    self.weights = _Weights(**cur).clamped()
            if solver and solver in ("ilqr", "gnms") and solver != self.solver_kind:
                self.solver_kind = solver
                need_rebuild = True
            if use_gravity_comp is not None and bool(use_gravity_comp) != self.use_gravity_comp:
                self.use_gravity_comp = bool(use_gravity_comp)
                need_rebuild = True
            if need_rebuild:
                self._rebuild_mpc(warm_start=True)

            if target is not None:
                new_t = self._clamp_target(np.asarray(target, dtype=float))
                raw_v = np.clip((new_t - self._last_raw_target) / self.dt, -1.2, 1.2)
                self.target_vel = 0.45 * self.target_vel + 0.55 * raw_v
                self._last_raw_target = new_t.copy()
                self.target = new_t
            else:
                self.target_vel *= 0.8

            n_steps = max(1, min(6, int(steps)))
            for _ in range(n_steps):
                t0 = time.perf_counter()
                u_cmd, res = self._mpc.step(self.t, self.state)
                self.last_solve_ms = (time.perf_counter() - t0) * 1e3
                u_cmd = np.clip(np.asarray(u_cmd, dtype=float).reshape(self.nu), -self.effort_limits, self.effort_limits)
                self.state = np.asarray(self.dyn.evaluate(self.t, self.state, u_cmd), dtype=float)
                self.t += self.dt
                self.last_tau = u_cmd
                self.last_iters = int(res.iterations)
                self.last_converged = bool(res.converged)
                self.last_cost = float(res.final_cost)
                self.last_violation = float(res.max_constraint_violation)

            return self.snapshot()

    def snapshot(self) -> dict[str, Any]:
        q = self.state[: self.nu] if self.kind != "planar_point" else self.state[:2]
        dq = self.state[self.nu :] if self.kind != "planar_point" else self.state[2:]
        links, ee_rot = self._link_positions_for(q)
        ee_pos = links[-1]
        ee_err_m = float(math.sqrt(sum((a - b) ** 2 for a, b in zip(ee_pos, self.target))))

        predicted_ee: list[list[float]] = []
        try:
            x_traj = self.np.asarray(self._mpc.solver.x_trajectory, dtype=float)
            nq = self.nu if self.kind != "planar_point" else 2
            for k in range(0, x_traj.shape[0], 2):
                lp, _ = self._link_positions_for(x_traj[k, :nq])
                predicted_ee.append(lp[-1])
        except Exception:
            predicted_ee = []

        return {
            "kind": "sim_frame",
            "robot": self.robot,
            "display": self.spec.get("display", self.robot),
            "solver": self.solver_kind,
            "horizon": self.horizon,
            "dt": self.dt,
            "t": round(float(self.t), 4),
            "nx": self.nx,
            "nu": self.nu,
            "q": [float(v) for v in q],
            "dq": [float(v) for v in dq],
            "tau": [float(v) for v in self.last_tau],
            "effort_limits": [float(v) for v in self.effort_limits],
            "target": [float(v) for v in self.target],
            "p_home": [float(v) for v in self.p_home],
            "ee_pos": ee_pos,
            "ee_rot": ee_rot,
            "ee_err_m": ee_err_m,
            "link_names": self.link_names,
            "link_segments": self.link_segments,
            "link_positions": links,
            "predicted_ee": predicted_ee,
            "cam": self.spec.get("cam"),
            "workspace_r_max": self.spec.get("workspace_r_max"),
            "solve_ms": round(self.last_solve_ms, 3),
            "iterations": self.last_iters,
            "converged": self.last_converged,
            "final_cost": round(self.last_cost, 4),
            "max_constraint_violation": round(self.last_violation, 6),
            "weights": asdict(self.weights),
            "use_gravity_comp": self.use_gravity_comp,
        }


def tool_app_sim_init(args: dict[str, Any], ct_mod: Any, np_mod: Any, assets_dir: Path | None) -> dict[str, Any]:
    """Create or reset a live closed-loop MPC simulation session for the UI workbench."""
    if ct_mod is None or np_mod is None:
        raise RuntimeError("Python ct module (+ numpy) is required for interactive MPC Lab.")
    robot = str(args.get("robot", "panda")).lower()
    solver = str(args.get("solver", "ilqr")).lower()
    horizon = int(args.get("horizon", 20))
    dt = float(args.get("dt", 0.02))
    weights = args.get("weights")
    use_grav = bool(args.get("use_gravity_comp", True))
    target = args.get("target")

    sess = InteractiveRobotSession(
        ct_mod, np_mod, assets_dir,
        robot=robot, solver=solver, horizon=horizon, dt=dt,
        weights=weights, use_gravity_comp=use_grav, target=target,
    )
    sid = uuid.uuid4().hex[:12]
    with _SESSION_LOCK:
        if len(_SESSIONS) >= _MAX_SESSIONS:
            oldest = next(iter(_SESSIONS))
            _SESSIONS.pop(oldest, None)
        _SESSIONS[sid] = sess
    snap = sess.snapshot()
    snap["session_id"] = sid
    return snap


def tool_app_sim_step(args: dict[str, Any]) -> dict[str, Any]:
    """Advance an active interactive MPC Lab session by 1..6 ticks."""
    sid = str(args.get("session_id", ""))
    with _SESSION_LOCK:
        sess = _SESSIONS.get(sid)
    if sess is None:
        raise KeyError(f"Unknown or expired simulation session '{sid}'. Re-initialize the lab.")
    snap = sess.step(
        steps=int(args.get("steps", 1)),
        target=args.get("target"),
        weights=args.get("weights"),
        preset=args.get("preset"),
        solver=args.get("solver"),
        use_gravity_comp=args.get("use_gravity_comp"),
        reset=bool(args.get("reset", False)),
    )
    snap["session_id"] = sid
    return snap


def tool_solve_robot(args: dict[str, Any], ct_mod: Any, np_mod: Any, assets_dir: Path | None) -> dict[str, Any]:
    """Run an OCP / closed-loop MPC rollout on a ct_models robot with 3D/2D FK frames."""
    if ct_mod is None or np_mod is None:
        raise RuntimeError("Python ct module (+ numpy) is required for ct_solve_robot.")

    robot = str(args.get("robot", "panda")).lower()
    solver = str(args.get("solver", "ilqr_mpc" if robot in ("panda", "humanoid_dual_arm") else "gnms_mpc")).lower()
    if solver not in ("gnms", "ilqr", "gnms_mpc", "ilqr_mpc"):
        raise ValueError("solver must be one of: gnms, ilqr, gnms_mpc, ilqr_mpc")

    is_mpc = solver.endswith("_mpc")
    base_solver = "gnms" if solver.startswith("gnms") else "ilqr"
    horizon = int(args.get("horizon", 20))
    dt = float(args.get("dt", 0.02))
    sim_steps = int(args.get("sim_steps", 40 if is_mpc else 0))

    sess = InteractiveRobotSession(
        ct_mod, np_mod, assets_dir,
        robot=robot,
        solver=base_solver,
        horizon=horizon,
        dt=dt,
        weights=args.get("weights"),
        use_gravity_comp=bool(args.get("use_gravity_comp", True)),
        target=args.get("target"),
    )

    t0 = time.perf_counter()
    x_traj: list[list[float]] = []
    u_traj: list[list[float]] = []
    frames_over_time: list[list[list[float]]] = []
    ee_traj: list[list[float]] = []
    iters_last = 0
    conv_last = True
    cost_last = 0.0
    viol_last = 0.0
    defect_last = 0.0

    if is_mpc:
        x_traj.append([float(v) for v in sess.state])
        init_snap = sess.snapshot()
        frames_over_time.append(init_snap["link_positions"])
        ee_traj.append(init_snap["ee_pos"])
        for _ in range(max(1, min(300, sim_steps))):
            sn = sess.step(steps=1)
            x_traj.append([float(v) for v in sess.state])
            u_traj.append(sn["tau"])
            frames_over_time.append(sn["link_positions"])
            ee_traj.append(sn["ee_pos"])
            iters_last = sn["iterations"]
            conv_last = sn["converged"]
            cost_last = sn["final_cost"]
            viol_last = sn["max_constraint_violation"]
    else:
        # Single finite-horizon OCP solve directly via GNMS or ILQR
        sol = sess._mpc.solver
        res, _pol = sol.solve(sess.state)
        x_raw = [np_mod.asarray(v, dtype=float) for v in sol.x_trajectory]
        u_raw = [np_mod.asarray(v, dtype=float) for v in sol.u_trajectory]
        x_traj = [v.tolist() for v in x_raw]
        u_traj = [v.tolist() for v in u_raw]
        nq = sess.nu if sess.kind != "planar_point" else 2
        for xv in x_raw:
            lp, _ = sess._link_positions_for(xv[:nq])
            frames_over_time.append(lp)
            ee_traj.append(lp[-1])
        iters_last = int(res.iterations)
        conv_last = bool(res.converged)
        cost_last = float(res.final_cost)
        viol_last = float(res.max_constraint_violation)
        defect_last = float(getattr(res, "final_defect_l1", 0.0))

    solve_ms = (time.perf_counter() - t0) * 1e3
    u_lim = [float(v) for v in sess.effort_limits]
    return {
        "kind": "robot",
        "robot": robot,
        "display": sess.spec.get("display", robot),
        "backend": f"ct.{solver}",
        "solver": solver,
        "converged": conv_last,
        "iterations": iters_last,
        "final_cost": cost_last,
        "final_defect_l1": defect_last,
        "max_constraint_violation": viol_last,
        "solve_time_ms": round(solve_ms, 3),
        "horizon": len(u_traj),
        "dt": dt,
        "x_trajectory": x_traj,
        "u_trajectory": u_traj,
        "u_lb": [-v for v in u_lim],
        "u_ub": u_lim,
        "kinematics": {
            "link_names": sess.link_names,
            "link_segments": sess.link_segments,
            "frames_over_time": frames_over_time,
            "ee_trajectory": ee_traj,
            "target": [float(v) for v in sess.target],
            "cam": sess.spec.get("cam"),
            "workspace_r_max": sess.spec.get("workspace_r_max"),
        },
        "solve_args": {
            "robot": robot,
            "solver": solver,
            "horizon": horizon,
            "dt": dt,
            "sim_steps": sim_steps,
            "weights": asdict(sess.weights),
            "use_gravity_comp": sess.use_gravity_comp,
            "target": [float(v) for v in sess.target],
        },
    }


def tool_run_estimation(args: dict[str, Any], ct_mod: Any, np_mod: Any) -> dict[str, Any]:
    """Run an EKF (diff-drive wheel slip) or DOB (Stribeck stiction) estimation experiment."""
    if ct_mod is None or np_mod is None:
        raise RuntimeError("Python ct module (+ numpy) is required for ct_run_estimation.")
    np, ct = np_mod, ct_mod
    preset = str(args.get("preset", "ekf_diff_drive")).lower()
    q_scale = float(args.get("q_scale", 1.0))
    q_d_scale = float(args.get("q_d_scale", 1.0))
    r_scale = float(args.get("r_scale", 1.0))
    forgetting = float(args.get("forgetting_factor", 0.999))

    t0_wall = time.perf_counter()
    rng = np.random.default_rng(7)

    if preset == "ekf_diff_drive":
        dt = float(args.get("dt", 0.02))
        steps = max(40, min(900, int(args.get("steps", 350))))
        r_wheel, b_nom, b_true = 0.10, 0.50, 0.58
        sl_pre, sl_post, t_slip, sr_true = 0.93, 0.78, 0.5 * steps * dt, 0.96
        b1, b2 = (3.5, 2.5), (-2.5, 2.0)
        sig_r = 0.07 * math.sqrt(max(0.05, r_scale))
        sig_h = 0.035 * math.sqrt(max(0.05, r_scale))

        aug_rk4 = ct.compile_ode(
            nx=6, nu=2,
            body=f"""
              auto vL = x[4] * {r_wheel} * u[0];
              auto vR = x[5] * {r_wheel} * u[1];
              auto v = 0.5 * (vL + vR);
              auto w = (vR - vL) / x[3];
              dx[0] = v * cos(x[2]);
              dx[1] = v * sin(x[2]);
              dx[2] = w;
              dx[3] = 0.0;
              dx[4] = 0.0;
              dx[5] = 0.0;
            """,
            auto_jacobian=True,
        )
        aug_dyn = aug_rk4.as_discrete_dynamics(dt, substeps=2)

        def meas_fn(_t: float, x: Any) -> Any:
            return np.array([
                math.hypot(x[0] - b1[0], x[1] - b1[1]),
                math.hypot(x[0] - b2[0], x[1] - b2[1]),
                x[2],
            ])

        Q = np.diag([1e-5, 1e-5, 2e-5, 4e-6 * q_scale, 3e-5 * q_scale, 3e-5 * q_scale])
        R = np.diag([sig_r**2, sig_r**2, sig_h**2])
        x0_est = np.array([0.0, 0.0, 0.0, b_nom, 1.0, 1.0])
        P0 = np.diag([0.02, 0.02, 0.01, 0.04, 0.03, 0.03])
        ekf = ct.ExtendedKalmanFilter(aug_dyn, 3, meas_fn, Q, R, x0_est, P0)

        x_true = np.array([0.0, 0.0, 0.0])
        t_arr, xt_out, xe_out, cov_out, dt_out, de_out = [], [], [], [], [], []
        sq_pos = 0.0
        sq_par = 0.0

        for k in range(steps):
            tk = k * dt
            v_cmd = 0.70 + 0.35 * math.sin(0.45 * tk)
            w_cmd = 1.35 * math.sin(0.85 * tk) + 0.45 * math.cos(1.50 * tk)
            u = np.array([(v_cmd - 0.5 * b_nom * w_cmd) / r_wheel, (v_cmd + 0.5 * b_nom * w_cmd) / r_wheel])

            sl = sl_post if tk >= t_slip else sl_pre
            v_t = 0.5 * (sl * r_wheel * u[0] + sr_true * r_wheel * u[1])
            w_t = (sr_true * r_wheel * u[1] - sl * r_wheel * u[0]) / b_true
            x_true = x_true + dt * np.array([v_t * math.cos(x_true[2]), v_t * math.sin(x_true[2]), w_t])

            y = meas_fn(tk + dt, x_true) + rng.normal(0.0, [sig_r, sig_r, sig_h])
            ekf.predict(tk, u)
            ekf.update(tk + dt, y)
            xh = np.asarray(ekf.state, dtype=float)
            sd = np.sqrt(np.maximum(0.0, np.diag(np.asarray(ekf.covariance, dtype=float))))

            t_arr.append(round(tk, 4))
            xt_out.append([float(x_true[0]), float(x_true[1]), float(x_true[2])])
            xe_out.append([float(xh[0]), float(xh[1]), float(xh[2])])
            cov_out.append([float(sd[0]), float(sd[1]), float(sd[2])])
            dt_out.append([b_true, sl, sr_true])
            de_out.append([float(xh[3]), float(xh[4]), float(xh[5])])
            sq_pos += float((x_true[0] - xh[0]) ** 2 + (x_true[1] - xh[1]) ** 2)
            sq_par += float((b_true - xh[3]) ** 2 + (sl - xh[4]) ** 2)

        return {
            "kind": "estimation",
            "preset": preset,
            "title": "Joint Pose + Wheel-Slip Parameter EKF",
            "t": t_arr,
            "state_labels": ["px (m)", "py (m)", "theta (rad)"],
            "disturbance_labels": ["wheelbase b (m)", "s_L slip", "s_R slip"],
            "x_true": xt_out,
            "x_est": xe_out,
            "cov_std": cov_out,
            "d_true": dt_out,
            "d_est": de_out,
            "rmse_state": round(math.sqrt(sq_pos / steps), 5),
            "rmse_disturbance": round(math.sqrt(sq_par / (2.0 * steps)), 5),
            "solve_time_ms": round((time.perf_counter() - t0_wall) * 1e3, 3),
            "params": {"preset": preset, "steps": steps, "dt": dt, "q_scale": q_scale, "r_scale": r_scale},
        }

    if preset == "dob_stiction":
        dt = float(args.get("dt", 0.01))
        steps = max(50, min(1600, int(args.get("steps", 500))))
        mass, c_nom, f_static, f_coulomb, v_stri = 4.0, 0.8, 5.0, 2.6, 0.07
        slope_bias = np.array([0.60, -0.45])
        sig_pos = 0.0015 * math.sqrt(max(0.05, r_scale))
        sig_vel = 0.015 * math.sqrt(max(0.05, r_scale))

        Ac = np.array([[0, 0, 1, 0], [0, 0, 0, 1], [0, 0, -c_nom / mass, 0], [0, 0, 0, -c_nom / mass]], dtype=float)
        Bc = np.array([[0, 0], [0, 0], [1.0 / mass, 0], [0, 1.0 / mass]], dtype=float)
        disc = ct.exact_discretize(Ac, Bc, dt)
        Ad, Bd = disc.A_d, disc.B_d
        K = np.asarray(ct.dlqr(Ad, Bd, np.diag([140.0, 140.0, 18.0, 18.0]), np.eye(2) * 0.12).K)

        Qx = np.diag([1e-6, 1e-6, 5e-4, 5e-4]) * max(0.05, q_scale)
        Qd = np.eye(2) * (0.45 * max(0.02, q_d_scale))
        Rm = np.diag([sig_pos**2, sig_pos**2, sig_vel**2, sig_vel**2])
        x0 = np.array([0.812, 0.0, 0.0, 1.21], dtype=float)
        P0 = np.eye(6)
        P0[:4, :4] *= 0.01
        P0[4:, 4:] *= 10.0

        dob = ct.DisturbanceObserver()
        dob.configure_linear(
            Ad, Bd, np.eye(4), Qx, Qd, Rm, x0, np.zeros(2), P0,
            mode=ct.DisturbanceMode.InputDisturbance, forgetting_factor=forgetting,
        )

        x_true = x0.copy()
        t_arr, xt_out, xe_out, cov_out, dt_out, de_out = [], [], [], [], [], []
        sq_pos, sq_d = 0.0, 0.0

        for k in range(steps):
            tk = k * dt
            w = math.pi / 4.0
            s1, c1, s3, c3 = math.sin(w * tk), math.cos(w * tk), math.sin(3 * w * tk), math.cos(3 * w * tk)
            amp, shape = 0.70, 0.16
            xr = np.array([
                amp * (c1 + shape * c3), amp * (s1 - shape * s3),
                amp * (-w * s1 - 3 * w * shape * s3), amp * (w * c1 - 3 * w * shape * c3),
            ])
            ar = np.array([amp * (-w * w * c1 - 9 * w * w * shape * c3), amp * (-w * w * s1 + 9 * w * w * shape * s3)])
            u_ff = mass * ar + c_nom * xr[2:]

            xh = np.asarray(dob.state, dtype=float)
            dh = np.asarray(dob.disturbance, dtype=float)
            u = u_ff - K @ (xh - xr) - dh

            vx, vy = float(x_true[2]), float(x_true[3])
            vm = math.hypot(vx, vy)
            f_env = f_coulomb + (f_static - f_coulomb) * math.exp(-((vm / v_stri) ** 2))
            u_net = u + slope_bias
            if vm < 0.005 and float(np.linalg.norm(u_net)) <= f_static:
                f_fric = -u_net
            else:
                den = math.sqrt(vx * vx + vy * vy + 0.004**2)
                f_fric = -f_env * np.array([vx / den, vy / den]) - 0.45 * np.array([vx, vy])
            d_true = f_fric + slope_bias

            x_true = Ad @ x_true + Bd @ (u + d_true)
            y = x_true + rng.normal(0.0, [sig_pos, sig_pos, sig_vel, sig_vel])
            dob.predict(tk, u)
            dob.update(tk, y)
            xh2 = np.asarray(dob.state, dtype=float)
            dh2 = np.asarray(dob.disturbance, dtype=float)
            sd = np.sqrt(np.maximum(0.0, np.diag(np.asarray(dob.covariance, dtype=float))))

            t_arr.append(round(tk, 4))
            xt_out.append([float(x_true[0]), float(x_true[1]), float(x_true[2]), float(x_true[3])])
            xe_out.append([float(xh2[0]), float(xh2[1]), float(xh2[2]), float(xh2[3])])
            cov_out.append([float(sd[0]), float(sd[1]), float(sd[4]), float(sd[5])])
            dt_out.append([float(d_true[0]), float(d_true[1])])
            de_out.append([float(dh2[0]), float(dh2[1])])
            sq_pos += float((x_true[0] - xr[0]) ** 2 + (x_true[1] - xr[1]) ** 2)
            sq_d += float((d_true[0] - dh2[0]) ** 2 + (d_true[1] - dh2[1]) ** 2)

        return {
            "kind": "estimation",
            "preset": preset,
            "title": "Input Disturbance Observer (Stribeck Stiction Rejection)",
            "t": t_arr,
            "state_labels": ["px (m)", "py (m)", "vx (m/s)", "vy (m/s)"],
            "disturbance_labels": ["d_x (N)", "d_y (N)"],
            "x_true": xt_out,
            "x_est": xe_out,
            "cov_std": cov_out,
            "d_true": dt_out,
            "d_est": de_out,
            "rmse_state": round(math.sqrt(sq_pos / steps), 5),
            "rmse_disturbance": round(math.sqrt(sq_d / (2.0 * steps)), 5),
            "solve_time_ms": round((time.perf_counter() - t0_wall) * 1e3, 3),
            "params": {
                "preset": preset, "steps": steps, "dt": dt,
                "q_scale": q_scale, "q_d_scale": q_d_scale, "r_scale": r_scale,
                "forgetting_factor": forgetting,
            },
        }

    raise ValueError(f"Unknown estimation preset '{preset}'. Choose 'ekf_diff_drive' or 'dob_stiction'.")


def tool_app_export_code(args: dict[str, Any]) -> dict[str, Any]:
    """Generate runnable Python or C++20 code from tuned UI/solver parameters."""
    kind = str(args.get("kind", "robot_mpc")).lower()
    lang = str(args.get("language", "python")).lower()
    if lang not in ("python", "cpp"):
        raise ValueError("language must be 'python' or 'cpp'")
    cfg = args.get("config") or {}

    if kind == "robot_mpc":
        robot = str(cfg.get("robot", "panda"))
        solver = str(cfg.get("solver", "ilqr"))
        horizon = int(cfg.get("horizon", 20))
        dt = float(cfg.get("dt", 0.02))
        w = cfg.get("weights") or WEIGHT_PRESETS["balanced"]
        grav = bool(cfg.get("use_gravity_comp", True))
        target = cfg.get("target") or [0.45, 0.15, 0.55]
        ee_frame = ROBOT_SPECS.get(robot, {}).get("ee_frame", "ee_frame")

        if lang == "python":
            solver_cls = "ct.GnmsMPC" if solver.startswith("gnms") else "ct.MPC"
            opts_expr = "ct.GNMSOptions.mpc()" if solver.startswith("gnms") else "ct.MPC.default_options()"
            grav_block = (
                "cost.add_stage_term(pin.create_gravity_comp_cost(R_reg, include_jacobian=True))"
                if grav and robot in ("panda", "humanoid_dual_arm")
                else f"u_ref = pin.gravity_torque(q_home) if {grav} else np.zeros(pin.nu)"
            )
            code = f"""import numpy as np
import ct

pin = ct.PinocchioDynamics.from_urdf(ct.models.urdf_path("{robot}"))
dyn = pin.as_discrete_dynamics({dt}, substeps=1, use_semi_implicit=True)
q_home = pin.neutral_configuration()
target = np.array({target})

cost = ct.CostModel.composite(pin.nx, pin.nu)
Qp = np.eye(3) * {w.get("w_pos", 1600.0)}
ts = pin.create_task_space_position_cost("{ee_frame}", Qp, target, Qp * {w.get("qf_scale", 2.5)})
cost.add_stage_term(ts)
cost.add_terminal_term(ts)

Q_reg = np.diag(np.concatenate([np.full(pin.nu, {w.get("w_q", 0.01)}), np.full(pin.nu, {w.get("w_dq", 0.06)})]))
R_reg = np.eye(pin.nu) * {w.get("w_tau", 4e-4)}
st = ct.CostTerm.quadratic(Q_reg, np.zeros((pin.nu, pin.nu)), x_ref=pin.neutral_state(), Qf=Q_reg * {w.get("qf_scale", 2.5)})
cost.add_stage_term(st)
{grav_block}

mpc = {solver_cls}(dyn, cost, horizon={horizon}, dt={dt}, options={opts_expr})
mpc.set_input_bounds(-pin.effort_limits(), pin.effort_limits())
x = pin.neutral_state()
u0, res = mpc.step(0.0, x)
print("converged:", res.converged, "u0:", u0)
"""
            return {"language": "python", "filename_hint": f"{robot}_mpc.py", "code": code}

        mpc_type = "ct::GnmsMPC" if solver.startswith("gnms") else "ct::MPC"
        code = f"""#include "ct/ct.hpp"
#include "ct/models/models.hpp"
#include "ct/pinocchio.hpp"

int main() {{
  auto pin = ct::PinocchioDynamics::FromUrdf(ct::models::UrdfPath("{robot}"), false);
  auto dyn = pin.AsDiscreteDynamics({dt}, 1, true);
  ct::Vector target(3); target << {target[0]}, {target[1]}, {target[2]};

  ct::CostModel cost = ct::CostModel::Composite(pin.nx(), pin.nu());
  ct::Matrix Qp = ct::Matrix::Identity(3, 3) * {w.get("w_pos", 1600.0)};
  auto ts = pin.CreateTaskSpacePositionCost("{ee_frame}", Qp, target, Qp * {w.get("qf_scale", 2.5)});
  cost.AddStageTerm(ts);
  cost.AddTerminalTerm(ts);

  ct::Matrix R_reg = ct::Matrix::Identity(pin.nu(), pin.nu()) * {w.get("w_tau", 4e-4)};
  cost.AddStageTerm(pin.CreateGravityCompCost(R_reg, true));

  {mpc_type} mpc(dyn, cost, {horizon}, {dt});
  mpc.solver().SetInputBounds(-pin.EffortLimits(), pin.EffortLimits());
  ct::Vector u0(pin.nu());
  mpc.Step(0.0, pin.NeutralState(), u0);
  return 0;
}}
"""
        return {"language": "cpp", "filename_hint": f"{robot}_mpc.cpp", "code": code}

    if kind == "estimation":
        preset = str(cfg.get("preset", "ekf_diff_drive"))
        if lang == "python":
            return {
                "language": "python",
                "filename_hint": f"{preset}.py",
                "code": (
                    f"# Tuned estimation config: preset={preset}, params={cfg}\n"
                    f"# Start from ct/python/examples/{preset}.py and apply Q_scale={cfg.get('q_scale', 1.0)}, "
                    f"Q_d_scale={cfg.get('q_d_scale', 1.0)}, R_scale={cfg.get('r_scale', 1.0)}.\n"
                ),
            }
        return {
            "language": "cpp",
            "filename_hint": f"{preset}.cpp",
            "code": f"// Tuned estimation config: preset={preset}, params={cfg}\n// See ct/examples/{preset}.cpp\n",
        }

    # Custom ODE OCP export (`ct_solve_gnms` / `ct_solve_dms`)
    nx = int(cfg.get("nx", 2))
    nu = int(cfg.get("nu", 1))
    body = cfg.get("body", "dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) + u[0];")
    horizon = int(cfg.get("horizon", 40))
    dt = float(cfg.get("dt", 0.04))
    substeps = int(cfg.get("substeps", 2))
    integrator = str(cfg.get("integrator", "rk4"))
    x0 = cfg.get("x0", [1.0] + [0.0] * (nx - 1))
    if lang == "python":
        code = f"""import numpy as np
import ct

ode = ct.compile_ode(
    nx={nx}, nu={nu},
    body={body!r},
    auto_jacobian=True,
    integrator={integrator!r},
)
dyn = ode.as_discrete_dynamics(dt={dt}, substeps={substeps})
cost = ct.CostModel.quadratic(
    np.array({cfg.get("Q")}),
    np.array({cfg.get("R")}),
    np.array({cfg.get("Qf", cfg.get("Q"))}),
    np.array({cfg.get("x_ref", [0.0] * nx)}),
    np.array({cfg.get("u_ref", [0.0] * nu)}),
)
gnms = ct.GNMS(dyn, cost, horizon={horizon}, dt={dt}, options=ct.GNMSOptions.offline())
{"gnms.set_input_bounds(np.array(" + repr(cfg["u_lb"]) + "), np.array(" + repr(cfg["u_ub"]) + "))" if "u_lb" in cfg and "u_ub" in cfg else ""}
res, policy = gnms.solve(np.array({x0}))
print("converged:", res.converged, "cost:", res.final_cost)
"""
        return {"language": "python", "filename_hint": "ocp_solve.py", "code": code}

    code = f"""#include "ct/ct.hpp"

template <typename Scalar>
void SystemOde(const Scalar* x, const Scalar* u, Scalar* dx) {{
  {body}
}}

int main() {{
  auto ode = ct::MakeAutoDiffOde<{nx}, {nu}>([](const auto& x, const auto& u, auto& dx) {{
    SystemOde(x.data(), u.data(), dx.data());
  }});
  auto dyn = ct::RK4Integrator(ode, {substeps}).AsDiscreteDynamics({dt});
  // Configure CostModel::Quadratic + ct::GNMS(dyn, cost, {horizon}, {dt})
  return 0;
}}
"""
    return {"language": "cpp", "filename_hint": "ocp_solve.cpp", "code": code}


_SAFE_BINOPS = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
    ast.Pow: operator.pow,
}
_SAFE_UNARY = {
    ast.UAdd: operator.pos,
    ast.USub: operator.neg,
}
_SAFE_FUNCS = {
    "abs": abs,
    "min": min,
    "max": max,
    "sin": math.sin,
    "cos": math.cos,
    "tan": math.tan,
    "exp": math.exp,
    "log": math.log,
    "sqrt": math.sqrt,
    "tanh": math.tanh,
    "pow": pow,
}


def _eval_viz_node(node: ast.AST, x: list[float], u: list[float], ports: dict[str, float]) -> float:
    """Evaluate a restricted arithmetic AST node on state x, input u, and prior port values."""
    if isinstance(node, ast.Expression):
        return _eval_viz_node(node.body, x, u, ports)
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)) and not isinstance(node.value, bool):
        return float(node.value)
    if isinstance(node, ast.Name):
        if node.id in ports:
            return float(ports[node.id])
        raise ValueError(f"Unsupported identifier in viz_spec port expr: '{node.id}'")
    if isinstance(node, ast.Subscript):
        if not isinstance(node.value, ast.Name) or node.value.id not in ("x", "u"):
            raise ValueError("Subscripts in viz_spec port expr may only index 'x' or 'u'.")
        slice_node = node.slice
        if not (isinstance(slice_node, ast.Constant) and isinstance(slice_node.value, int)):
            raise ValueError("Index into 'x' or 'u' in viz_spec port expr must be a literal integer.")
        vec = x if node.value.id == "x" else u
        idx = int(slice_node.value)
        if idx < 0 or idx >= len(vec):
            raise ValueError(f"Index {node.value.id}[{idx}] out of bounds for length {len(vec)}.")
        return float(vec[idx])
    if isinstance(node, ast.UnaryOp) and type(node.op) in _SAFE_UNARY:
        return float(_SAFE_UNARY[type(node.op)](_eval_viz_node(node.operand, x, u, ports)))
    if isinstance(node, ast.BinOp) and type(node.op) in _SAFE_BINOPS:
        lhs = _eval_viz_node(node.left, x, u, ports)
        rhs = _eval_viz_node(node.right, x, u, ports)
        return float(_SAFE_BINOPS[type(node.op)](lhs, rhs))
    if isinstance(node, ast.Call):
        if not isinstance(node.func, ast.Name) or node.func.id not in _SAFE_FUNCS or node.keywords:
            raise ValueError("Only whitelisted pure math calls without keyword arguments are allowed.")
        fn = _SAFE_FUNCS[node.func.id]
        args = [_eval_viz_node(a, x, u, ports) for a in node.args]
        return float(fn(*args))
    raise ValueError(f"Disallowed syntax in viz_spec port expr: {type(node).__name__}")


def attach_viz_spec(out: dict[str, Any], args: dict[str, Any]) -> None:
    """Attach validated viz_spec metadata and server-evaluated port_flows to OCP structuredContent."""
    spec = args.get("viz_spec")
    if not isinstance(spec, dict) or not spec:
        out["viz_spec_attached"] = False
        return

    x_traj = out.get("x_trajectory") or out.get("dx") or []
    u_traj = out.get("u_trajectory") or out.get("du") or []
    ports_spec = spec.get("ports") or []
    compiled_ports: list[tuple[str, ast.AST]] = []
    normalized_ports: list[dict[str, Any]] = []

    for idx, port in enumerate(ports_spec):
        if not isinstance(port, dict):
            raise ValueError("Each entry in viz_spec.ports must be an object.")
        pid = str(port.get("id") or f"p{idx}")
        expr = str(port.get("expr") or "0.0")
        if len(expr) > 256:
            raise ValueError(f"viz_spec port '{pid}' expr exceeds 256 characters.")
        tree = ast.parse(expr, mode="eval")
        # Dry-validate AST structure before iterating trajectory.
        if x_traj:
            u0 = u_traj[0] if u_traj else []
            _eval_viz_node(tree, [float(v) for v in x_traj[0]], [float(v) for v in u0], {p: 0.0 for p, _ in compiled_ports})
        compiled_ports.append((pid, tree))
        normalized_ports.append({**port, "id": pid})

    port_flows: dict[str, list[float]] = {pid: [] for pid, _ in compiled_ports}
    if compiled_ports and x_traj:
        for k, xk in enumerate(x_traj):
            uk = u_traj[min(k, len(u_traj) - 1)] if u_traj else []
            xv = [float(v) for v in xk]
            uv = [float(v) for v in uk]
            vals: dict[str, float] = {}
            for pid, tree in compiled_ports:
                val = _eval_viz_node(tree, xv, uv, vals)
                vals[pid] = val
                port_flows[pid].append(round(val, 5))

    clean_spec = dict(spec)
    if normalized_ports:
        clean_spec["ports"] = normalized_ports
    out["viz_spec"] = clean_spec
    out["viz_spec_attached"] = True
    if port_flows:
        out["port_flows"] = port_flows
