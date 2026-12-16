#!/usr/bin/env python3
"""Portable zero-external-dependency MCP stdio server for Control Toolbox v4."""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

try:
    import numpy as _np  # type: ignore
except ImportError:
    _np = None

try:
    import ct as _ct  # type: ignore
except ImportError:
    _ct = None

_MCP_DIR = str(Path(__file__).resolve().parent)
if _MCP_DIR not in sys.path:
    sys.path.insert(0, _MCP_DIR)
import workbench as _wb  # type: ignore


DEFAULT_MODEL_NAMES = (
    "pendulum",
    "double_pendulum",
    "quadrotor",
    "quadrotor_with_load",
    "panda",
    "anymal_c",
    "humanoid_dual_arm",
)

VIEWER_URI = "ui://control-toolbox/viewer.html"
VIEWER_MIME = "text/html;profile=mcp-app"
VIEWER_PATH = Path(__file__).resolve().parents[1] / "ui" / "viewer.html"


def _load_viewer_html() -> str:
    """Load the self-contained MCP App HTML document."""
    override = os.environ.get("CT_VIEWER_HTML")
    if override and Path(override).is_file():
        return Path(override).read_text(encoding="utf-8")
    return VIEWER_PATH.read_text(encoding="utf-8")


def _repo_root() -> Path | None:
    """Infer repository root when running from <repo>/.agents/plugins/control-toolbox."""
    here = Path(__file__).resolve()
    # .../<repo>/.agents/plugins/control-toolbox/mcp/server.py
    if len(here.parents) >= 5 and here.parents[3].name == ".agents":
        return here.parents[4]
    env_repo = os.environ.get("CT_REPO_ROOT")
    if env_repo and Path(env_repo).is_dir():
        return Path(env_repo)
    return None


def _find_ct_solve() -> str | None:
    """Locate the compiled ct-solve executable across env, PATH, wheel, and build dirs."""
    candidates: list[str | None] = [
        os.environ.get("CT_SOLVE_BIN"),
        shutil.which("ct-solve"),
    ]
    if _ct is not None and getattr(_ct, "__file__", None):
        ct_dir = Path(_ct.__file__).resolve().parent
        exe = "ct-solve.exe" if sys.platform == "win32" else "ct-solve"
        candidates.append(str(ct_dir / "bin" / exe))
    repo = _repo_root()
    if repo is not None:
        for rel in (
            "build/ct/ct/ct-solve",
            "build/dev/ct/ct/ct-solve",
            "build/ct/ct-solve",
            "build/ct-solve",
        ):
            candidates.append(str(repo / rel))
    for candidate in candidates:
        if candidate and os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
    return None


def _find_assets_dir() -> Path | None:
    """Locate ct_models robot assets directory."""
    env_dir = os.environ.get("CT_ASSETS_DIR")
    if env_dir and Path(env_dir).is_dir():
        return Path(env_dir)
    if _ct is not None and hasattr(_ct, "models"):
        try:
            asset_dir = Path(_ct.models.asset_dir())
            if asset_dir.is_dir():
                return asset_dir
        except Exception:
            pass
    repo = _repo_root()
    if repo is not None:
        candidate = repo / "ct_models" / "assets"
        if candidate.is_dir():
            return candidate
    return None


def _run_ct_solve(mode: str, payload: dict[str, Any]) -> dict[str, Any]:
    """Execute ct-solve via stdin JSON and parse its JSON response."""
    binary = _find_ct_solve()
    if not binary:
        raise FileNotFoundError(
            "ct-solve binary not found. Set CT_SOLVE_BIN or add ct-solve to PATH."
        )
    proc = subprocess.run(
        [binary, "--mode", mode],
        input=json.dumps(payload),
        text=True,
        capture_output=True,
        check=False,
    )
    if proc.returncode not in (0, 2):
        err = proc.stderr.strip() or proc.stdout.strip() or f"exit code {proc.returncode}"
        raise RuntimeError(f"ct-solve failed: {err}")
    return json.loads(proc.stdout)


def _parse_urdf_summary(urdf_path: Path) -> dict[str, Any]:
    """Extract basic link and joint counts from a URDF file."""
    if not urdf_path.is_file():
        return {"present": False}
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    links = [el.get("name", "") for el in root.findall("link")]
    joints = root.findall("joint")
    actuated = [
        j.get("name", "")
        for j in joints
        if j.get("type", "") in ("revolute", "continuous", "prismatic")
    ]
    return {
        "present": True,
        "path": str(urdf_path),
        "link_count": len(links),
        "joint_count": len(joints),
        "actuated_joint_count": len(actuated),
        "actuated_joints": actuated,
    }


def _tool_inspect_env(_args: dict[str, Any]) -> dict[str, Any]:
    """Inspect available Control Toolbox runtimes, flags, and asset directories."""
    ct_solve_bin = _find_ct_solve()
    assets_dir = _find_assets_dir()
    repo = _repo_root()
    info: dict[str, Any] = {
        "python_executable": sys.executable,
        "python_module_available": _ct is not None,
        "ct_solve_bin": ct_solve_bin,
        "assets_dir": str(assets_dir) if assets_dir else None,
        "repo_root": str(repo) if repo else None,
    }
    if _ct is not None:
        info["python_module_path"] = getattr(_ct, "__file__", None)
        info["flags"] = {
            "HAS_IPOPT": bool(getattr(_ct, "HAS_IPOPT", False)),
            "HAS_MUJOCO": bool(getattr(_ct, "HAS_MUJOCO", False)),
            "HAS_PINOCCHIO": bool(getattr(_ct, "HAS_PINOCCHIO", False)),
        }
    return info


def _tool_list_models(args: dict[str, Any]) -> dict[str, Any]:
    """List ct_models URDF/MJCF assets and optionally filter by name."""
    name_filter = args.get("name")
    assets_dir = _find_assets_dir()
    if _ct is not None and hasattr(_ct, "models"):
        names = list(_ct.models.list_models())
    elif assets_dir:
        names = [p.name for p in sorted(assets_dir.iterdir()) if p.is_dir()]
    else:
        names = list(DEFAULT_MODEL_NAMES)

    if name_filter:
        names = [n for n in names if n == name_filter]
        if not names:
            raise ValueError(f"Unknown model '{name_filter}'.")

    models_out: list[dict[str, Any]] = []
    for model_name in names:
        urdf_path: Path | None = None
        mjcf_path: Path | None = None
        if assets_dir:
            urdf_path = assets_dir / model_name / f"{model_name}.urdf"
            mjcf_path = assets_dir / model_name / f"{model_name}.xml"
        elif _ct is not None and hasattr(_ct, "models"):
            urdf_path = Path(_ct.models.urdf_path(model_name))
            mjcf_path = Path(_ct.models.mjcf_path(model_name))

        entry: dict[str, Any] = {
            "name": model_name,
            "urdf": _parse_urdf_summary(urdf_path) if urdf_path else {"present": False},
            "mjcf": {
                "present": bool(mjcf_path and mjcf_path.is_file()),
                "path": str(mjcf_path) if mjcf_path and mjcf_path.is_file() else None,
            },
        }
        kin = _wb.get_kinematics_metadata(model_name, _ct, _np, assets_dir)
        if kin is not None:
            entry["kinematics"] = kin
        models_out.append(entry)
    return {"assets_dir": str(assets_dir) if assets_dir else None, "models": models_out}


def _tool_solve_lqr(args: dict[str, Any]) -> dict[str, Any]:
    """Solve continuous LQR or discrete DLQR via ct-solve or Python ct fallback."""
    mode = str(args.get("mode", "dlqr")).lower()
    if mode not in ("lqr", "dlqr"):
        raise ValueError("mode must be 'lqr' or 'dlqr'")

    payload = {k: args[k] for k in ("A", "B", "Q", "R", "N") if k in args}
    if _find_ct_solve() is not None:
        result = _run_ct_solve(mode, payload)
        result["backend"] = "ct-solve"
        return result

    if _ct is None or _np is None:
        raise RuntimeError(
            "Neither ct-solve nor Python ct module (+ numpy) is available."
        )
    fn = _ct.dlqr if mode == "dlqr" else _ct.lqr
    mats = [_np.asarray(payload[k], dtype=float) for k in ("A", "B", "Q", "R")]
    if "N" in payload:
        mats.append(_np.asarray(payload["N"], dtype=float))
    res = fn(*mats)
    return {
        "backend": "ct.python",
        "converged": bool(res.converged),
        "K": res.K.tolist(),
        "P": res.P.tolist(),
    }


def _solve_lqoc_python(payload: dict[str, Any]) -> dict[str, Any]:
    """Solve time-invariant finite-horizon LQOC using Python ct.LQOCSolver."""
    assert _ct is not None and _np is not None
    horizon = int(payload["horizon"])
    if horizon < 1 or horizon > 10000:
        raise ValueError("horizon must be an integer in [1, 10000]")
    A0 = _np.asarray(payload["A"], dtype=float)
    B0 = _np.asarray(payload["B"], dtype=float)
    Q0 = _np.asarray(payload["Q"], dtype=float)
    R0 = _np.asarray(payload["R"], dtype=float)
    nx, nu = B0.shape
    Qf = _np.asarray(payload.get("Qf", Q0), dtype=float)
    qk = _np.asarray(payload.get("q", _np.zeros(nx)), dtype=float)
    qN = _np.asarray(payload.get("qN", qk), dtype=float)
    rk = _np.asarray(payload.get("r", _np.zeros(nu)), dtype=float)
    bk = _np.asarray(payload.get("b", _np.zeros(nx)), dtype=float)
    Pk = _np.asarray(payload.get("P", _np.zeros((nu, nx))), dtype=float)

    prob = _ct.LQOCProblem()
    prob.resize(nx, nu, horizon)
    prob.A = [A0] * horizon
    prob.B = [B0] * horizon
    prob.b = [bk] * horizon
    prob.Q = [Q0] * horizon + [Qf]
    prob.R = [R0] * horizon
    prob.P = [Pk] * horizon
    prob.q = [qk] * horizon + [qN]
    prob.r = [rk] * horizon

    if "u_lb" in payload or "u_ub" in payload:
        prob.has_u_bounds = True
        ul = _np.asarray(payload.get("u_lb", _np.full(nu, -1e12)), dtype=float)
        uu = _np.asarray(payload.get("u_ub", _np.full(nu, 1e12)), dtype=float)
        prob.du_lb = [ul] * horizon
        prob.du_ub = [uu] * horizon
    if "x_lb" in payload or "x_ub" in payload:
        prob.has_x_bounds = True
        xl = _np.asarray(payload.get("x_lb", _np.full(nx, -1e12)), dtype=float)
        xu = _np.asarray(payload.get("x_ub", _np.full(nx, 1e12)), dtype=float)
        prob.dx_lb = [_np.zeros(nx)] + [xl] * horizon
        prob.dx_ub = [_np.zeros(nx)] + [xu] * horizon

    solver = _ct.LQOCSolver()
    ok, sol = solver.solve(prob)
    return {
        "backend": "ct.python",
        "converged": bool(ok),
        "cost": float(sol.cost),
        "dx": [_np.asarray(v).tolist() for v in sol.dx],
        "du": [_np.asarray(v).tolist() for v in sol.du],
    }


def _tool_solve_lqoc(args: dict[str, Any]) -> dict[str, Any]:
    """Solve finite-horizon bounded LQOC via ct-solve or Python ct fallback."""
    allowed = (
        "horizon",
        "A",
        "B",
        "Q",
        "R",
        "Qf",
        "q",
        "qN",
        "r",
        "b",
        "P",
        "u_lb",
        "u_ub",
        "x_lb",
        "x_ub",
    )
    payload = {k: args[k] for k in allowed if k in args}
    if _find_ct_solve() is not None:
        result = _run_ct_solve("lqoc", payload)
        result["backend"] = "ct-solve"
        return result
    if _ct is not None and _np is not None:
        return _solve_lqoc_python(payload)
    raise RuntimeError(
        "Neither ct-solve nor Python ct module (+ numpy) is available."
    )


def _compile_ode_kwargs(args: dict[str, Any]) -> tuple[int, int, str, str, int, float, dict[str, Any]]:
    """Extract and validate common compile_ode parameters from MCP arguments."""
    nx = int(args["nx"])
    nu = int(args["nu"])
    if not (1 <= nx <= 64 and 1 <= nu <= 64):
        raise ValueError("nx and nu must be integers in [1, 64]")
    body = str(args["body"])
    if not body.strip():
        raise ValueError("body must be a non-empty C/C++ ODE snippet")
    integrator = str(args.get("integrator", "rk4")).lower()
    if integrator not in ("rk4", "semi_implicit", "implicit", "ode45"):
        raise ValueError("integrator must be one of: rk4, semi_implicit, implicit, ode45")
    substeps = int(args.get("substeps", 1))
    if substeps < 1 or substeps > 1000:
        raise ValueError("substeps must be in [1, 1000]")
    dt = float(args.get("dt", 0.02))
    if dt <= 0.0:
        raise ValueError("dt must be > 0")
    extra: dict[str, Any] = {
        "integrator": integrator,
        "preamble": str(args.get("preamble", "")),
        "velocity_is_qdot": bool(args.get("velocity_is_qdot", False)),
    }
    if "nq" in args and args["nq"] is not None:
        extra["nq"] = int(args["nq"])
    return nx, nu, body, integrator, substeps, dt, extra


def _require_ct_python(tool_name: str) -> None:
    if _ct is None or _np is None:
        raise RuntimeError(
            f"Python ct module (+ numpy) is required for {tool_name}. "
            "Set CT_PYTHON or activate your environment with control-toolbox installed."
        )


def _tool_validate_ode(args: dict[str, Any]) -> dict[str, Any]:
    """Compile a C/C++ ODE with auto_jacobian=True and verify it against centered FD."""
    _require_ct_python("ct_validate_ode")
    assert _ct is not None and _np is not None

    nx, nu, body, integrator, substeps, dt, ode_kw = _compile_ode_kwargs(args)
    t = float(args.get("t", 0.0))
    fd_tol = float(args.get("fd_tol", 1e-4))
    if fd_tol <= 0.0:
        raise ValueError("fd_tol must be > 0")

    x_raw = args.get("x")
    u_raw = args.get("u")
    x_vec = (
        _np.asarray(x_raw, dtype=float)
        if x_raw is not None
        else _np.array([0.15 * math.sin(i + 1) for i in range(nx)], dtype=float)
    )
    u_vec = (
        _np.asarray(u_raw, dtype=float)
        if u_raw is not None
        else _np.array([0.05 * (j + 1) for j in range(nu)], dtype=float)
    )
    if x_vec.shape != (nx,):
        raise ValueError(f"x must have length {nx}, got shape {x_vec.shape}")
    if u_vec.shape != (nu,):
        raise ValueError(f"u must have length {nu}, got shape {u_vec.shape}")

    try:
        ode_ad = _ct.compile_ode(nx=nx, nu=nu, body=body, auto_jacobian=True, **ode_kw)
    except Exception as exc:
        return {
            "valid": False,
            "stage": "compile_auto_jacobian",
            "integrator": integrator,
            "nx": nx,
            "nu": nu,
            "error": str(exc),
            "hints": [
                "Use unqualified math calls (sin, cos, sqrt, exp, tanh, atan2), not std::sin.",
                "Declare temporaries with `auto` instead of `double` so dual numbers propagate.",
                "Ensure dx[0..nx-1] are all assigned and indexing stays within bounds.",
            ],
        }

    ode_fd = _ct.compile_ode(nx=nx, nu=nu, body=body, auto_jacobian=False, **ode_kw)
    dyn_ad = ode_ad.as_discrete_dynamics(dt=dt, substeps=substeps)
    dyn_fd = ode_fd.as_discrete_dynamics(
        dt=dt, substeps=substeps, fd_eps=1e-6, fd_scheme=_ct.FiniteDiffScheme.Central
    )

    x_next = _np.asarray(dyn_ad.evaluate(t, x_vec, u_vec), dtype=float)
    A_ad, B_ad = dyn_ad.linearize(t, x_vec, u_vec)
    A_fd, B_fd = dyn_fd.linearize(t, x_vec, u_vec)

    A_ad_arr = _np.asarray(A_ad, dtype=float)
    B_ad_arr = _np.asarray(B_ad, dtype=float)
    A_fd_arr = _np.asarray(A_fd, dtype=float)
    B_fd_arr = _np.asarray(B_fd, dtype=float)

    finite = bool(
        _np.all(_np.isfinite(x_next))
        and _np.all(_np.isfinite(A_ad_arr))
        and _np.all(_np.isfinite(B_ad_arr))
    )
    if not finite:
        return {
            "valid": False,
            "stage": "non_finite",
            "integrator": integrator,
            "nx": nx,
            "nu": nu,
            "error": "Non-finite state or Jacobian produced at evaluation point.",
            "hints": ["Check for division by zero or invalid domain inputs (sqrt/log/acos)."],
        }

    err_A = float(_np.max(_np.abs(A_ad_arr - A_fd_arr)))
    err_B = float(_np.max(_np.abs(B_ad_arr - B_fd_arr)))
    max_err = max(err_A, err_B)
    jac_ok = max_err <= fd_tol

    out: dict[str, Any] = {
        "valid": jac_ok,
        "stage": "ok" if jac_ok else "jacobian_mismatch",
        "integrator": integrator,
        "nx": nx,
        "nu": nu,
        "dt": dt,
        "substeps": substeps,
        "has_analytic_jacobian": bool(dyn_ad.has_analytic_jacobian),
        "x_next": x_next.tolist(),
        "max_jacobian_error": max_err,
        "max_A_error": err_A,
        "max_B_error": err_B,
        "fd_tol": fd_tol,
    }
    if not jac_ok:
        out["hints"] = [
            "Analytic dual-number Jacobian disagreed with centered FD beyond fd_tol.",
            "Check for hard branches or non-differentiable functions in body.",
        ]
    return out


def _setup_compiled_ocp(args: dict[str, Any], tool_name: str) -> tuple[Any, ...]:
    """Validate nonlinear ODE OCP arguments, compile dynamics, and construct CostModel + bounds."""
    _require_ct_python(tool_name)
    assert _ct is not None and _np is not None

    nx, nu, body, _integrator, substeps, dt, ode_kw = _compile_ode_kwargs(args)
    horizon = int(args["horizon"])
    if not (1 <= horizon <= 2000):
        raise ValueError("horizon must be an integer in [1, 2000]")

    x0 = _np.asarray(args["x0"], dtype=float)
    Q = _np.asarray(args["Q"], dtype=float)
    R = _np.asarray(args["R"], dtype=float)
    Qf = _np.asarray(args.get("Qf", Q), dtype=float)
    x_ref = _np.asarray(args.get("x_ref", _np.zeros(nx)), dtype=float)
    u_ref = _np.asarray(args.get("u_ref", _np.zeros(nu)), dtype=float)

    if x0.shape != (nx,):
        raise ValueError(f"x0 must have shape ({nx},)")
    if Q.shape != (nx, nx) or Qf.shape != (nx, nx):
        raise ValueError(f"Q and Qf must have shape ({nx}, {nx})")
    if R.shape != (nu, nu):
        raise ValueError(f"R must have shape ({nu}, {nu})")
    if x_ref.shape != (nx,) or u_ref.shape != (nu,):
        raise ValueError("x_ref / u_ref shapes must match (nx,) / (nu,)")

    ode = _ct.compile_ode(nx=nx, nu=nu, body=body, auto_jacobian=True, **ode_kw)
    dyn = ode.as_discrete_dynamics(dt=dt, substeps=substeps)
    cost = _ct.CostModel.quadratic(Q, R, Qf, x_ref, u_ref)

    has_u_bnds = "u_lb" in args or "u_ub" in args
    ul = _np.asarray(args.get("u_lb", _np.full(nu, -1e12)), dtype=float) if has_u_bnds else _np.full(nu, -1e12)
    uu = _np.asarray(args.get("u_ub", _np.full(nu, 1e12)), dtype=float) if has_u_bnds else _np.full(nu, 1e12)
    has_x_bnds = "x_lb" in args or "x_ub" in args
    xl = _np.asarray(args.get("x_lb", _np.full(nx, -1e12)), dtype=float) if has_x_bnds else _np.full(nx, -1e12)
    xu = _np.asarray(args.get("x_ub", _np.full(nx, 1e12)), dtype=float) if has_x_bnds else _np.full(nx, 1e12)

    return horizon, dt, dyn, cost, x0, u_ref, ul, uu, xl, xu, has_u_bnds, has_x_bnds


def _rollout_initial_guess(
    dyn: Any, x0: Any, u_init: Any, horizon: int, dt: float, xl: Any, xu: Any
) -> tuple[list[Any], list[Any]]:
    """Generate a defect-free forward rollout warm start, falling back cleanly on divergence."""
    assert _np is not None
    u_guess = [u_init.copy() for _ in range(horizon)]
    x_guess = [x0.copy()]
    xk = x0.copy()
    for k in range(horizon):
        try:
            xk = _np.asarray(dyn.evaluate(k * dt, xk, u_init), dtype=float)
            if not _np.all(_np.isfinite(xk)) or float(_np.linalg.norm(xk)) > 1e5:
                raise ValueError("diverged")
            x_guess.append(_np.clip(xk, xl, xu))
        except Exception:
            x_clipped = _np.clip(x0.copy(), xl, xu)
            return [x0.copy()] + [x_clipped.copy() for _ in range(horizon)], u_guess
    return x_guess, u_guess


def _tool_solve_gnms(args: dict[str, Any]) -> dict[str, Any]:
    """Solve a nonlinear optimal control problem using compile_ode + ct.GNMS."""
    horizon, dt, dyn, cost, x0, u_ref, ul, uu, xl, xu, has_u, has_x = _setup_compiled_ocp(args, "ct_solve_gnms")
    assert _ct is not None and _np is not None

    mode = str(args.get("mode", "offline")).lower()
    if mode == "offline":
        opts = _ct.GNMSOptions.offline()
    elif mode == "mpc":
        opts = _ct.GNMSOptions.mpc()
    elif mode == "mpc_rti":
        opts = _ct.GNMSOptions.mpc_rti()
    else:
        raise ValueError("mode must be one of: offline, mpc, mpc_rti")

    if "max_iterations" in args and args["max_iterations"] is not None:
        opts.max_iterations = int(args["max_iterations"])
    opts.num_threads = int(args.get("num_threads", 1))

    gnms = _ct.GNMS(dyn, cost, horizon, dt, opts)
    if has_u:
        gnms.set_input_bounds(ul, uu)
    if has_x:
        gnms.set_state_bounds(xl, xu)

    u_init = _np.clip(u_ref.copy(), ul, uu)
    x_guess, u_guess = _rollout_initial_guess(dyn, x0, u_init, horizon, dt, xl, xu)
    gnms.set_initial_guess(x_guess, u_guess)

    t0 = time.perf_counter()
    res, _pol = gnms.solve(x0)
    solve_ms = (time.perf_counter() - t0) * 1000.0

    return {
        "backend": "ct.python",
        "mode": mode,
        "converged": bool(res.converged),
        "iterations": int(res.iterations),
        "initial_cost": float(res.initial_cost),
        "final_cost": float(res.final_cost),
        "initial_defect_l1": float(res.initial_defect_l1),
        "final_defect_l1": float(res.final_defect_l1),
        "max_constraint_violation": float(res.max_constraint_violation),
        "solve_time_ms": round(solve_ms, 3),
        "x_trajectory": [_np.asarray(v).tolist() for v in gnms.x_trajectory],
        "u_trajectory": [_np.asarray(v).tolist() for v in gnms.u_trajectory],
    }


def _tool_solve_ilqr(args: dict[str, Any]) -> dict[str, Any]:
    """Solve a nonlinear optimal control problem using compile_ode + ct.ILQR."""
    horizon, dt, dyn, cost, x0, u_ref, ul, uu, xl, xu, has_u, has_x = _setup_compiled_ocp(args, "ct_solve_ilqr")
    assert _ct is not None and _np is not None

    opts = _ct.ILQROptions()
    if "max_iterations" in args and args["max_iterations"] is not None:
        opts.max_iterations = int(args["max_iterations"])

    ilqr = _ct.ILQR(dyn, cost, horizon, dt, opts)
    if has_u:
        ilqr.set_input_bounds(ul, uu)
    if has_x:
        ilqr.set_state_bounds(xl, xu)

    u_init = _np.clip(u_ref.copy(), ul, uu)
    ilqr.set_initial_guess([u_init.copy() for _ in range(horizon)])

    t0 = time.perf_counter()
    res, _pol = ilqr.solve(x0)
    solve_ms = (time.perf_counter() - t0) * 1000.0

    return {
        "backend": "ct.python",
        "converged": bool(res.converged),
        "iterations": int(res.iterations),
        "initial_cost": float(res.initial_cost),
        "final_cost": float(res.final_cost),
        "final_step_norm": float(res.final_step_norm),
        "max_constraint_violation": float(res.max_constraint_violation),
        "solve_time_ms": round(solve_ms, 3),
        "x_trajectory": [_np.asarray(v).tolist() for v in ilqr.x_trajectory],
        "u_trajectory": [_np.asarray(v).tolist() for v in ilqr.u_trajectory],
    }


def _tool_solve_dms(args: dict[str, Any]) -> dict[str, Any]:
    """Solve a nonlinear finite-horizon OCP with compile_ode + IPOPT DmsSolver."""
    horizon, dt, dyn, cost, x0, _u_ref, ul, uu, xl, xu, has_u, has_x = _setup_compiled_ocp(args, "ct_solve_dms")
    assert _ct is not None and _np is not None
    if not getattr(_ct, "HAS_IPOPT", False):
        raise RuntimeError("Python ct module was built without IPOPT (HAS_IPOPT=False).")

    opts = _ct.DmsOptions()
    opts.print_level = 0
    if "max_iterations" in args and args["max_iterations"] is not None:
        opts.max_iterations = int(args["max_iterations"])
    hmode = str(args.get("hessian_mode", "exact")).lower()
    if hmode == "exact":
        opts.hessian_mode = _ct.DmsHessianMode.ExactGaussNewton
    elif hmode == "lbfgs":
        opts.hessian_mode = _ct.DmsHessianMode.LBFGS
    else:
        raise ValueError("hessian_mode must be 'exact' or 'lbfgs'")

    dms = _ct.DmsSolver(dyn, cost, horizon, dt, opts)
    if has_u:
        dms.set_input_bounds(ul, uu)
    if has_x:
        dms.set_state_bounds(xl, xu)

    t0 = time.perf_counter()
    res, _pol = dms.solve(x0)
    solve_ms = (time.perf_counter() - t0) * 1000.0

    return {
        "backend": "ct.ipopt",
        "hessian_mode": hmode,
        "converged": bool(res.converged),
        "status": int(res.status),
        "iterations": int(res.iterations),
        "initial_cost": float(res.initial_cost),
        "final_cost": float(res.final_cost),
        "max_defect_norm": float(res.max_defect_norm),
        "max_constraint_violation": float(res.max_constraint_violation),
        "solve_time_ms": round(solve_ms, 3),
        "x_trajectory": [_np.asarray(v).tolist() for v in dms.x_trajectory],
        "u_trajectory": [_np.asarray(v).tolist() for v in dms.u_trajectory],
    }


TEMPLATES: dict[str, dict[str, str]] = {
    "pendulum": {
        "python": """import numpy as np
import ct

dt = 0.04
rk4 = ct.compile_ode(
    nx=2, nu=1,
    body="dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) - 0.1 * x[1] + u[0];",
    auto_jacobian=True,
    integrator="rk4",
)
dyn = rk4.as_discrete_dynamics(dt=dt, substeps=2)
cost = ct.CostModel.composite(2, 1)
Q, R, Qf = np.diag([15.0, 1.5]), np.array([[0.05]]), np.diag([30.0, 3.0])
cost.add_stage_term(ct.CostTerm.quadratic(Q, R, Qf=Qf))
cost.add_terminal_term(ct.CostTerm.quadratic(Q, R, Qf=Qf))

gnms = ct.GNMS(dyn, cost, horizon=40, dt=dt, options=ct.GNMSOptions.offline())
res, policy = gnms.solve(np.array([1.1, 0.0]))
print("converged:", res.converged, "cost:", res.final_cost)
""",
        "cpp": """#include "ct/ct.hpp"

template <typename Scalar>
void PendulumOde(const Scalar* x, const Scalar* u, Scalar* dx) {
  dx[0] = x[1];
  dx[1] = -Scalar(9.81) * sin(x[0]) - Scalar(0.1) * x[1] + u[0];
}
// Wrap with: auto ode = ct::MakeAutoDiffOde<2, 1>(PendulumOde<ct::Dual<double>>);
""",
    },
    "cartpole": {
        "python": """import ct

rk4 = ct.compile_ode(
    nx=4, nu=1,
    body=\"\"\"
    auto s = sin(x[1]);
    auto c = cos(x[1]);
    auto denom = 1.0 + 0.5 * (1.0 - c * c);
    auto ddtheta = (9.81 * s - c * (u[0] + 0.5 * 0.5 * x[3] * x[3] * s)) / (0.5 * denom);
    auto ddx = (u[0] + 0.5 * 0.5 * (x[3] * x[3] * s - ddtheta * c)) / 1.5;
    dx[0] = x[2];
    dx[1] = x[3];
    dx[2] = ddx;
    dx[3] = ddtheta;
    \"\"\",
    auto_jacobian=True,
    integrator="rk4",
)
dyn = rk4.as_discrete_dynamics(dt=0.02, substeps=2)
""",
        "cpp": """#include "ct/ct.hpp"

// State x = [pos, theta, pos_dot, theta_dot], input u = [force]
template <typename Scalar>
void CartPoleOde(const Scalar* x, const Scalar* u, Scalar* dx) {
  auto s = sin(x[1]);
  auto c = cos(x[1]);
  auto denom = Scalar(1.0) + Scalar(0.5) * (Scalar(1.0) - c * c);
  auto ddtheta = (Scalar(9.81) * s - c * (u[0] + Scalar(0.25) * x[3] * x[3] * s)) / (Scalar(0.5) * denom);
  auto ddx = (u[0] + Scalar(0.25) * (x[3] * x[3] * s - ddtheta * c)) / Scalar(1.5);
  dx[0] = x[2];
  dx[1] = x[3];
  dx[2] = ddx;
  dx[3] = ddtheta;
}
""",
    },
    "double_pendulum": {
        "python": """import numpy as np
import ct

dyn = ct.compile_ode(
    nx=4, nu=2,
    body=\"\"\"
      auto m1=1.0, m2=1.0, l1=0.5, l2=0.5, lc1=0.25, lc2=0.25, I1=0.025, I2=0.025, g=9.81;
      auto q1=x[0], q2=x[1], dq1=x[2], dq2=x[3], c2=cos(q2), s2=sin(q2);
      auto M11 = I1 + I2 + m1*lc1*lc1 + m2*(l1*l1 + lc2*lc2 + 2.0*l1*lc2*c2);
      auto M12 = I2 + m2*(lc2*lc2 + l1*lc2*c2);
      auto M22 = I2 + m2*lc2*lc2;
      auto h = -m2*l1*lc2*s2;
      auto rhs1 = u[0] - 0.08*dq1 - h*dq2*(2.0*dq1+dq2) - ((m1*lc1+m2*l1)*g*sin(q1) + m2*lc2*g*sin(q1+q2));
      auto rhs2 = u[1] - 0.08*dq2 + h*dq1*dq1 - m2*lc2*g*sin(q1+q2);
      auto det = M11*M22 - M12*M12;
      dx[0] = dq1; dx[1] = dq2;
      dx[2] = (M22*rhs1 - M12*rhs2) / det;
      dx[3] = (-M12*rhs1 + M11*rhs2) / det;
    \"\"\",
    auto_jacobian=True,
).as_discrete_dynamics(dt=0.02, substeps=2)
""",
        "cpp": """#include "ct/ct.hpp"
#include "ct/models/double_pendulum.hpp"
// Instantiate ct::models::DoublePendulum and pass to ct::RK4Integrator + ct::GnmsMPC.
""",
    },
    "panda_mpc": {
        "python": """import numpy as np
import ct

pin = ct.PinocchioDynamics.from_urdf(ct.models.urdf_path("panda"))
dyn = pin.as_discrete_dynamics(0.02, substeps=1, use_semi_implicit=True)
q0 = np.array([0.0, -0.55, 0.0, -2.15, 0.0, 1.60, 0.785])
p_goal, _ = pin.frame_pose(q0, pin.frame_id("ee_frame"))
cost = ct.CostModel.composite(pin.nx, pin.nu)
ts = pin.create_task_space_position_cost("ee_frame", np.eye(3) * 1600.0, p_goal + np.array([0.1, 0.1, 0.0]))
cost.add_stage_term(ts)
cost.add_terminal_term(ts)
mpc = ct.MPC(dyn, cost, horizon=20, dt=0.02, options=ct.MPC.default_options())
mpc.set_input_bounds(-pin.effort_limits(), pin.effort_limits())
x0 = np.zeros(pin.nx); x0[:pin.nu] = q0
u0, res = mpc.step(0.0, x0)
""",
        "cpp": """#include "ct/ct.hpp"
#include "ct/models/models.hpp"
#include "ct/pinocchio.hpp"
// Load ct::models::UrdfPath("panda"), create TaskSpacePositionCost + CreateGravityCompCost, run ct::MPC or ct::GnmsMPC.
""",
    },
    "ekf_diff_drive": {
        "python": """import numpy as np
import ct

# Augmented state x = [px, py, theta, b, sL, sR] with zero parameter derivatives:
aug = ct.compile_ode(
    nx=6, nu=2,
    body=\"\"\"
      auto vL = x[4] * 0.1 * u[0];
      auto vR = x[5] * 0.1 * u[1];
      dx[0] = 0.5 * (vL + vR) * cos(x[2]);
      dx[1] = 0.5 * (vL + vR) * sin(x[2]);
      dx[2] = (vR - vL) / x[3];
      dx[3] = 0.0; dx[4] = 0.0; dx[5] = 0.0;
    \"\"\",
    auto_jacobian=True,
).as_discrete_dynamics(0.02, substeps=2)
""",
        "cpp": """#include "ct/ct.hpp"
// Use ct::ExtendedKalmanFilter with augmented state [px, py, theta, b, sL, sR]; see ct/examples/ekf_diff_drive.cpp.
""",
    },
    "dob_stiction": {
        "python": """import numpy as np
import ct

# Configure linear model (Ad, Bd) + ct.DisturbanceObserver(DisturbanceMode.InputDisturbance)
# Call dob.predict(t, u), dob.update(t, y), and compensate u = u_nom - dob.disturbance.
""",
        "cpp": """#include "ct/ct.hpp"
// Configure ct::DisturbanceObserver with Mode::kInputDisturbance; see ct/examples/dob_stiction_robot.cpp.
""",
    },
}


def _tool_codegen_template(args: dict[str, Any]) -> dict[str, Any]:
    """Return verified Python compile_ode or C++20 MakeAutoDiffOde boilerplate."""
    system = str(args.get("system", "pendulum")).lower()
    language = str(args.get("language", "python")).lower()
    if system not in TEMPLATES:
        raise ValueError(f"Unsupported system '{system}'. Choose from: {list(TEMPLATES)}")
    if language not in ("python", "cpp"):
        raise ValueError("language must be 'python' or 'cpp'")
    return {
        "system": system,
        "language": language,
        "code": TEMPLATES[system][language],
        "notes": [
            "Inside auto_jacobian=True, always use unqualified sin/cos/sqrt and `auto` temporaries.",
            "Remember CostModel::Quadratic puts Qf 3rd while CostTerm::Quadratic puts Qf 6th.",
        ],
    }


TOOLS: list[dict[str, Any]] = [
    {
        "name": "ct_inspect_env",
        "description": "Inspect available Control Toolbox runtime components, feature flags (HAS_MUJOCO, HAS_IPOPT, HAS_PINOCCHIO), ct-solve binary, and ct_models asset directory.",
        "inputSchema": {
            "type": "object",
            "properties": {},
            "additionalProperties": False,
        },
    },
    {
        "name": "ct_list_models",
        "description": "List bundled Control Toolbox robot/dynamical asset models (URDF/MJCF paths, joints, DOF counts, operational frames, and effort limits) and open the Control Toolbox Workbench.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "name": {
                    "type": "string",
                    "description": "Optional exact model name filter (e.g. 'double_pendulum', 'panda', 'anymal_c').",
                }
            },
            "additionalProperties": False,
        },
        "_meta": {
            "ui": {"resourceUri": VIEWER_URI, "visibility": ["model", "app"]},
            "com.google.antigravity/ui": {
                "entrypoints": [
                    {"type": "aux_pane", "title": "CT Workbench", "hideFloatingComposer": True},
                    {"type": "global", "title": "Control Toolbox"}
                ]
            },
        },
    },
    {
        "name": "ct_solve_lqr",
        "description": "Solve continuous LQR or discrete DLQR algebraic Riccati equations via Control Toolbox.",
        "inputSchema": {
            "type": "object",
            "required": ["mode", "A", "B", "Q", "R"],
            "properties": {
                "mode": {"type": "string", "enum": ["lqr", "dlqr"]},
                "A": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "B": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "Q": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "R": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "N": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "ct_solve_lqoc",
        "description": "Solve a finite-horizon linear-quadratic optimal control problem with optional input/state box bounds via ct-solve or Python ct.",
        "inputSchema": {
            "type": "object",
            "required": ["horizon", "A", "B", "Q", "R"],
            "properties": {
                "horizon": {"type": "integer", "minimum": 1, "maximum": 10000},
                "A": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "B": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "Q": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "R": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "Qf": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "q": {"type": "array", "items": {"type": "number"}},
                "qN": {"type": "array", "items": {"type": "number"}},
                "r": {"type": "array", "items": {"type": "number"}},
                "b": {"type": "array", "items": {"type": "number"}},
                "P": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "u_lb": {"type": "array", "items": {"type": "number"}},
                "u_ub": {"type": "array", "items": {"type": "number"}},
                "x_lb": {"type": "array", "items": {"type": "number"}},
                "x_ub": {"type": "array", "items": {"type": "number"}},
            },
            "additionalProperties": False,
        },
        "_meta": {
            "ui": {"resourceUri": VIEWER_URI, "visibility": ["model", "app"]},
        },
    },
    {
        "name": "ct_validate_ode",
        "description": "Compile a C/C++ ODE snippet via ct.compile_ode(auto_jacobian=True) and verify dual-number Jacobians against centered finite differences.",
        "inputSchema": {
            "type": "object",
            "required": ["nx", "nu", "body"],
            "properties": {
                "nx": {"type": "integer", "minimum": 1, "maximum": 64},
                "nu": {"type": "integer", "minimum": 1, "maximum": 64},
                "body": {"type": "string"},
                "integrator": {
                    "type": "string",
                    "enum": ["rk4", "semi_implicit", "implicit", "ode45"],
                    "default": "rk4",
                },
                "dt": {"type": "number", "default": 0.02},
                "substeps": {"type": "integer", "minimum": 1, "maximum": 1000, "default": 1},
                "t": {"type": "number", "default": 0.0},
                "x": {"type": "array", "items": {"type": "number"}},
                "u": {"type": "array", "items": {"type": "number"}},
                "preamble": {"type": "string", "default": ""},
                "nq": {"type": "integer", "minimum": 1},
                "velocity_is_qdot": {"type": "boolean", "default": False},
                "fd_tol": {"type": "number", "default": 1e-4},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "ct_solve_gnms",
        "description": "Solve a nonlinear finite-horizon optimal control problem with ct.compile_ode + ct.GNMS (Funnel+SOC) and optional state/input box bounds.",
        "inputSchema": {
            "type": "object",
            "required": ["nx", "nu", "body", "horizon", "dt", "x0", "Q", "R"],
            "properties": {
                "nx": {"type": "integer", "minimum": 1, "maximum": 64},
                "nu": {"type": "integer", "minimum": 1, "maximum": 64},
                "body": {"type": "string"},
                "integrator": {
                    "type": "string",
                    "enum": ["rk4", "semi_implicit", "implicit", "ode45"],
                    "default": "rk4",
                },
                "substeps": {"type": "integer", "minimum": 1, "maximum": 1000, "default": 1},
                "preamble": {"type": "string", "default": ""},
                "nq": {"type": "integer", "minimum": 1},
                "velocity_is_qdot": {"type": "boolean", "default": False},
                "horizon": {"type": "integer", "minimum": 1, "maximum": 2000},
                "dt": {"type": "number"},
                "x0": {"type": "array", "items": {"type": "number"}},
                "Q": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "R": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "Qf": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "x_ref": {"type": "array", "items": {"type": "number"}},
                "u_ref": {"type": "array", "items": {"type": "number"}},
                "u_lb": {"type": "array", "items": {"type": "number"}},
                "u_ub": {"type": "array", "items": {"type": "number"}},
                "x_lb": {"type": "array", "items": {"type": "number"}},
                "x_ub": {"type": "array", "items": {"type": "number"}},
                "mode": {"type": "string", "enum": ["offline", "mpc", "mpc_rti"], "default": "offline"},
                "max_iterations": {"type": "integer", "minimum": 1, "maximum": 1000},
                "num_threads": {"type": "integer", "minimum": 1, "maximum": 16, "default": 1},
                "viz_spec": {
                    "type": "object",
                    "description": (
                        "Optional UI labeling & flow-graph spec for non-robot ODEs: "
                        "{title?, state_labels?: string[], input_labels?: string[], "
                        "nodes?: [{id, label, kind?: 'source'|'storage'|'sink', state_idx?, input_idx?, unit?, bounds?: [min,max], subtitle?}], "
                        "ports?: [{id?, from, to, expr, unit?, label?}]}. "
                        "Port expr uses x[i], u[i], arithmetic, and pure math functions."
                    ),
                    "additionalProperties": True,
                },
            },
            "additionalProperties": False,
        },
        "_meta": {
            "ui": {"resourceUri": VIEWER_URI, "visibility": ["model", "app"]},
        },
    },
    {
        "name": "ct_solve_ilqr",
        "description": "Solve a nonlinear finite-horizon optimal control problem with ct.compile_ode + ct.ILQR (single-shooting DDP) and optional state/input box bounds.",
        "inputSchema": {
            "type": "object",
            "required": ["nx", "nu", "body", "horizon", "dt", "x0", "Q", "R"],
            "properties": {
                "nx": {"type": "integer", "minimum": 1, "maximum": 64},
                "nu": {"type": "integer", "minimum": 1, "maximum": 64},
                "body": {"type": "string"},
                "integrator": {
                    "type": "string",
                    "enum": ["rk4", "semi_implicit", "implicit", "ode45"],
                    "default": "rk4",
                },
                "substeps": {"type": "integer", "minimum": 1, "maximum": 1000, "default": 1},
                "preamble": {"type": "string", "default": ""},
                "nq": {"type": "integer", "minimum": 1},
                "velocity_is_qdot": {"type": "boolean", "default": False},
                "horizon": {"type": "integer", "minimum": 1, "maximum": 2000},
                "dt": {"type": "number"},
                "x0": {"type": "array", "items": {"type": "number"}},
                "Q": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "R": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "Qf": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "x_ref": {"type": "array", "items": {"type": "number"}},
                "u_ref": {"type": "array", "items": {"type": "number"}},
                "u_lb": {"type": "array", "items": {"type": "number"}},
                "u_ub": {"type": "array", "items": {"type": "number"}},
                "x_lb": {"type": "array", "items": {"type": "number"}},
                "x_ub": {"type": "array", "items": {"type": "number"}},
                "max_iterations": {"type": "integer", "minimum": 1, "maximum": 1000},
                "viz_spec": {
                    "type": "object",
                    "description": (
                        "Optional UI labeling & flow-graph spec for non-robot ODEs: "
                        "{title?, state_labels?: string[], input_labels?: string[], "
                        "nodes?: [{id, label, kind?: 'source'|'storage'|'sink', state_idx?, input_idx?, unit?, bounds?: [min,max], subtitle?}], "
                        "ports?: [{id?, from, to, expr, unit?, label?}]}. "
                        "Port expr uses x[i], u[i], arithmetic, and pure math functions."
                    ),
                    "additionalProperties": True,
                },
            },
            "additionalProperties": False,
        },
        "_meta": {
            "ui": {"resourceUri": VIEWER_URI, "visibility": ["model", "app"]},
        },
    },
    {
        "name": "ct_solve_dms",
        "description": "Solve a nonlinear finite-horizon optimal control problem with ct.compile_ode + IPOPT DmsSolver and optional state/input box bounds.",
        "inputSchema": {
            "type": "object",
            "required": ["nx", "nu", "body", "horizon", "dt", "x0", "Q", "R"],
            "properties": {
                "nx": {"type": "integer", "minimum": 1, "maximum": 64},
                "nu": {"type": "integer", "minimum": 1, "maximum": 64},
                "body": {"type": "string"},
                "integrator": {
                    "type": "string",
                    "enum": ["rk4", "semi_implicit", "implicit", "ode45"],
                    "default": "rk4",
                },
                "substeps": {"type": "integer", "minimum": 1, "maximum": 1000, "default": 1},
                "preamble": {"type": "string", "default": ""},
                "nq": {"type": "integer", "minimum": 1},
                "velocity_is_qdot": {"type": "boolean", "default": False},
                "horizon": {"type": "integer", "minimum": 1, "maximum": 2000},
                "dt": {"type": "number"},
                "x0": {"type": "array", "items": {"type": "number"}},
                "Q": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "R": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "Qf": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
                "x_ref": {"type": "array", "items": {"type": "number"}},
                "u_ref": {"type": "array", "items": {"type": "number"}},
                "u_lb": {"type": "array", "items": {"type": "number"}},
                "u_ub": {"type": "array", "items": {"type": "number"}},
                "x_lb": {"type": "array", "items": {"type": "number"}},
                "x_ub": {"type": "array", "items": {"type": "number"}},
                "hessian_mode": {"type": "string", "enum": ["exact", "lbfgs"], "default": "exact"},
                "max_iterations": {"type": "integer", "minimum": 1, "maximum": 2000},
                "viz_spec": {
                    "type": "object",
                    "description": (
                        "Optional UI labeling & flow-graph spec for non-robot ODEs: "
                        "{title?, state_labels?: string[], input_labels?: string[], "
                        "nodes?: [{id, label, kind?: 'source'|'storage'|'sink', state_idx?, input_idx?, unit?, bounds?: [min,max], subtitle?}], "
                        "ports?: [{id?, from, to, expr, unit?, label?}]}. "
                        "Port expr uses x[i], u[i], arithmetic, and pure math functions."
                    ),
                    "additionalProperties": True,
                },
            },
            "additionalProperties": False,
        },
        "_meta": {
            "ui": {"resourceUri": VIEWER_URI, "visibility": ["model", "app"]},
        },
    },
    {
        "name": "ct_codegen_template",
        "description": "Return a verified zero-GIL Python compile_ode or C++20 MakeAutoDiffOde starter template.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "system": {
                    "type": "string",
                    "enum": ["pendulum", "cartpole", "double_pendulum", "panda_mpc", "ekf_diff_drive", "dob_stiction"],
                    "default": "pendulum",
                },
                "language": {"type": "string", "enum": ["python", "cpp"], "default": "python"},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "ct_solve_robot",
        "description": "Solve a finite-horizon OCP or closed-loop MPC rollout on a ct_models robot (panda, humanoid_dual_arm, double_pendulum, pendulum, point_mass) with 3D/2D link kinematics and interactive workbench playback.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "robot": {
                    "type": "string",
                    "enum": ["panda", "humanoid_dual_arm", "double_pendulum", "pendulum", "point_mass"],
                    "default": "panda",
                },
                "solver": {
                    "type": "string",
                    "enum": ["ilqr_mpc", "gnms_mpc", "ilqr", "gnms"],
                    "default": "ilqr_mpc",
                },
                "horizon": {"type": "integer", "minimum": 5, "maximum": 80, "default": 20},
                "dt": {"type": "number", "default": 0.02},
                "sim_steps": {"type": "integer", "minimum": 1, "maximum": 300, "default": 40},
                "target": {"type": "array", "items": {"type": "number"}},
                "use_gravity_comp": {"type": "boolean", "default": True},
                "weights": {
                    "type": "object",
                    "properties": {
                        "w_pos": {"type": "number"},
                        "w_ori": {"type": "number"},
                        "w_q": {"type": "number"},
                        "w_dq": {"type": "number"},
                        "w_tau": {"type": "number"},
                        "qf_scale": {"type": "number"},
                    },
                },
            },
            "additionalProperties": False,
        },
        "_meta": {
            "ui": {"resourceUri": VIEWER_URI, "visibility": ["model", "app"]},
        },
    },
    {
        "name": "ct_run_estimation",
        "description": "Run a Control Toolbox ExtendedKalmanFilter (diff-drive wheel-slip calibration) or DisturbanceObserver (Stribeck stiction rejection) experiment and plot state/disturbance estimates.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "preset": {
                    "type": "string",
                    "enum": ["ekf_diff_drive", "dob_stiction"],
                    "default": "ekf_diff_drive",
                },
                "steps": {"type": "integer", "minimum": 40, "maximum": 1600},
                "dt": {"type": "number"},
                "q_scale": {"type": "number", "default": 1.0},
                "q_d_scale": {"type": "number", "default": 1.0},
                "r_scale": {"type": "number", "default": 1.0},
                "forgetting_factor": {"type": "number", "default": 0.999},
            },
            "additionalProperties": False,
        },
        "_meta": {
            "ui": {"resourceUri": VIEWER_URI, "visibility": ["model", "app"]},
        },
    },
    {
        "name": "ct_app_sim_init",
        "description": "Initialize or reset an interactive MPC Lab simulation session (app-only).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "robot": {"type": "string", "default": "panda"},
                "solver": {"type": "string", "default": "ilqr"},
                "horizon": {"type": "integer", "default": 20},
                "dt": {"type": "number", "default": 0.02},
                "use_gravity_comp": {"type": "boolean", "default": True},
                "target": {"type": "array", "items": {"type": "number"}},
                "weights": {"type": "object"},
            },
        },
        "_meta": {"ui": {"visibility": ["app"]}},
    },
    {
        "name": "ct_app_sim_step",
        "description": "Step an active MPC Lab simulation session with optional live target/weight updates (app-only).",
        "inputSchema": {
            "type": "object",
            "required": ["session_id"],
            "properties": {
                "session_id": {"type": "string"},
                "steps": {"type": "integer", "default": 1},
                "target": {"type": "array", "items": {"type": "number"}},
                "weights": {"type": "object"},
                "preset": {"type": "string"},
                "solver": {"type": "string"},
                "use_gravity_comp": {"type": "boolean"},
                "reset": {"type": "boolean"},
            },
        },
        "_meta": {"ui": {"visibility": ["app"]}},
    },
    {
        "name": "ct_app_export_code",
        "description": "Export runnable Python or C++20 code for tuned UI workbench parameters (app-only).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "kind": {"type": "string", "default": "robot_mpc"},
                "language": {"type": "string", "enum": ["python", "cpp"], "default": "python"},
                "config": {"type": "object"},
            },
        },
        "_meta": {"ui": {"visibility": ["app"]}},
    },
]

def _tool_solve_robot(args: dict[str, Any]) -> dict[str, Any]:
    return _wb.tool_solve_robot(args, _ct, _np, _find_assets_dir())


def _tool_run_estimation(args: dict[str, Any]) -> dict[str, Any]:
    return _wb.tool_run_estimation(args, _ct, _np)


def _tool_app_sim_init(args: dict[str, Any]) -> dict[str, Any]:
    return _wb.tool_app_sim_init(args, _ct, _np, _find_assets_dir())


def _tool_app_sim_step(args: dict[str, Any]) -> dict[str, Any]:
    return _wb.tool_app_sim_step(args)


def _tool_app_export_code(args: dict[str, Any]) -> dict[str, Any]:
    return _wb.tool_app_export_code(args)


HANDLERS = {
    "ct_inspect_env": _tool_inspect_env,
    "ct_list_models": _tool_list_models,
    "ct_solve_lqr": _tool_solve_lqr,
    "ct_solve_lqoc": _tool_solve_lqoc,
    "ct_validate_ode": _tool_validate_ode,
    "ct_solve_gnms": _tool_solve_gnms,
    "ct_solve_ilqr": _tool_solve_ilqr,
    "ct_solve_dms": _tool_solve_dms,
    "ct_codegen_template": _tool_codegen_template,
    "ct_solve_robot": _tool_solve_robot,
    "ct_run_estimation": _tool_run_estimation,
    "ct_app_sim_init": _tool_app_sim_init,
    "ct_app_sim_step": _tool_app_sim_step,
    "ct_app_export_code": _tool_app_export_code,
}


def _send_response(msg: dict[str, Any]) -> None:
    """Write one newline-delimited JSON-RPC frame to stdout."""
    sys.stdout.write(json.dumps(msg, separators=(",", ":")) + "\n")
    sys.stdout.flush()


def _structured_content(name: str, data: dict[str, Any], args: dict[str, Any]) -> dict[str, Any] | None:
    """Build structuredContent payloads for MCP App tools."""
    if name == "ct_list_models":
        return {"kind": "models", **data}
    if name in ("ct_solve_robot", "ct_run_estimation"):
        return data
    if name in ("ct_solve_lqoc", "ct_solve_gnms", "ct_solve_ilqr", "ct_solve_dms"):
        kind = (
            "lqoc" if name == "ct_solve_lqoc"
            else ("dms" if name == "ct_solve_dms" else ("ilqr" if name == "ct_solve_ilqr" else "gnms"))
        )
        out: dict[str, Any] = {
            "kind": kind,
            **data,
            "horizon": args.get("horizon"),
            "dt": args.get("dt"),
            "u_lb": args.get("u_lb"),
            "u_ub": args.get("u_ub"),
            "x_lb": args.get("x_lb"),
            "x_ub": args.get("x_ub"),
            "solve_args": args,
        }
        _wb.attach_viz_spec(out, args)
        return out
    return None


def _handle_request(req: dict[str, Any]) -> dict[str, Any] | None:
    """Dispatch a single JSON-RPC request; return None for notifications."""
    method = req.get("method")
    req_id = req.get("id")
    params = req.get("params") or {}

    if req_id is None:
        return None

    if method == "initialize":
        proto = params.get("protocolVersion") or "2024-11-05"
        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {
                "protocolVersion": proto,
                "capabilities": {
                    "tools": {"listChanged": False},
                    "resources": {"listChanged": False},
                },
                "serverInfo": {"name": "control-toolbox-mcp", "version": "0.2.0"},
            },
        }
    if method == "ping":
        return {"jsonrpc": "2.0", "id": req_id, "result": {}}
    if method == "tools/list":
        return {"jsonrpc": "2.0", "id": req_id, "result": {"tools": TOOLS}}
    if method == "resources/list":
        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {
                "resources": [
                    {
                        "uri": VIEWER_URI,
                        "name": "Control Toolbox Viewer",
                        "description": "Interactive trajectory, bounds, and robot model inspector UI",
                        "mimeType": VIEWER_MIME,
                        "_meta": {"ui": {"prefersBorder": True}},
                    }
                ]
            },
        }
    if method == "resources/read":
        uri = params.get("uri")
        if uri != VIEWER_URI:
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": -32602, "message": f"Unknown resource URI: {uri}"},
            }
        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {
                "contents": [
                    {
                        "uri": VIEWER_URI,
                        "mimeType": VIEWER_MIME,
                        "text": _load_viewer_html(),
                        "_meta": {"ui": {"prefersBorder": True}},
                    }
                ]
            },
        }
    if method == "tools/call":
        name = params.get("name")
        args = params.get("arguments") or {}
        if name not in HANDLERS:
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": -32602, "message": f"Unknown tool: {name}"},
            }
        try:
            data = HANDLERS[name](args)
            res_obj: dict[str, Any] = {
                "content": [{"type": "text", "text": json.dumps(data, indent=2)}],
                "isError": False,
            }
            structured = _structured_content(name, data, args)
            if structured is not None:
                res_obj["structuredContent"] = structured
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": res_obj,
            }
        except Exception as exc:
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {
                    "content": [{"type": "text", "text": f"Error: {exc}"}],
                    "isError": True,
                },
            }

    return {
        "jsonrpc": "2.0",
        "id": req_id,
        "error": {"code": -32601, "message": f"Method not found: {method}"},
    }


def main() -> int:
    """Run MCP stdio JSON-RPC loop until EOF."""
    for raw_line in sys.stdin:
        line = raw_line.strip()
        if not line:
            continue
        try:
            req = json.loads(line)
        except json.JSONDecodeError as exc:
            _send_response(
                {
                    "jsonrpc": "2.0",
                    "id": None,
                    "error": {"code": -32700, "message": f"Parse error: {exc}"},
                }
            )
            continue
        resp = _handle_request(req)
        if resp is not None:
            _send_response(resp)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
