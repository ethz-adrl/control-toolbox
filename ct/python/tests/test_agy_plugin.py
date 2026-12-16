"""Tests for the Antigravity Control Toolbox plugin and its MCP stdio server."""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
PLUGIN_DIR = REPO_ROOT / ".agents" / "plugins" / "control-toolbox"
SERVER_PY = PLUGIN_DIR / "mcp" / "server.py"
LAUNCH_PY = PLUGIN_DIR / "mcp" / "launch.py"

ALLOWED_MANIFEST_KEYS = {
    "name",
    "description",
    "logo",
    "suggestedPrompts",
    "displayName",
    "version",
    "author",
    "homepage",
    "repository",
    "disabled",
}


def _rpc_session(
    requests: list[dict],
    env_overrides: dict[str, str] | None = None,
    *,
    entrypoint: Path = SERVER_PY,
    python_exe: str = sys.executable,
) -> list[dict]:
    """Run an interactive stdio JSON-RPC session against mcp/server.py or mcp/launch.py."""
    env = os.environ.copy()
    if env_overrides:
        env.update(env_overrides)
    proc = subprocess.run(
        [python_exe, str(entrypoint)],
        cwd=str(PLUGIN_DIR),
        input="\n".join(json.dumps(r) for r in requests) + "\n",
        text=True,
        capture_output=True,
        timeout=30,
        env=env,
        check=True,
    )
    assert proc.stderr == ""
    return [json.loads(line) for line in proc.stdout.strip().splitlines()]


def test_plugin_manifest_and_portability() -> None:
    """Validate plugin.json, mcp_config.json, SKILL.md parity, rules, and zero hardcoded paths."""
    manifest = json.loads((PLUGIN_DIR / "plugin.json").read_text())
    assert manifest["name"] == "control-toolbox"
    assert set(manifest).issubset(ALLOWED_MANIFEST_KEYS)
    assert isinstance(manifest["suggestedPrompts"], list)
    assert 1 <= len(manifest["suggestedPrompts"]) <= 3
    logo_path = PLUGIN_DIR / manifest["logo"]
    assert logo_path.is_file() and logo_path.suffix == ".svg"

    mcp_raw = (PLUGIN_DIR / "mcp_config.json").read_text()
    assert "/Users/" not in mcp_raw and "/home/" not in mcp_raw
    mcp_cfg = json.loads(mcp_raw)
    srv = mcp_cfg["mcpServers"]["control-toolbox-mcp"]
    assert srv["command"] == "python3"
    assert srv["args"] == ["mcp/launch.py"]
    assert (PLUGIN_DIR / srv["args"][0]).is_file()
    assert LAUNCH_PY.is_file() and SERVER_PY.is_file()

    plugin_skill = (PLUGIN_DIR / "skills" / "control-toolbox" / "SKILL.md").read_text()
    repo_skill = (REPO_ROOT / "skills" / "control-toolbox" / "SKILL.md").read_text()
    assert plugin_skill.startswith("---\nname: control-toolbox\ndescription:")
    assert plugin_skill == repo_skill

    rules_text = (PLUGIN_DIR / "rules" / "AGENTS.md").read_text()
    assert "CostModel::Quadratic" in rules_text
    assert "/Users/" not in rules_text and "/home/" not in rules_text

    for skill_name in ("control-toolbox", "ct-estimation", "ct-robotics-models", "ct-rt-audit"):
        s_text = (PLUGIN_DIR / "skills" / skill_name / "SKILL.md").read_text(encoding="utf-8")
        assert s_text.startswith(f"---\nname: {skill_name}\ndescription:")
        assert "/Users/" not in s_text and "/home/" not in s_text

    viewer_html = (PLUGIN_DIR / "ui" / "viewer.html").read_text(encoding="utf-8")
    assert "ui/initialize" in viewer_html and "ui/notifications/tool-result" in viewer_html
    assert 'src="http' not in viewer_html and 'href="http' not in viewer_html


def test_mcp_handshake_and_offline_tools() -> None:
    """Verify initialize, resources, tools/list _meta, ct_inspect_env, ct_list_models, and codegen."""
    responses = _rpc_session([
        {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
        {"jsonrpc": "2.0", "method": "notifications/initialized"},
        {"jsonrpc": "2.0", "id": 2, "method": "ping"},
        {"jsonrpc": "2.0", "id": 3, "method": "tools/list"},
        {"jsonrpc": "2.0", "id": 9, "method": "resources/list"},
        {"jsonrpc": "2.0", "id": 10, "method": "resources/read", "params": {"uri": "ui://control-toolbox/viewer.html"}},
        {"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "ct_inspect_env", "arguments": {}}},
        {"jsonrpc": "2.0", "id": 5, "method": "tools/call", "params": {"name": "ct_list_models", "arguments": {}}},
        {"jsonrpc": "2.0", "id": 6, "method": "tools/call", "params": {"name": "ct_codegen_template", "arguments": {"system": "cartpole", "language": "python"}}},
        {"jsonrpc": "2.0", "id": 7, "method": "tools/call", "params": {"name": "ct_list_models", "arguments": {"name": "nonexistent_robot"}}},
        {"jsonrpc": "2.0", "id": 8, "method": "unknown/method"},
    ])
    by_id = {r["id"]: r for r in responses}
    assert by_id[1]["result"]["serverInfo"]["name"] == "control-toolbox-mcp"
    assert "resources" in by_id[1]["result"]["capabilities"]
    assert by_id[2]["result"] == {}

    tool_names = [t["name"] for t in by_id[3]["result"]["tools"]]
    assert tool_names == [
        "ct_inspect_env",
        "ct_list_models",
        "ct_solve_lqr",
        "ct_solve_lqoc",
        "ct_validate_ode",
        "ct_solve_gnms",
        "ct_solve_ilqr",
        "ct_solve_dms",
        "ct_codegen_template",
        "ct_solve_robot",
        "ct_run_estimation",
        "ct_app_sim_init",
        "ct_app_sim_step",
        "ct_app_export_code",
    ]
    tools_by_name = {t["name"]: t for t in by_id[3]["result"]["tools"]}
    for ui_tool in (
        "ct_list_models",
        "ct_solve_lqoc",
        "ct_solve_gnms",
        "ct_solve_ilqr",
        "ct_solve_dms",
        "ct_solve_robot",
        "ct_run_estimation",
    ):
        assert tools_by_name[ui_tool]["_meta"]["ui"]["resourceUri"] == "ui://control-toolbox/viewer.html"
        assert tools_by_name[ui_tool]["_meta"]["ui"]["visibility"] == ["model", "app"]
    for app_only in ("ct_app_sim_init", "ct_app_sim_step", "ct_app_export_code"):
        assert tools_by_name[app_only]["_meta"]["ui"]["visibility"] == ["app"]
    entrypoints = tools_by_name["ct_list_models"]["_meta"]["com.google.antigravity/ui"]["entrypoints"]
    assert entrypoints[0]["type"] == "aux_pane"
    assert entrypoints[0]["hideFloatingComposer"] is True
    assert entrypoints[1]["type"] == "global"

    res_list = by_id[9]["result"]["resources"]
    assert res_list[0]["uri"] == "ui://control-toolbox/viewer.html"
    assert res_list[0]["mimeType"] == "text/html;profile=mcp-app"
    res_read = by_id[10]["result"]["contents"][0]
    assert res_read["mimeType"] == "text/html;profile=mcp-app"
    assert "<title>Control Toolbox Viewer</title>" in res_read["text"]
    assert len(res_read["text"].encode("utf-8")) < 10 * 1024 * 1024

    env_info = json.loads(by_id[4]["result"]["content"][0]["text"])
    assert Path(env_info["repo_root"]) == REPO_ROOT
    assert Path(env_info["assets_dir"]).is_dir()

    models_info = json.loads(by_id[5]["result"]["content"][0]["text"])
    names = {m["name"] for m in models_info["models"]}
    assert {"pendulum", "double_pendulum", "panda", "anymal_c"}.issubset(names)
    assert by_id[5]["result"]["structuredContent"]["kind"] == "models"
    assert len(by_id[5]["result"]["structuredContent"]["models"]) == len(models_info["models"])

    tmpl = json.loads(by_id[6]["result"]["content"][0]["text"])
    assert "ct.compile_ode" in tmpl["code"]

    assert by_id[7]["result"]["isError"] is True
    assert by_id[8]["error"]["code"] == -32601


def test_mcp_solvers_lqr_and_lqoc() -> None:
    """Exercise ct_solve_lqr and ct_solve_lqoc through the running MCP server."""
    responses = _rpc_session([
        {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
        {"jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": {"name": "ct_solve_lqr", "arguments": {"mode": "dlqr", "A": [[1.0, 0.05], [0.0, 1.0]], "B": [[0.00125], [0.05]], "Q": [[10.0, 0.0], [0.0, 1.0]], "R": [[0.1]]}}},
        {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "ct_solve_lqoc", "arguments": {"horizon": 5, "A": [[1.0, 0.1], [0.0, 1.0]], "B": [[0.0], [0.1]], "Q": [[2.0, 0.0], [0.0, 0.5]], "R": [[0.1]], "qN": [-2.0, 0.0], "u_lb": [-5.0], "u_ub": [5.0]}}},
    ])
    by_id = {r["id"]: r for r in responses}
    lqr_res = json.loads(by_id[2]["result"]["content"][0]["text"])
    assert lqr_res["converged"] is True
    assert lqr_res["backend"] in ("ct-solve", "ct.python")
    assert len(lqr_res["K"]) == 1 and len(lqr_res["K"][0]) == 2

    lqoc_res = json.loads(by_id[3]["result"]["content"][0]["text"])
    assert lqoc_res["converged"] is True
    assert lqoc_res["backend"] in ("ct-solve", "ct.python")
    assert len(lqoc_res["dx"]) == 6 and len(lqoc_res["du"]) == 5


def test_mcp_python_fallback_without_ct_solve() -> None:
    """Ensure LQR and LQOC tools still work cleanly via Python ct when ct-solve is unavailable."""
    ct = pytest.importorskip("ct")
    assert hasattr(ct, "LQOCSolver")

    import importlib.util

    spec = importlib.util.spec_from_file_location("ct_mcp_srv", SERVER_PY)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    orig_finder = mod._find_ct_solve
    try:
        mod._find_ct_solve = lambda: None
        lqr_out = mod._tool_solve_lqr({
            "mode": "dlqr",
            "A": [[1.0, 0.05], [0.0, 1.0]],
            "B": [[0.00125], [0.05]],
            "Q": [[10.0, 0.0], [0.0, 1.0]],
            "R": [[0.1]],
        })
        assert lqr_out["backend"] == "ct.python" and lqr_out["converged"] is True

        lqoc_out = mod._tool_solve_lqoc({
            "horizon": 4,
            "A": [[1.0, 0.1], [0.0, 1.0]],
            "B": [[0.0], [0.1]],
            "Q": [[2.0, 0.0], [0.0, 0.5]],
            "R": [[0.1]],
            "qN": [-2.0, 0.0],
            "u_lb": [-5.0],
            "u_ub": [5.0],
        })
        assert lqoc_out["backend"] == "ct.python" and lqoc_out["converged"] is True
        assert len(lqoc_out["dx"]) == 5 and len(lqoc_out["du"]) == 4
    finally:
        mod._find_ct_solve = orig_finder


def test_launcher_autodetects_repo_venv_and_override(tmp_path: Path) -> None:
    """Verify mcp/launch.py re-execs into a discovered repo .venv or CT_PYTHON."""
    fake_venv = tmp_path / ".venv" / "bin"
    fake_venv.mkdir(parents=True)
    fake_site = tmp_path / ".venv" / "site"
    fake_site.mkdir(parents=True)
    (fake_site / "ct.py").write_text("HAS_IPOPT = False\nHAS_MUJOCO = False\nHAS_PINOCCHIO = False\n")

    wrapper = fake_venv / "python3"
    wrapper.write_text(
        f"#!/bin/sh\nPYTHONPATH={fake_site} exec {sys.executable} \"$@\"\n"
    )
    wrapper.chmod(0o755)

    # Launch using system python3 (or an interpreter without ct via empty PYTHONPATH),
    # pointing CT_REPO_ROOT to tmp_path so launch.py picks tmp_path/.venv/bin/python3.
    env = {
        "CT_REPO_ROOT": str(tmp_path),
        "CT_PYTHON": "",
        "VIRTUAL_ENV": "",
        "_CT_MCP_LAUNCHED": "",
    }
    responses = _rpc_session(
        [
            {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
            {"jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": {"name": "ct_inspect_env", "arguments": {}}},
        ],
        env_overrides=env,
        entrypoint=LAUNCH_PY,
        python_exe="/usr/bin/python3" if Path("/usr/bin/python3").exists() else sys.executable,
    )
    by_id = {r["id"]: r for r in responses}
    env_info = json.loads(by_id[2]["result"]["content"][0]["text"])
    assert env_info["python_module_available"] is True
    assert Path(env_info["python_module_path"]).resolve() == (fake_site / "ct.py").resolve()


def test_mcp_validate_ode_and_solve_gnms() -> None:
    """Exercise ct_validate_ode, ct_solve_gnms, and generated pendulum template."""
    pytest.importorskip("ct")
    responses = _rpc_session(
        [
            {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
            {
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/call",
                "params": {
                    "name": "ct_validate_ode",
                    "arguments": {
                        "nx": 2,
                        "nu": 1,
                        "body": "dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) - 0.1 * x[1] + u[0];",
                        "dt": 0.02,
                        "substeps": 2,
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 3,
                "method": "tools/call",
                "params": {
                    "name": "ct_validate_ode",
                    "arguments": {
                        "nx": 2,
                        "nu": 1,
                        "body": "dx[0] = x[1]; dx[1] = -9.81 * std::sin(x[0]) + u[0];",
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "ct_solve_gnms",
                    "arguments": {
                        "nx": 2,
                        "nu": 1,
                        "body": "dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) - 0.1 * x[1] + u[0];",
                        "substeps": 2,
                        "horizon": 30,
                        "dt": 0.04,
                        "x0": [1.0, 0.0],
                        "Q": [[15.0, 0.0], [0.0, 1.5]],
                        "R": [[0.05]],
                        "Qf": [[30.0, 0.0], [0.0, 3.0]],
                        "u_lb": [-8.0],
                        "u_ub": [8.0],
                        "mode": "offline",
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 5,
                "method": "tools/call",
                "params": {
                    "name": "ct_codegen_template",
                    "arguments": {"system": "pendulum", "language": "python"},
                },
            },
        ],
        entrypoint=LAUNCH_PY,
    )
    by_id = {r["id"]: r for r in responses}

    valid_res = json.loads(by_id[2]["result"]["content"][0]["text"])
    assert valid_res["valid"] is True
    assert valid_res["has_analytic_jacobian"] is True
    assert valid_res["max_jacobian_error"] < 1e-6

    bad_res = json.loads(by_id[3]["result"]["content"][0]["text"])
    assert bad_res["valid"] is False
    assert bad_res["stage"] == "compile_auto_jacobian"
    assert any("std::sin" in h for h in bad_res["hints"])

    gnms_res = json.loads(by_id[4]["result"]["content"][0]["text"])
    assert gnms_res["converged"] is True
    assert gnms_res["final_defect_l1"] < 1e-4
    assert len(gnms_res["x_trajectory"]) == 31
    assert len(gnms_res["u_trajectory"]) == 30
    assert sum(v * v for v in gnms_res["x_trajectory"][-1]) < 1e-2
    assert by_id[4]["result"]["structuredContent"]["kind"] == "gnms"
    assert by_id[4]["result"]["structuredContent"]["u_lb"] == [-8.0]

    tmpl = json.loads(by_id[5]["result"]["content"][0]["text"])
    exec(compile(tmpl["code"], "<ct_codegen_template>", "exec"), {})


def test_mcp_solve_dms_if_ipopt_available() -> None:
    """Verify ct_solve_dms and structuredContent kind='dms' when IPOPT is compiled in."""
    ct = pytest.importorskip("ct")
    if not ct.HAS_IPOPT:
        pytest.skip("IPOPT support not compiled in")
    responses = _rpc_session(
        [
            {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
            {
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/call",
                "params": {
                    "name": "ct_solve_dms",
                    "arguments": {
                        "nx": 2,
                        "nu": 1,
                        "body": "dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) - 0.1 * x[1] + u[0];",
                        "substeps": 2,
                        "horizon": 25,
                        "dt": 0.04,
                        "x0": [0.8, 0.0],
                        "Q": [[15.0, 0.0], [0.0, 1.5]],
                        "R": [[0.05]],
                        "Qf": [[30.0, 0.0], [0.0, 3.0]],
                        "u_lb": [-8.0],
                        "u_ub": [8.0],
                        "hessian_mode": "exact",
                    },
                },
            },
        ],
        entrypoint=LAUNCH_PY,
    )
    by_id = {r["id"]: r for r in responses}
    dms_res = json.loads(by_id[2]["result"]["content"][0]["text"])
    assert dms_res["converged"] is True
    assert dms_res["max_defect_norm"] < 1e-6
    assert dms_res["max_constraint_violation"] < 1e-6
    assert by_id[2]["result"]["structuredContent"]["kind"] == "dms"


def test_mcp_solve_robot_estimation_and_interactive_app() -> None:
    """Verify ct_solve_robot, ct_run_estimation, and app-only sim/export tools."""
    ct = pytest.importorskip("ct")
    if not ct.HAS_PINOCCHIO:
        pytest.skip("Pinocchio support not compiled in")

    responses = _rpc_session(
        [
            {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
            {"jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": {"name": "ct_list_models", "arguments": {"name": "panda"}}},
            {
                "jsonrpc": "2.0",
                "id": 3,
                "method": "tools/call",
                "params": {
                    "name": "ct_solve_robot",
                    "arguments": {
                        "robot": "panda",
                        "solver": "ilqr_mpc",
                        "horizon": 16,
                        "dt": 0.02,
                        "sim_steps": 15,
                        "target": [0.46, 0.22, 0.56],
                        "use_gravity_comp": True,
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "ct_solve_robot",
                    "arguments": {
                        "robot": "humanoid_dual_arm",
                        "solver": "ilqr_mpc",
                        "horizon": 12,
                        "dt": 0.02,
                        "sim_steps": 10,
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 5,
                "method": "tools/call",
                "params": {
                    "name": "ct_run_estimation",
                    "arguments": {"preset": "ekf_diff_drive", "steps": 80, "q_scale": 1.2, "r_scale": 0.8},
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 6,
                "method": "tools/call",
                "params": {
                    "name": "ct_run_estimation",
                    "arguments": {"preset": "dob_stiction", "steps": 80, "q_d_scale": 1.5, "forgetting_factor": 0.998},
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 7,
                "method": "tools/call",
                "params": {"name": "ct_app_sim_init", "arguments": {"robot": "panda", "solver": "ilqr", "horizon": 14}},
            },
        ],
        entrypoint=LAUNCH_PY,
    )
    by_id = {r["id"]: r for r in responses}

    panda_model = json.loads(by_id[2]["result"]["content"][0]["text"])["models"][0]
    assert "kinematics" in panda_model
    assert len(panda_model["kinematics"]["effort_limits"]) == 7

    panda_sol = json.loads(by_id[3]["result"]["content"][0]["text"])
    assert panda_sol["robot"] == "panda"
    assert len(panda_sol["x_trajectory"]) == 16
    assert len(panda_sol["u_trajectory"]) == 15
    assert "kinematics" in panda_sol
    assert len(panda_sol["kinematics"]["frames_over_time"]) == 16
    assert by_id[3]["result"]["structuredContent"]["kind"] == "robot"

    humanoid_sol = json.loads(by_id[4]["result"]["content"][0]["text"])
    assert humanoid_sol["robot"] == "humanoid_dual_arm"
    assert len(humanoid_sol["kinematics"]["frames_over_time"]) == 11

    ekf_res = json.loads(by_id[5]["result"]["content"][0]["text"])
    assert ekf_res["preset"] == "ekf_diff_drive"
    assert "rmse_state" in ekf_res and "rmse_disturbance" in ekf_res
    assert len(ekf_res["t"]) == 80
    assert by_id[5]["result"]["structuredContent"]["kind"] == "estimation"

    dob_res = json.loads(by_id[6]["result"]["content"][0]["text"])
    assert dob_res["preset"] == "dob_stiction"
    assert "rmse_state" in dob_res and "rmse_disturbance" in dob_res
    assert len(dob_res["t"]) == 80
    assert by_id[6]["result"]["structuredContent"]["kind"] == "estimation"

    sim_init = json.loads(by_id[7]["result"]["content"][0]["text"])
    assert sim_init["session_id"]
    assert sim_init["kind"] == "sim_frame"
    assert sim_init["t"] == 0.0
    assert len(sim_init["link_positions"]) >= 2

    # Also exercise 2D double_pendulum with gnms + point_mass without Pinocchio URDF.
    responses2 = _rpc_session(
        [
            {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
            {"jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": {"name": "ct_solve_robot", "arguments": {"robot": "double_pendulum", "solver": "gnms", "horizon": 20, "dt": 0.03, "sim_steps": 1}}},
            {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "ct_solve_robot", "arguments": {"robot": "point_mass", "solver": "ilqr_mpc", "horizon": 12, "dt": 0.04, "sim_steps": 10}}},
        ],
        entrypoint=LAUNCH_PY,
    )
    by_id2 = {r["id"]: r for r in responses2}
    dp_sol = json.loads(by_id2[2]["result"]["content"][0]["text"])
    assert dp_sol["robot"] == "double_pendulum" and len(dp_sol["x_trajectory"]) == 21
    pm_sol = json.loads(by_id2[3]["result"]["content"][0]["text"])
    assert pm_sol["robot"] == "point_mass" and len(pm_sol["x_trajectory"]) == 11


def test_mcp_app_session_step_and_export_via_server() -> None:
    """Exercise ct_app_sim_init -> ct_app_sim_step (weights/solver change) -> ct_app_export_code in one session."""
    ct = pytest.importorskip("ct")
    if not ct.HAS_PINOCCHIO:
        pytest.skip("Pinocchio support not compiled in")

    # Use a single stateful stdio process with stdin piped to test session persistence cleanly.
    import subprocess
    proc = subprocess.Popen(
        [sys.executable, str(LAUNCH_PY)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        assert proc.stdin is not None and proc.stdout is not None
        proc.stdin.write(json.dumps({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}}) + "\n")
        proc.stdin.write(json.dumps({"jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": {"name": "ct_app_sim_init", "arguments": {"robot": "panda", "solver": "ilqr", "horizon": 12}}}) + "\n")
        proc.stdin.flush()
        _ = json.loads(proc.stdout.readline())
        init_resp = json.loads(proc.stdout.readline())
        init_data = json.loads(init_resp["result"]["content"][0]["text"])
        sid = init_data["session_id"]

        proc.stdin.write(json.dumps({
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/call",
            "params": {
                "name": "ct_app_sim_step",
                "arguments": {
                    "session_id": sid,
                    "steps": 6,
                    "target": [0.46, 0.22, 0.56],
                    "preset": "aggressive",
                    "solver": "gnms",
                },
            },
        }) + "\n")
        proc.stdin.write(json.dumps({
            "jsonrpc": "2.0",
            "id": 6,
            "method": "tools/call",
            "params": {
                "name": "ct_app_sim_step",
                "arguments": {
                    "session_id": sid,
                    "steps": 1,
                    "reset": True,
                },
            },
        }) + "\n")
        proc.stdin.write(json.dumps({
            "jsonrpc": "2.0",
            "id": 4,
            "method": "tools/call",
            "params": {
                "name": "ct_app_export_code",
                "arguments": {
                    "kind": "robot_mpc",
                    "language": "python",
                    "config": {"robot": "panda", "solver": "gnms", "horizon": 12, "dt": 0.02, "target": [0.42, -0.18, 0.58], "use_gravity_comp": True},
                },
            },
        }) + "\n")
        proc.stdin.write(json.dumps({
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": {
                "name": "ct_app_export_code",
                "arguments": {
                    "kind": "robot_mpc",
                    "language": "cpp",
                    "config": {"robot": "panda", "solver": "ilqr", "horizon": 12, "dt": 0.02},
                },
            },
        }) + "\n")
        proc.stdin.flush()
        step_resp = json.loads(proc.stdout.readline())
        reset_resp = json.loads(proc.stdout.readline())
        export_py = json.loads(proc.stdout.readline())
        export_cpp = json.loads(proc.stdout.readline())
    finally:
        proc.terminate()
        proc.wait(timeout=5)

    step_data = json.loads(step_resp["result"]["content"][0]["text"])
    assert step_data["kind"] == "sim_frame"
    assert step_data["t"] > 0.0
    assert step_data["solver"] == "gnms"
    assert step_data["max_constraint_violation"] < 1e-4
    assert step_data["ee_err_m"] < 0.08  # GnmsMPC actually tracks target cleanly!
    assert len(step_data["link_positions"]) >= 2
    assert len(step_data["predicted_ee"]) >= 2

    reset_data = json.loads(reset_resp["result"]["content"][0]["text"])
    assert reset_data["t"] == pytest.approx(reset_data["dt"], abs=1e-6)
    assert reset_data["ee_err_m"] < 1e-2

    py_code = json.loads(export_py["result"]["content"][0]["text"])["code"]
    assert "PinocchioDynamics" in py_code
    assert "create_gravity_comp_cost" in py_code

    cpp_code = json.loads(export_cpp["result"]["content"][0]["text"])["code"]
    assert "ct::PinocchioDynamics" in cpp_code


def test_mcp_viz_spec_port_flows_and_safety() -> None:
    """Verify optional viz_spec evaluation on ct_solve_gnms and rejection of unsafe expressions."""
    pytest.importorskip("ct")
    viz = {
        "title": "2-Zone Thermal Demo",
        "state_labels": ["T_air (C)", "T_wall (C)"],
        "input_labels": ["q_cool"],
        "nodes": [
            {"id": "amb", "label": "Ambient", "kind": "source", "unit": "300 W"},
            {"id": "air", "label": "Air", "kind": "storage", "state_idx": 0, "unit": "C", "bounds": [2.0, 5.0]},
            {"id": "wall", "label": "Evap Wall", "kind": "storage", "state_idx": 1, "unit": "C"},
            {"id": "sink", "label": "Rack", "kind": "sink", "input_idx": 0, "unit": "cmd"},
        ],
        "ports": [
            {"id": "Q_aw", "from": "air", "to": "wall", "expr": "0.5 * (x[0] - x[1])", "unit": "kW"},
            {"id": "W_c", "from": "wall", "to": "sink", "expr": "u[0] + 0.1 * Q_aw", "unit": "kW"},
        ],
    }
    responses = _rpc_session(
        [
            {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
            {
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/call",
                "params": {
                    "name": "ct_solve_gnms",
                    "arguments": {
                        "nx": 2,
                        "nu": 1,
                        "body": "dx[0] = (0.3 - 0.5*(x[0] - x[1])) * 0.1; dx[1] = (0.5*(x[0] - x[1]) - u[0]) * 0.1;",
                        "horizon": 10,
                        "dt": 0.2,
                        "x0": [4.5, 1.0],
                        "Q": [[4.0, 0.0], [0.0, 0.5]],
                        "R": [[0.2]],
                        "x_ref": [3.2, 2.6],
                        "u_ref": [0.3],
                        "u_lb": [0.0],
                        "u_ub": [2.0],
                        "viz_spec": viz,
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 3,
                "method": "tools/call",
                "params": {
                    "name": "ct_solve_gnms",
                    "arguments": {
                        "nx": 2,
                        "nu": 1,
                        "body": "dx[0] = x[1]; dx[1] = -x[0] + u[0];",
                        "horizon": 8,
                        "dt": 0.1,
                        "x0": [0.5, 0.0],
                        "Q": [[1.0, 0.0], [0.0, 0.1]],
                        "R": [[0.1]],
                        "viz_spec": {
                            "nodes": [{"id": "a", "label": "A", "state_idx": 0}],
                            "ports": [{"from": "a", "to": "a", "expr": "__import__('os').system('id')"}],
                        },
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "ct_solve_gnms",
                    "arguments": {
                        "nx": 2,
                        "nu": 1,
                        "body": "dx[0] = x[1]; dx[1] = -x[0] + u[0];",
                        "horizon": 8,
                        "dt": 0.1,
                        "x0": [0.5, 0.0],
                        "Q": [[1.0, 0.0], [0.0, 0.1]],
                        "R": [[0.1]],
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 5,
                "method": "tools/call",
                "params": {
                    "name": "ct_solve_ilqr",
                    "arguments": {
                        "nx": 2,
                        "nu": 1,
                        "body": "dx[0] = (0.3 - 0.5*(x[0] - x[1])) * 0.1; dx[1] = (0.5*(x[0] - x[1]) - u[0]) * 0.1;",
                        "horizon": 10,
                        "dt": 0.2,
                        "x0": [4.5, 1.0],
                        "Q": [[4.0, 0.0], [0.0, 0.5]],
                        "R": [[0.2]],
                        "x_ref": [3.2, 2.6],
                        "u_ref": [0.3],
                        "u_lb": [0.0],
                        "u_ub": [2.0],
                        "viz_spec": viz,
                    },
                },
            },
        ],
        entrypoint=LAUNCH_PY,
    )
    by_id = {r["id"]: r for r in responses}
    sc2 = by_id[2]["result"]["structuredContent"]
    assert sc2["viz_spec_attached"] is True
    assert sc2["viz_spec"]["state_labels"] == ["T_air (C)", "T_wall (C)"]
    assert len(sc2["port_flows"]["Q_aw"]) == 11
    assert len(sc2["port_flows"]["W_c"]) == 11
    assert abs(sc2["port_flows"]["Q_aw"][0] - 0.5 * (4.5 - 1.0)) < 1e-4

    assert by_id[3]["result"]["isError"] is True
    assert by_id[4]["result"]["structuredContent"]["viz_spec_attached"] is False

    sc5 = by_id[5]["result"]["structuredContent"]
    assert sc5["kind"] == "ilqr"
    assert sc5["converged"] is True
    assert sc5["viz_spec_attached"] is True
    assert len(sc5["x_trajectory"]) == 11
    assert len(sc5["u_trajectory"]) == 10
    assert len(sc5["port_flows"]["Q_aw"]) == 11
