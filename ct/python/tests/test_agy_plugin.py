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
        "ct_solve_dms",
        "ct_codegen_template",
    ]
    tools_by_name = {t["name"]: t for t in by_id[3]["result"]["tools"]}
    for ui_tool in ("ct_list_models", "ct_solve_lqoc", "ct_solve_gnms", "ct_solve_dms"):
        assert tools_by_name[ui_tool]["_meta"]["ui"]["resourceUri"] == "ui://control-toolbox/viewer.html"
    assert tools_by_name["ct_list_models"]["_meta"]["com.google.antigravity/ui"]["entrypoints"][0]["type"] == "aux_pane"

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
