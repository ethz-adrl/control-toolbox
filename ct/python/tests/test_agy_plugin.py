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


def _rpc_session(requests: list[dict], env_overrides: dict[str, str] | None = None) -> list[dict]:
    """Run an interactive stdio JSON-RPC session against mcp/server.py."""
    env = os.environ.copy()
    if env_overrides:
        env.update(env_overrides)
    proc = subprocess.run(
        [sys.executable, str(SERVER_PY)],
        cwd=str(PLUGIN_DIR),
        input="\n".join(json.dumps(r) for r in requests) + "\n",
        text=True,
        capture_output=True,
        timeout=20,
        env=env,
        check=True,
    )
    assert proc.stderr == ""
    return [json.loads(line) for line in proc.stdout.strip().splitlines()]


def test_plugin_manifest_and_portability() -> None:
    """Validate plugin.json, mcp_config.json, SKILL.md, and zero hardcoded paths."""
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
    assert (PLUGIN_DIR / srv["args"][0]).is_file()

    skill_text = (PLUGIN_DIR / "skills" / "control-toolbox" / "SKILL.md").read_text()
    assert skill_text.startswith("---\nname: control-toolbox\ndescription:")


def test_mcp_handshake_and_offline_tools() -> None:
    """Verify initialize, tools/list, ct_inspect_env, ct_list_models, and codegen."""
    responses = _rpc_session([
        {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
        {"jsonrpc": "2.0", "method": "notifications/initialized"},
        {"jsonrpc": "2.0", "id": 2, "method": "ping"},
        {"jsonrpc": "2.0", "id": 3, "method": "tools/list"},
        {"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "ct_inspect_env", "arguments": {}}},
        {"jsonrpc": "2.0", "id": 5, "method": "tools/call", "params": {"name": "ct_list_models", "arguments": {}}},
        {"jsonrpc": "2.0", "id": 6, "method": "tools/call", "params": {"name": "ct_codegen_template", "arguments": {"system": "cartpole", "language": "python"}}},
        {"jsonrpc": "2.0", "id": 7, "method": "tools/call", "params": {"name": "ct_list_models", "arguments": {"name": "nonexistent_robot"}}},
        {"jsonrpc": "2.0", "id": 8, "method": "unknown/method"},
    ])
    by_id = {r["id"]: r for r in responses}
    assert by_id[1]["result"]["serverInfo"]["name"] == "control-toolbox-mcp"
    assert by_id[2]["result"] == {}

    tool_names = [t["name"] for t in by_id[3]["result"]["tools"]]
    assert tool_names == [
        "ct_inspect_env",
        "ct_list_models",
        "ct_solve_lqr",
        "ct_solve_lqoc",
        "ct_codegen_template",
    ]

    env_info = json.loads(by_id[4]["result"]["content"][0]["text"])
    assert Path(env_info["repo_root"]) == REPO_ROOT
    assert Path(env_info["assets_dir"]).is_dir()

    models_info = json.loads(by_id[5]["result"]["content"][0]["text"])
    names = {m["name"] for m in models_info["models"]}
    assert {"pendulum", "double_pendulum", "panda", "anymal_c"}.issubset(names)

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
