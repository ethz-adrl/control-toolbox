#!/usr/bin/env python3
"""Zero-dependency Python virtualenv auto-detector for Control Toolbox MCP."""

from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
from pathlib import Path

MCP_DIR = Path(__file__).resolve().parent
PLUGIN_DIR = MCP_DIR.parent
SERVER_PY = MCP_DIR / "server.py"


def _repo_root() -> Path | None:
    env_repo = os.environ.get("CT_REPO_ROOT")
    if env_repo and Path(env_repo).is_dir():
        return Path(env_repo)
    if len(MCP_DIR.parents) >= 4 and MCP_DIR.parents[2].name == ".agents":
        return MCP_DIR.parents[3]
    return None


def _python_in_venv(venv_dir: Path) -> Path | None:
    for rel in (
        ("bin", "python3"),
        ("bin", "python"),
        ("Scripts", "python.exe"),
    ):
        cand = venv_dir.joinpath(*rel)
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand
    return None


def _candidate_pythons() -> list[Path]:
    raw_candidates: list[Path] = []

    ct_python = os.environ.get("CT_PYTHON")
    if ct_python:
        raw_candidates.append(Path(ct_python))

    active_venv = os.environ.get("VIRTUAL_ENV")
    if active_venv:
        found = _python_in_venv(Path(active_venv))
        if found:
            raw_candidates.append(found)

    bases: list[Path] = []
    repo = _repo_root()
    if repo is not None:
        bases.append(repo)
    cwd = Path.cwd()
    if cwd not in bases:
        bases.append(cwd)

    for base in bases:
        for venv_name in (".venv", "venv", "pyvenv", "build/venv"):
            found = _python_in_venv(base / venv_name)
            if found:
                raw_candidates.append(found)

    raw_candidates.append(Path(sys.executable))

    unique: list[Path] = []
    seen: set[str] = set()
    for cand in raw_candidates:
        if not (cand.is_file() and os.access(cand, os.X_OK)):
            continue
        key = str(cand.resolve())
        if key not in seen:
            seen.add(key)
            unique.append(cand)
    return unique


def _has_ct_module(python_exe: Path) -> bool:
    if python_exe.resolve() == Path(sys.executable).resolve():
        return importlib.util.find_spec("ct") is not None
    try:
        proc = subprocess.run(
            [str(python_exe), "-c", "import ct"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=5,
            check=False,
        )
        return proc.returncode == 0
    except Exception:
        return False


def _select_python() -> Path:
    candidates = _candidate_pythons()
    ct_python = os.environ.get("CT_PYTHON")
    if ct_python:
        ct_path = Path(ct_python)
        if ct_path.is_file() and os.access(ct_path, os.X_OK):
            return ct_path
    for cand in candidates:
        if _has_ct_module(cand):
            return cand
    return Path(sys.executable)


def _run_server_inprocess() -> int:
    if str(MCP_DIR) not in sys.path:
        sys.path.insert(0, str(MCP_DIR))
    import server  # type: ignore

    return int(server.main())


def main() -> int:
    if os.environ.get("_CT_MCP_LAUNCHED") == "1":
        return _run_server_inprocess()

    chosen = _select_python()
    if chosen.resolve() == Path(sys.executable).resolve():
        return _run_server_inprocess()

    env = os.environ.copy()
    env["_CT_MCP_LAUNCHED"] = "1"
    if sys.platform == "win32":
        proc = subprocess.run([str(chosen), str(SERVER_PY), *sys.argv[1:]], env=env, check=False)
        return proc.returncode
    os.execve(str(chosen), [str(chosen), str(SERVER_PY), *sys.argv[1:]], env)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
