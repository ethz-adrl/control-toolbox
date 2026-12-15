# Control Toolbox Antigravity Plugin

An Antigravity plugin bundling **Control Toolbox v4 (`ct`)** domain skills and a zero-dependency Python stdlib MCP stdio server backed by `ct-solve`, `ct.models`, and the Python `ct` package.

## Contents

- `plugin.json` — Plugin manifest, metadata, and starter prompts.
- `skills/control-toolbox/SKILL.md` — Progressive-disclosure solver selection, zero-GIL `compile_ode`/AutoDiff, cost/activation, and RTI MPC playbook.
- `mcp_config.json` & `mcp/server.py` — Portable MCP stdio server exposing:
  - `ct_inspect_env`: Checks available `ct` Python extensions (`HAS_MUJOCO`, `HAS_IPOPT`, `HAS_PINOCCHIO`), `ct-solve`, and model assets.
  - `ct_list_models`: Lists bundled URDF/MJCF robot assets (`pendulum`, `double_pendulum`, `quadrotor`, `quadrotor_with_load`, `panda`, `anymal_c`, `humanoid_dual_arm`) with parsed DOF/joint counts.
  - `ct_solve_lqr`: Runs continuous `lqr` or discrete `dlqr` via `ct-solve` (or `ct.lqr`/`ct.dlqr` fallback).
  - `ct_solve_lqoc`: Solves bounded finite-horizon `lqoc` problems via `ct-solve` (or `ct.LQOCSolver` fallback).
  - `ct_codegen_template`: Emits starter zero-GIL `ct.compile_ode` or C++20 `ct::MakeAutoDiffOde` templates.

## Antigravity Deployment Options

1. **Workspace / team auto-discovery (built in)**: Opening any checkout containing `.agents/plugins/control-toolbox/` exposes the plugin automatically.
2. **Personal global install**: Copy or symlink this directory to `~/.gemini/config/plugins/control-toolbox/`.
3. **Custom build paths**: Set `CT_SOLVE_BIN` or `CT_ASSETS_DIR` in your environment or `mcp_config.json` if `ct-solve` / `ct_models/assets` live outside `PATH`, an active virtualenv, or `./build/`.
