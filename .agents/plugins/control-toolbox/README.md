# Control Toolbox Antigravity Plugin

An Antigravity plugin bundling **Control Toolbox v4 (`ct`)** domain skills and a zero-dependency Python stdlib MCP stdio server backed by `ct-solve`, `ct.models`, and the Python `ct` package.

## Contents

- `plugin.json` — Plugin manifest, metadata, and starter prompts.
- `rules/AGENTS.md` — Always-on CT v4 API guardrails and MCP tool preferences.
- `skills/` — Progressive-disclosure skills:
  - `control-toolbox/SKILL.md`: Core solver selection, zero-GIL `compile_ode`/AutoDiff, cost/activation, and RTI MPC playbook.
  - `ct-estimation/SKILL.md`: EKF/UKF/SSKF, `DisturbanceObserver`, `PlaneEstimator`, and `QuantizationNoise`.
  - `ct-robotics-models/SKILL.md`: Pinocchio `xyzw` floating-base & terrain contact derivatives, MuJoCo `mjd_transitionFD`, and `ct_models`.
  - `ct-rt-audit/SKILL.md`: Zero-malloc RT loop, `Quadratic` `Qf` ordering, and `compile_ode` audit checklist.
- `ui/viewer.html` — Self-contained MCP App (`ui://control-toolbox/viewer.html`, MIME `text/html;profile=mcp-app`) rendering inline trajectory/bounds plots for `ct_solve_gnms`/`ct_solve_dms`/`ct_solve_lqoc` and a side-pane (`aux_pane`) robot model inspector for `ct_list_models`.
- `mcp_config.json`, `mcp/launch.py`, & `mcp/server.py` — Portable MCP stdio server with virtualenv auto-detection exposing:
  - `ct_inspect_env`: Checks available `ct` Python extensions (`HAS_MUJOCO`, `HAS_IPOPT`, `HAS_PINOCCHIO`), `ct-solve`, and model assets.
  - `ct_list_models`: Lists bundled URDF/MJCF robot assets (`pendulum`, `double_pendulum`, `quadrotor`, `quadrotor_with_load`, `panda`, `anymal_c`, `humanoid_dual_arm`) with parsed DOF/joint counts.
  - `ct_solve_lqr`: Runs continuous `lqr` or discrete `dlqr` via `ct-solve` (or `ct.lqr`/`ct.dlqr` fallback).
  - `ct_solve_lqoc`: Solves bounded finite-horizon `lqoc` problems via `ct-solve` (or `ct.LQOCSolver` fallback).
  - `ct_validate_ode`: Compiles `ct.compile_ode(..., auto_jacobian=True)` and validates dual-number Jacobians against centered finite differences.
  - `ct_solve_gnms`: Solves finite-horizon nonlinear OCPs via `ct.compile_ode` + `ct.GNMS` with optional state/input bounds.
  - `ct_solve_dms`: Solves finite-horizon nonlinear OCPs via `ct.compile_ode` + IPOPT `ct.DmsSolver` when `HAS_IPOPT` is true.
  - `ct_codegen_template`: Emits starter zero-GIL `ct.compile_ode` or C++20 `ct::MakeAutoDiffOde` templates.

## Antigravity Deployment Options

1. **Workspace / team auto-discovery (built in)**: Opening any checkout containing `.agents/plugins/control-toolbox/` exposes the plugin automatically.
2. **Personal global install**: Copy or symlink this directory to `~/.gemini/config/plugins/control-toolbox/`.
3. **Custom build / Python paths**: Set `CT_PYTHON`, `CT_SOLVE_BIN`, or `CT_ASSETS_DIR` in your environment or `mcp_config.json` if `ct` / `ct-solve` / `ct_models/assets` live outside `.venv`, `venv`, `pyvenv`, `PATH`, or `./build/`.
