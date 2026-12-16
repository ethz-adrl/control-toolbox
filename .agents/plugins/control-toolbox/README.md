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
- `ui/viewer.html` — Self-contained MCP App (`ui://control-toolbox/viewer.html`, MIME `text/html;profile=mcp-app`) providing both inline result views and the persistent **CT Workbench** (`aux_pane` + `global` entrypoints) with 4 tabs: **Trajectory** (3D/2D FK playback & bounds plots), **MPC Lab (3D)** (interactive 3D target dragging, live oscilloscope, cost-weight sliders, and Python/C++ export), **Estimation** (EKF & DOB parameter calibration), and **Models** (enriched robot kinematics & limits inspector).
- `mcp_config.json`, `mcp/launch.py`, `mcp/server.py`, & `mcp/workbench.py` — Portable MCP stdio server with virtualenv auto-detection exposing:
  - `ct_inspect_env`: Checks available `ct` Python extensions (`HAS_MUJOCO`, `HAS_IPOPT`, `HAS_PINOCCHIO`), `ct-solve`, and model assets.
  - `ct_list_models`: Lists bundled URDF/MJCF robot assets (`pendulum`, `double_pendulum`, `quadrotor`, `quadrotor_with_load`, `panda`, `anymal_c`, `humanoid_dual_arm`) with parsed DOF/joint counts, operational frames, and effort/joint limits.
  - `ct_solve_lqr`: Runs continuous `lqr` or discrete `dlqr` via `ct-solve` (or `ct.lqr`/`ct.dlqr` fallback).
  - `ct_solve_lqoc`: Solves bounded finite-horizon `lqoc` problems via `ct-solve` (or `ct.LQOCSolver` fallback).
  - `ct_validate_ode`: Compiles `ct.compile_ode(..., auto_jacobian=True)` and validates dual-number Jacobians against centered finite differences.
  - `ct_solve_gnms`: Solves finite-horizon nonlinear OCPs via `ct.compile_ode` + `ct.GNMS` with optional state/input bounds and `viz_spec`.
  - `ct_solve_ilqr`: Solves finite-horizon nonlinear OCPs via `ct.compile_ode` + `ct.ILQR` with optional state/input bounds and `viz_spec`.
  - `ct_solve_dms`: Solves finite-horizon nonlinear OCPs via `ct.compile_ode` + IPOPT `ct.DmsSolver` with optional state/input bounds and `viz_spec` when `HAS_IPOPT` is true.
  - `ct_solve_robot`: Solves finite-horizon OCP or closed-loop MPC (`ilqr_mpc`, `gnms_mpc`, `ilqr`, `gnms`) on `panda`, `humanoid_dual_arm`, `double_pendulum`, `pendulum`, or `point_mass` with 3D/2D link kinematics.
  - `ct_run_estimation`: Runs `ExtendedKalmanFilter` (`ekf_diff_drive`) or `DisturbanceObserver` (`dob_stiction`) experiments with interactive noise/covariance tuning.
  - `ct_codegen_template`: Emits starter zero-GIL Python (`pendulum`, `cartpole`, `double_pendulum`, `panda_mpc`, `ekf_diff_drive`, `dob_stiction`) or C++20 `ct::MakeAutoDiffOde` templates.
  - App-only interactive workbench tools (`visibility: ["app"]`): `ct_app_sim_init`, `ct_app_sim_step`, and `ct_app_export_code`.

## Antigravity Deployment Options

1. **Workspace / team auto-discovery (built in)**: Opening any checkout containing `.agents/plugins/control-toolbox/` exposes the plugin automatically.
2. **Personal global install**: Copy or symlink this directory to `~/.gemini/config/plugins/control-toolbox/`.
3. **Custom build / Python paths**: Set `CT_PYTHON`, `CT_SOLVE_BIN`, or `CT_ASSETS_DIR` in your environment or `mcp_config.json` if `ct` / `ct-solve` / `ct_models/assets` live outside `.venv`, `venv`, `pyvenv`, `PATH`, or `./build/`.
