# Control Toolbox (CT v4) Roadmap & TODOs

## Bounded LQOC / iLQR / GNMS Solver Performance

Benchmarking on the 800-step double pendulum (`ct_bench_double_pendulum`) and 240-step 12-state quadrotor (`ct_bench_quadrotor`) compares unconstrained Riccati, native control-bounded `BoxRiccati`, and `HPIPM` across `ILQR`, `GNMS`, `MPC`, and `GnmsMPC`:

1. **[Done] Native Box-Riccati fast path (`LQOCSolver::Backend::kBoxRiccati` / `SolveBoxRiccati`)**
   When only input box bounds are active (`p.has_u_bounds && !p.has_x_bounds && !p.has_general_constraints`), `SolveBoxRiccati` uses zero-allocation Primal-Dual Active Set (Semi-Smooth Newton) Riccati sweeps with a monotonic active-set polish fallback, matching `HPIPM` to `< 1e-6` (down to `~1e-15` primal) while matching unconstrained Riccati speed on long horizons and running `~1.7–3.5x` faster than `HPIPM` on offline and MPC problems. Selected automatically by `Backend::kAuto` for small/medium pure input-box problems (`nx <= 16 && nu <= 8`, with HPIPM fallback if PDAS cycles or does not converge; larger stiff systems such as 37-state HyQ route to warm-started `HPIPM`) and exposed explicitly across `ILQR`, `GNMS`, `MPC`, `GnmsMPC`, and Python `LQOCBackend.BoxRiccati`.
2. **[Done] HPIPM primal-dual warm-starting across outer `ILQR`/`GNMS` & shifted `MPC`/`GnmsMPC` iterations**
   Retains/shifts primal-dual solutions (`u, x, pi, lam`) in `LQOCSolver::HpipmWorkspace` (`ResetWarmStart`, `ShiftWarmStart`) with `warm_start = 2` (plus automatic cold-start fallback if `status != 0`) controlled by `hpipm_warm_start` on `LQOCSolver::Options`, `ILQR::Options`, `GNMS::Options`, and Python bindings.
3. **Optional active-set / ADMM QP backend**
   Evaluate an active-set or ADMM backend (e.g., qpOASES / OSQP / ProxQP) behind `LQOCSolver::Backend` for state/general-constrained hot-started MPC loops where active constraints barely change from step to step.
