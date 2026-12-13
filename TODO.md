# Control Toolbox (CT v4) Roadmap & TODOs

## Bounded LQOC / iLQR Solver Performance

Benchmarking on the 800-step double pendulum (`ct_bench_double_pendulum`) and 240-step 12-state quadrotor (`ct_bench_quadrotor`) shows unconstrained Riccati solves finish in ~3.5–10.7 ms, whereas box-constrained `HPIPM` solves take ~22–26 ms because each outer `ILQR`/`MPC` iteration currently cold-starts an interior-point QP (`6–8` IPM iterations).

Next optimizations to explore:

1. **Box-DDP / Projected-Newton Riccati fast path (`LQOCSolver::SolveBoxRiccati`)**
   When only input box bounds are active (`p.has_u_bounds && !p.has_x_bounds && !p.has_general_constraints`), implement a native projected-Newton / Box-DDP Riccati pass inside `ct/src/lqoc.cpp` (Tassa et al., *Control-Limited Differential Dynamic Programming*) to avoid general IPM overhead on pure box constraints.
2. **HPIPM primal-dual warm-starting across outer iLQR & shifted MPC iterations**
   Retain/shift duals and slack iterates in `LQOCSolver::HpipmWorkspace` and expose an option on `LQOCSolver::Options` / `ILQR::Options` to enable HPIPM warm starts when active sets settle across successive iterations or receding-horizon MPC steps.
3. **Optional active-set / ADMM QP backend**
   Evaluate an active-set or ADMM backend (e.g., qpOASES / OSQP / ProxQP) behind `LQOCSolver::Backend` for hot-started MPC loops where active constraints barely change from step to step.
