# Control Toolbox Rules

Always follow these rules when working with Control Toolbox (`ct`):

- **Use CT v4 APIs only**: Include `"ct/ct.hpp"` (`ct::`), `"ct/pinocchio.hpp"` (`ct::PinocchioDynamics` in `ct::`), `"ct/mujoco.hpp"` (`ct::MuJoCoDynamics`), and `"ct/models/models.hpp"` (`ct::models::`) in C++20, or `import ct` in Python. Ignore legacy v3 code if present.
- **Avoid Python callback bottlenecks**: In Python MPC/GNMS loops, use `ct.compile_ode(..., auto_jacobian=True)` or `ct.compile_discrete_dynamics(...)` with unqualified math (`sin`, `cos`, `sqrt`) and `auto` for temporaries.
- **Check `Quadratic` argument order**:
  - `CostModel::Quadratic(Q, R, Qf, x_ref, u_ref, P)` places `Qf` 3rd.
  - `CostTerm::Quadratic(Q, R, x_ref, u_ref, P, Qf)` places `Qf` 6th (use `Qf=...` keyword arguments in Python).
- **Prefer live plugin tools when available**: Use the Control Toolbox MCP tools to inspect environment capabilities (`ct_inspect_env`), list `ct_models` URDF/MJCF specs (`ct_list_models`), solve exact LQR/DLQR/LQOC problems (`ct_solve_lqr`, `ct_solve_lqoc`), verify JIT ODE Jacobians (`ct_validate_ode`), or solve nonlinear OCPs (`ct_solve_gnms`, `ct_solve_dms`).
