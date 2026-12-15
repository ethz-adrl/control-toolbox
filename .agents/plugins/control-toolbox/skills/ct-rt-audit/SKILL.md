---
name: ct-rt-audit
description: Audit Control Toolbox v4 C++20 and Python code for real-time zero-malloc compliance, CostModel vs CostTerm argument order, zero-GIL compile_ode rules, and solver configuration pitfalls.
---

# Control Toolbox v4 Real-Time & API Audit Checklist

Run through every item below when reviewing a `ct` script, C++ example, or PR:

1. **Legacy v3 bleed-through**: Reject any legacy `ct::core`, `ct::optcon`, `ct::rbd`, or RobCoGen template APIs. Only CT v4 (`"ct/ct.hpp"`, `"ct/pinocchio.hpp"`, `"ct/mujoco.hpp"`, `"ct/models/models.hpp"`, `import ct`) is valid.
2. **`Quadratic` argument order bug**:
   - `CostModel::Quadratic(Q, R, Qf, x_ref, u_ref, P)` places **`Qf` 3rd**.
   - `CostTerm::Quadratic(Q, R, x_ref, u_ref, P, Qf)` places **`Qf` 6th** (always pass `Qf=...` by keyword in Python).
3. **Python hot-loop GIL bottlenecks**:
   - Flag `DiscreteDynamics.from_callable` or `RK4Integrator.from_continuous` in hot `MPC`/`GNMS` loops—replace with `ct.compile_ode(..., auto_jacobian=True)` or `ct.compile_discrete_dynamics(...)`.
   - Inside `auto_jacobian=True` C++ snippets, check for forbidden `std::sin`/`std::cos` (must be unqualified `sin`/`cos`) and `double` temporaries (must be `auto` for `Dual<N>` propagation). Verify via MCP `ct_validate_ode`.
4. **Zero-allocation real-time loops**:
   - Pre-construct solvers (`GnmsMPC`, `MPC`, `ExtendedKalmanFilter`, `DisturbanceObserver`) outside control loops.
   - Use `options().num_threads = 1` inside hard-RT loops, avoid `Eigen::Matrix` / `std::vector` resizing inside `Prepare` / `Feedback`, and confirm `ct_rt_no_malloc_test` / `EIGEN_RUNTIME_NO_MALLOC` covers hot paths.
5. **Solver & constraint pairing**:
   - Unstable or infeasible initial trajectories: prefer `GNMS` (`Funnel + SOC`) or `DmsSolver` (IPOPT) over single-shooting `ILQR`.
   - Online soft actuator protection: prefer `CostTerm::ControlBarrier` inside hard box bounds to avoid chattering against rails.
6. **macOS (`Darwin`) CMake portability**:
   - Consumer projects installing binaries linked to Homebrew/conda dynamic libraries on macOS need `CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE` and `-DCMAKE_PREFIX_PATH` pointing at `eigen@3` / optional backends.
