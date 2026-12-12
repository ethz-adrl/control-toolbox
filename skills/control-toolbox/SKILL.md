---
name: control-toolbox
description: Solve LQR, DARE, constrained LQOC, nonlinear iLQR/MPC, PID, Kalman filtering, and MuJoCo control problems using Control Toolbox v4 (C++, Python, or ct-solve CLI).
---

# Control Toolbox (CT v4) Skill

When designing feedback controllers, trajectory optimizers, MPC loops, or state estimators:

1. **Quick numerical LQR / DARE / bounded QP from shell**:
   Pipe JSON (`{"mode":"dlqr","A":...,"B":...,"Q":...,"R":...}`) into `ct-solve`.
2. **Python prototyping & MuJoCo control**:
   Import `ct`. Use `ct.lqr` / `ct.dlqr`, `ct.RK4Integrator.from_continuous(...).as_discrete_dynamics(dt)`, `ct.ILQR`, `ct.MPC`, `ct.ExtendedKalmanFilter`, `ct.UnscentedKalmanFilter`, or `ct.MuJoCoDynamics.from_xml_string(...)`.
3. **Production / Embedded C++**:
   Link `ct::ct` (`#include "ct/ct.hpp"`), or add `ct::mujoco` (`#include "ct/mujoco.hpp"`). Size/configure solvers during initialization so control loops run with zero heap allocations.
