"""Dynamic Python API for the Control Toolbox (ct::ct)."""

from ._ct import (
    CostModel,
    DiscreteDynamics,
    ExtendedKalmanFilter,
    FiniteDiffScheme,
    HAS_MUJOCO,
    ILQR,
    ILQROptions,
    ILQRResult,
    InterpolationType,
    LQOCBackend,
    LQOCOptions,
    LQOCProblem,
    LQOCSolution,
    LQOCSolver,
    LqrResult,
    MPC,
    PID,
    PIDParameters,
    RK4Integrator,
    StateFeedbackPolicy,
    SteadyStateKalmanFilter,
    UnscentedKalmanFilter,
    dlqr,
    lqr,
)
from .jit import compile_discrete_dynamics, compile_ode

__all__ = [
    "CostModel",
    "DiscreteDynamics",
    "ExtendedKalmanFilter",
    "FiniteDiffScheme",
    "HAS_MUJOCO",
    "ILQR",
    "ILQROptions",
    "ILQRResult",
    "InterpolationType",
    "LQOCBackend",
    "LQOCOptions",
    "LQOCProblem",
    "LQOCSolution",
    "LQOCSolver",
    "LqrResult",
    "MPC",
    "PID",
    "PIDParameters",
    "RK4Integrator",
    "StateFeedbackPolicy",
    "SteadyStateKalmanFilter",
    "UnscentedKalmanFilter",
    "compile_discrete_dynamics",
    "compile_ode",
    "dlqr",
    "lqr",
]

if HAS_MUJOCO:
    from ._ct import MuJoCoDynamics  # noqa: F401
    __all__.append("MuJoCoDynamics")
