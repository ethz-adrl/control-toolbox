"""Optional MuJoCo bridge utilities for ct."""

from ._ct import HAS_MUJOCO

if not HAS_MUJOCO:
    raise ImportError("control-toolbox was built without MuJoCo support.")

from ._ct import MuJoCoDynamics  # noqa: F401

__all__ = ["MuJoCoDynamics"]
