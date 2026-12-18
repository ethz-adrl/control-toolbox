"""Curated model asset helper for ct_models (URDF, MJCF, and model catalog)."""

import os
from pathlib import Path

MODEL_NAMES = (
    "pendulum",
    "double_pendulum",
    "quadrotor",
    "quadrotor_with_load",
    "panda",
    "anymal_c",
    "humanoid_dual_arm",
)


def list_models():
    return list(MODEL_NAMES)


def asset_dir() -> str:
    env = os.environ.get("CT_MODELS_ASSET_DIR")
    if env and Path(env).is_dir():
        return str(Path(env).resolve())
    # Repo tree relative to ct/python/ct/models.py -> ../../../ct_models/assets
    resolved = Path(__file__).resolve()
    if len(resolved.parents) > 3:
        repo_assets = resolved.parents[3] / "ct_models" / "assets"
        if repo_assets.is_dir():
            return str(repo_assets)
    # Installed wheel / prefix fallback
    for cand in (
        Path(__file__).resolve().parent / "assets",
        Path("/usr/local/share/ct_models/assets"),
    ):
        if cand.is_dir():
            return str(cand)
    raise FileNotFoundError("Could not locate ct_models/assets (set CT_MODELS_ASSET_DIR)")


def urdf_path(model_name: str) -> str:
    p = Path(asset_dir()) / model_name / f"{model_name}.urdf"
    if not p.is_file():
        raise FileNotFoundError(f"Missing URDF asset: {p}")
    return str(p)


def mjcf_path(model_name: str) -> str:
    p = Path(asset_dir()) / model_name / f"{model_name}.xml"
    if not p.is_file():
        raise FileNotFoundError(f"Missing MJCF asset: {p}")
    return str(p)
