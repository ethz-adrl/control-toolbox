"""Lightweight C/C++ shared-library compiler for zero-overhead ct dynamics."""

from __future__ import annotations

import hashlib
import os
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Iterable

from ._ct import (
    DiscreteDynamics,
    ImplicitEulerIntegrator,
    RK4Integrator,
    SemiImplicitEulerIntegrator,
)


def _find_compiler(compiler: str | None) -> str:
    candidates = [compiler] if compiler else [
        os.environ.get("CXX"),
        os.environ.get("CC"),
        "g++",
        "clang++",
        "c++",
    ]
    for cand in candidates:
        if cand:
            resolved = shutil.which(cand)
            if resolved:
                return resolved
    raise RuntimeError(
        "No C++ compiler found on PATH (tried $CXX, $CC, g++, clang++, c++)."
    )


def _compile_shared(source: str, compiler: str | None, extra_cflags: Iterable[str]) -> Path:
    flags = ("-O3", "-shared", "-fPIC", "-std=c++17", *extra_cflags)
    cc = _find_compiler(compiler)
    payload = "\n".join((cc, " ".join(flags), source)).encode("utf-8")
    key = hashlib.sha256(payload).hexdigest()[:24]
    cache_dir = Path(tempfile.gettempdir()) / f"ct_jit_cache_{os.getuid()}"
    cache_dir.mkdir(parents=True, exist_ok=True)
    so_path = cache_dir / f"ct_dyn_{key}.so"
    if so_path.exists():
        return so_path

    src_path = cache_dir / f"ct_dyn_{key}_{os.getpid()}.cpp"
    tmp_so = cache_dir / f"ct_dyn_{key}_{os.getpid()}.so"
    src_path.write_text(source, encoding="utf-8")
    try:
        proc = subprocess.run(
            [cc, *flags, str(src_path), "-o", str(tmp_so), "-lm"],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            raise RuntimeError(
                f"Failed to compile C/C++ dynamics with {cc}:\n{proc.stderr.strip()}"
            )
        os.replace(tmp_so, so_path)
    finally:
        src_path.unlink(missing_ok=True)
        tmp_so.unlink(missing_ok=True)
    return so_path


def compile_ode(
    nx: int,
    nu: int,
    body: str,
    *,
    lin_body: str = "",
    integrator: str = "rk4",
    nq: int | None = None,
    velocity_is_qdot: bool = False,
    preamble: str = "",
    compiler: str | None = None,
    extra_cflags: Iterable[str] = (),
) -> RK4Integrator | SemiImplicitEulerIntegrator | ImplicitEulerIntegrator:
    """Compile a C/C++ continuous ODE (and optional Jacobian) into an RK4Integrator.

    `body` receives `(double t, const double* x, const double* u, double* dx)`
    and writes `nx` state derivatives into `dx[0..nx-1]`.
    Optional `lin_body` receives `(double t, const double* x, const double* u, double* A, double* B)`
    in column-major order (`A[j * nx + i]`, `B[j * nx + i]`) for exact RK4 variational sensitivities.
    """
    lin_code = ""
    lin_sym = ""
    if lin_body.strip():
        lin_sym = "ct_ode_lin"
        lin_code = f"""
extern "C" void ct_ode_lin(double t, const double* x, const double* u, double* A, double* B) {{
  (void)t;
  (void)x;
  (void)u;
  (void)A;
  (void)B;
{lin_body}
}}
"""
    source = f"""#include <cmath>
#include <math.h>
{preamble}
extern "C" void ct_ode(double t, const double* x, const double* u, double* dx) {{
  (void)t;
  (void)x;
  (void)u;
  (void)dx;
{body}
}}
{lin_code}
"""
    so_path = _compile_shared(source, compiler, extra_cflags)
    kind = integrator.lower()
    if kind == "rk4":
        return RK4Integrator.from_c_library(nx, nu, str(so_path), "ct_ode", lin_sym)
    if kind in ("semi_implicit", "symplectic", "semi_implicit_euler"):
        if nq is None:
            if nx % 2 != 0:
                raise ValueError("semi_implicit integrator requires explicit nq when nx is odd")
            nq_val = nx // 2
        else:
            nq_val = nq
        nv_val = nx - nq_val
        return SemiImplicitEulerIntegrator.from_c_library(
            nq_val, nv_val, nu, str(so_path), "ct_ode", lin_sym, velocity_is_qdot
        )
    if kind in ("implicit", "implicit_euler", "backward_euler"):
        return ImplicitEulerIntegrator.from_c_library(nx, nu, str(so_path), "ct_ode", lin_sym)
    raise ValueError(f"Unknown integrator '{integrator}' (expected 'rk4', 'semi_implicit', or 'implicit')")


def compile_discrete_dynamics(
    nx: int,
    nu: int,
    step_body: str,
    *,
    lin_body: str = "",
    preamble: str = "",
    fd_eps: float = 1e-6,
    fd_scheme=None,
    compiler: str | None = None,
    extra_cflags: Iterable[str] = (),
) -> DiscreteDynamics:
    """Compile a C/C++ discrete step (and optional Jacobian) into native DiscreteDynamics.

    `step_body` receives `(double t, const double* x, const double* u, double* x_next)`.
    Optional `lin_body` receives `(double t, const double* x, const double* u, double* A, double* B)`
    in column-major order (`A[j * nx + i]`, `B[j * nx + i]`).
    """
    lin_code = ""
    lin_sym = ""
    if lin_body.strip():
        lin_sym = "ct_lin"
        lin_code = f"""
extern "C" void ct_lin(double t, const double* x, const double* u, double* A, double* B) {{
  (void)t;
  (void)x;
  (void)u;
  (void)A;
  (void)B;
{lin_body}
}}
"""
    source = f"""#include <cmath>
#include <math.h>
{preamble}
extern "C" void ct_step(double t, const double* x, const double* u, double* x_next) {{
  (void)t;
  (void)x;
  (void)u;
  (void)x_next;
{step_body}
}}
{lin_code}
"""
    from ._ct import FiniteDiffScheme

    scheme = FiniteDiffScheme.Forward if fd_scheme is None else fd_scheme
    so_path = _compile_shared(source, compiler, extra_cflags)
    return DiscreteDynamics.from_c_library(nx, nu, str(so_path), "ct_step", lin_sym, fd_eps, scheme)
