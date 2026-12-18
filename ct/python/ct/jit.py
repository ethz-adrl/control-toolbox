"""Lightweight C/C++ shared-library compiler for zero-overhead ct dynamics."""

from __future__ import annotations

import hashlib
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import uuid
from pathlib import Path
from typing import Iterable

from ._ct import (
    DiscreteDynamics,
    ImplicitEulerIntegrator,
    ODE45Integrator,
    RK4Integrator,
    SemiImplicitEulerIntegrator,
)

_DUAL_HEADER = r"""
#include <array>
#include <cmath>

namespace ct_ad {
template <int N>
struct Dual {
  double val = 0.0;
  std::array<double, N> grad{};

  constexpr Dual() = default;
  constexpr Dual(double v) : val(v) {}  // NOLINT

  static constexpr Dual Seed(double v, int idx) {
    Dual d(v);
    d.grad[idx] = 1.0;
    return d;
  }

  constexpr Dual operator+() const { return *this; }
  constexpr Dual operator-() const {
    Dual r(-val);
    for (int i = 0; i < N; ++i) r.grad[i] = -grad[i];
    return r;
  }
  constexpr Dual& operator+=(const Dual& o) {
    val += o.val;
    for (int i = 0; i < N; ++i) grad[i] += o.grad[i];
    return *this;
  }
  constexpr Dual& operator-=(const Dual& o) {
    val -= o.val;
    for (int i = 0; i < N; ++i) grad[i] -= o.grad[i];
    return *this;
  }
  constexpr Dual& operator*=(const Dual& o) {
    for (int i = 0; i < N; ++i) grad[i] = grad[i] * o.val + val * o.grad[i];
    val *= o.val;
    return *this;
  }
  constexpr Dual& operator/=(const Dual& o) {
    const double av = std::abs(o.val);
    if (av >= 1.0) {
      const double inv = 1.0 / o.val;
      for (int i = 0; i < N; ++i) {
        grad[i] = (grad[i] - val * inv * o.grad[i]) * inv;
      }
      val *= inv;
    } else {
      const double inv = 1.0 / o.val;
      const double quo = val * inv;
      for (int i = 0; i < N; ++i) {
        grad[i] = (grad[i] - quo * o.grad[i]) * inv;
      }
      val = quo;
    }
    return *this;
  }
};

template <int N>
constexpr Dual<N> operator+(Dual<N> a, const Dual<N>& b) { return a += b; }
template <int N>
constexpr Dual<N> operator+(Dual<N> a, double b) { a.val += b; return a; }
template <int N>
constexpr Dual<N> operator+(double a, Dual<N> b) { b.val += a; return b; }

template <int N>
constexpr Dual<N> operator-(Dual<N> a, const Dual<N>& b) { return a -= b; }
template <int N>
constexpr Dual<N> operator-(Dual<N> a, double b) { a.val -= b; return a; }
template <int N>
constexpr Dual<N> operator-(double a, const Dual<N>& b) { return Dual<N>(a) -= b; }

template <int N>
constexpr Dual<N> operator*(Dual<N> a, const Dual<N>& b) { return a *= b; }
template <int N>
constexpr Dual<N> operator*(Dual<N> a, double b) {
  a.val *= b;
  for (int i = 0; i < N; ++i) a.grad[i] *= b;
  return a;
}
template <int N>
constexpr Dual<N> operator*(double a, Dual<N> b) { return b * a; }

template <int N>
constexpr Dual<N> operator/(Dual<N> a, const Dual<N>& b) { return a /= b; }
template <int N>
constexpr Dual<N> operator/(Dual<N> a, double b) {
  const double inv = 1.0 / b;
  a.val *= inv;
  for (int i = 0; i < N; ++i) a.grad[i] *= inv;
  return a;
}
template <int N>
constexpr Dual<N> operator/(double a, const Dual<N>& b) { return Dual<N>(a) /= b; }

template <int N>
inline bool operator==(const Dual<N>& a, const Dual<N>& b) { return a.val == b.val; }
template <int N>
inline bool operator!=(const Dual<N>& a, const Dual<N>& b) { return a.val != b.val; }
template <int N>
inline bool operator<(const Dual<N>& a, const Dual<N>& b) { return a.val < b.val; }
template <int N>
inline bool operator>(const Dual<N>& a, const Dual<N>& b) { return a.val > b.val; }
template <int N>
inline bool operator<=(const Dual<N>& a, const Dual<N>& b) { return a.val <= b.val; }
template <int N>
inline bool operator>=(const Dual<N>& a, const Dual<N>& b) { return a.val >= b.val; }

template <int N>
inline bool operator==(const Dual<N>& a, double b) { return a.val == b; }
template <int N>
inline bool operator!=(const Dual<N>& a, double b) { return a.val != b; }
template <int N>
inline bool operator<(const Dual<N>& a, double b) { return a.val < b; }
template <int N>
inline bool operator>(const Dual<N>& a, double b) { return a.val > b; }
template <int N>
inline bool operator<=(const Dual<N>& a, double b) { return a.val <= b; }
template <int N>
inline bool operator>=(const Dual<N>& a, double b) { return a.val >= b; }

template <int N>
inline bool operator==(double a, const Dual<N>& b) { return a == b.val; }
template <int N>
inline bool operator!=(double a, const Dual<N>& b) { return a != b.val; }
template <int N>
inline bool operator<(double a, const Dual<N>& b) { return a < b.val; }
template <int N>
inline bool operator>(double a, const Dual<N>& b) { return a > b.val; }
template <int N>
inline bool operator<=(double a, const Dual<N>& b) { return a <= b.val; }
template <int N>
inline bool operator>=(double a, const Dual<N>& b) { return a >= b.val; }

template <int N>
inline Dual<N> Chain(const Dual<N>& u, double fval, double df) {
  Dual<N> r(fval);
  for (int i = 0; i < N; ++i) {
    r.grad[i] = (u.grad[i] == 0.0) ? 0.0 : df * u.grad[i];
  }
  return r;
}

template <int N> inline Dual<N> sin(const Dual<N>& u) {
  return Chain(u, std::sin(u.val), std::cos(u.val));
}
template <int N> inline Dual<N> cos(const Dual<N>& u) {
  return Chain(u, std::cos(u.val), -std::sin(u.val));
}
template <int N> inline Dual<N> tan(const Dual<N>& u) {
  const double c = std::cos(u.val);
  return Chain(u, std::tan(u.val), 1.0 / (c * c));
}
template <int N> inline Dual<N> sinh(const Dual<N>& u) {
  return Chain(u, std::sinh(u.val), std::cosh(u.val));
}
template <int N> inline Dual<N> cosh(const Dual<N>& u) {
  return Chain(u, std::cosh(u.val), std::sinh(u.val));
}
template <int N> inline Dual<N> tanh(const Dual<N>& u) {
  const double t = std::tanh(u.val);
  return Chain(u, t, 1.0 - t * t);
}
template <int N> inline Dual<N> exp(const Dual<N>& u) {
  const double e = std::exp(u.val);
  return Chain(u, e, e);
}
template <int N> inline Dual<N> log(const Dual<N>& u) {
  return Chain(u, std::log(u.val), 1.0 / u.val);
}
template <int N> inline Dual<N> sqrt(const Dual<N>& u) {
  const double s = std::sqrt(u.val);
  return Chain(u, s, (s > 0.0) ? (0.5 / s) : 0.0);
}
template <int N> inline Dual<N> fabs(const Dual<N>& u) {
  return (u.val >= 0.0) ? u : -u;
}
template <int N> inline Dual<N> abs(const Dual<N>& u) { return fabs(u); }
template <int N> inline Dual<N> atan(const Dual<N>& u) {
  return Chain(u, std::atan(u.val), 1.0 / (1.0 + u.val * u.val));
}
template <int N> inline Dual<N> asin(const Dual<N>& u) {
  return Chain(u, std::asin(u.val), 1.0 / std::sqrt(1.0 - u.val * u.val));
}
template <int N> inline Dual<N> acos(const Dual<N>& u) {
  return Chain(u, std::acos(u.val), -1.0 / std::sqrt(1.0 - u.val * u.val));
}
template <int N> inline Dual<N> atan2(const Dual<N>& y, const Dual<N>& x) {
  const double v = std::atan2(y.val, x.val);
  const double scale = std::max(std::abs(x.val), std::abs(y.val));
  if (scale == 0.0) {
    return Dual<N>(v);
  }
  const double xs = x.val / scale;
  const double ys = y.val / scale;
  const double denom = (xs * xs + ys * ys) * scale;
  const double dydx_x = xs / denom;
  const double dydx_y = ys / denom;
  Dual<N> r(v);
  for (int i = 0; i < N; ++i) {
    const double gy = (y.grad[i] == 0.0) ? 0.0 : dydx_x * y.grad[i];
    const double gx = (x.grad[i] == 0.0) ? 0.0 : dydx_y * x.grad[i];
    r.grad[i] = gy - gx;
  }
  return r;
}
template <int N> inline Dual<N> atan2(const Dual<N>& y, double x) {
  return atan2(y, Dual<N>(x));
}
template <int N> inline Dual<N> atan2(double y, const Dual<N>& x) {
  return atan2(Dual<N>(y), x);
}
template <int N> inline Dual<N> pow(const Dual<N>& a, double p) {
  const double da = (p == 0.0) ? 0.0 : p * std::pow(a.val, p - 1.0);
  return Chain(a, std::pow(a.val, p), da);
}
template <int N> inline Dual<N> pow(double a, const Dual<N>& b) {
  const double v = std::pow(a, b.val);
  const double db = (a > 0.0) ? v * std::log(a) : 0.0;
  return Chain(b, v, db);
}
template <int N> inline Dual<N> pow(const Dual<N>& a, const Dual<N>& b) {
  const double v = std::pow(a.val, b.val);
  const double da = (b.val == 0.0) ? 0.0
                    : (a.val != 0.0 ? b.val * std::pow(a.val, b.val - 1.0) : 0.0);
  const double db = (a.val > 0.0) ? v * std::log(a.val) : 0.0;
  Dual<N> r(v);
  for (int i = 0; i < N; ++i) {
    const double ga = (a.grad[i] == 0.0) ? 0.0 : da * a.grad[i];
    const double gb = (b.grad[i] == 0.0) ? 0.0 : db * b.grad[i];
    r.grad[i] = ga + gb;
  }
  return r;
}
}  // namespace ct_ad
"""


def _find_compiler(compiler: str | None) -> str:
    candidates = [compiler] if compiler else [
        os.environ.get("CXX"),
        "clang++",
        "g++",
        "c++",
        os.environ.get("CC"),
    ]
    for cand in candidates:
        if cand:
            resolved = shutil.which(cand)
            if resolved:
                return resolved
    raise RuntimeError(
        "No C++ compiler found on PATH (tried $CXX, clang++, g++, c++, $CC)."
    )


def _darwin_sysroot_flags(cc: str) -> tuple[str, ...]:
    """Return -isysroot flags for non-AppleClang compilers when SDKROOT is unset."""
    if sys.platform != "darwin" or os.environ.get("SDKROOT"):
        return ()
    if Path(cc).resolve().as_posix().startswith("/usr/bin/"):
        return ()
    proc = subprocess.run(
        ["xcrun", "--sdk", "macosx", "--show-sdk-path"],
        capture_output=True,
        text=True,
        check=False,
    )
    sdk = proc.stdout.strip()
    return ("-isysroot", sdk) if proc.returncode == 0 and sdk else ()


def _secure_jit_cache_dir() -> Path:
    env_dir = os.environ.get("CT_JIT_CACHE_DIR")
    if env_dir:
        base = Path(env_dir)
    else:
        xdg_cache = os.environ.get("XDG_CACHE_HOME")
        home_cache = Path(xdg_cache) if xdg_cache else (Path.home() / ".cache")
        base = home_cache / "control_toolbox" / "jit"
    try:
        base.mkdir(parents=True, mode=0o700, exist_ok=True)
    except OSError:
        base = Path(tempfile.mkdtemp(prefix=f"ct_jit_cache_{os.getuid()}_"))
    st = base.lstat()
    if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
        raise RuntimeError(f"Unsafe JIT cache path (symlink/non-dir): {base}")
    if hasattr(os, "getuid") and st.st_uid != os.getuid():
        raise RuntimeError(f"Unsafe JIT cache directory owner on {base}")
    if (st.st_mode & 0o077) != 0:
        os.chmod(base, 0o700)
    return base


def _compile_shared(source: str, compiler: str | None, extra_cflags: Iterable[str]) -> Path:
    is_darwin = sys.platform == "darwin"
    ext = ".dylib" if is_darwin else ".so"
    shared_flag = "-dynamiclib" if is_darwin else "-shared"
    cc = _find_compiler(compiler)
    flags = ("-O3", shared_flag, "-fPIC", "-std=c++20", *_darwin_sysroot_flags(cc), *extra_cflags)
    payload = "\n".join((cc, " ".join(flags), source)).encode("utf-8")
    key = hashlib.sha256(payload).hexdigest()[:24]
    cache_dir = _secure_jit_cache_dir()
    so_path = cache_dir / f"ct_dyn_{key}{ext}"
    if so_path.exists():
        st_so = so_path.lstat()
        if stat.S_ISLNK(st_so.st_mode) or (hasattr(os, "getuid") and st_so.st_uid != os.getuid()):
            raise RuntimeError(f"Unsafe cached library: {so_path}")
        return so_path

    tag = f"{os.getpid()}_{uuid.uuid4().hex[:8]}"
    src_path = cache_dir / f"ct_dyn_{key}_{tag}.cpp"
    tmp_so = cache_dir / f"ct_dyn_{key}_{tag}{ext}"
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
    auto_jacobian: bool = False,
    integrator: str = "rk4",
    nq: int | None = None,
    velocity_is_qdot: bool = False,
    preamble: str = "",
    compiler: str | None = None,
    extra_cflags: Iterable[str] = (),
) -> RK4Integrator | SemiImplicitEulerIntegrator | ImplicitEulerIntegrator | ODE45Integrator:
    """Compile a C/C++ continuous ODE (and optional Jacobian) into a native integrator.

    `body` receives `(double t, const Scalar* x, const Scalar* u, Scalar* dx)`
    and writes `nx` state derivatives into `dx[0..nx-1]`.
    Set `auto_jacobian=True` (when `lin_body` is omitted) to automatically
    differentiate `body` via zero-dependency forward dual numbers (`use auto`
    for temporaries and unqualified math calls like `sin`, `cos`, `sqrt`).
    """
    if lin_body.strip():
        lin_sym = "ct_ode_lin"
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
extern "C" void ct_ode_lin(double t, const double* x, const double* u, double* A, double* B) {{
  (void)t;
  (void)x;
  (void)u;
  (void)A;
  (void)B;
{lin_body}
}}
"""
    elif auto_jacobian:
        lin_sym = "ct_ode_lin"
        ntot = nx + nu
        source = f"""#include <cmath>
#include <math.h>
{_DUAL_HEADER}
{preamble}
template <typename Scalar>
static inline void ct_ode_tpl(double t, const Scalar* x, const Scalar* u, Scalar* dx) {{
  using std::sin; using std::cos; using std::tan;
  using std::sinh; using std::cosh; using std::tanh;
  using std::exp; using std::log; using std::sqrt;
  using std::fabs; using std::abs; using std::atan;
  using std::asin; using std::acos; using std::atan2; using std::pow;
  using ct_ad::sin; using ct_ad::cos; using ct_ad::tan;
  using ct_ad::sinh; using ct_ad::cosh; using ct_ad::tanh;
  using ct_ad::exp; using ct_ad::log; using ct_ad::sqrt;
  using ct_ad::fabs; using ct_ad::abs; using ct_ad::atan;
  using ct_ad::asin; using ct_ad::acos; using ct_ad::atan2; using ct_ad::pow;
  (void)t;
  (void)x;
  (void)u;
  (void)dx;
{body}
}}
extern "C" void ct_ode(double t, const double* x, const double* u, double* dx) {{
  ct_ode_tpl<double>(t, x, u, dx);
}}
extern "C" void ct_ode_lin(double t, const double* x, const double* u, double* A, double* B) {{
  constexpr int NX = {nx};
  constexpr int NU = {nu};
  constexpr int NT = {ntot};
  ct_ad::Dual<NT> xd[NX];
  ct_ad::Dual<NT> ud[NU];
  ct_ad::Dual<NT> yd[NX];
  for (int i = 0; i < NX; ++i) xd[i] = ct_ad::Dual<NT>::Seed(x[i], i);
  for (int j = 0; j < NU; ++j) ud[j] = ct_ad::Dual<NT>::Seed(u[j], NX + j);
  ct_ode_tpl<ct_ad::Dual<NT>>(t, xd, ud, yd);
  for (int c = 0; c < NX; ++c) {{
    for (int r = 0; r < NX; ++r) A[c * NX + r] = yd[r].grad[c];
  }}
  for (int c = 0; c < NU; ++c) {{
    for (int r = 0; r < NX; ++r) B[c * NX + r] = yd[r].grad[NX + c];
  }}
}}
"""
    else:
        lin_sym = ""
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
    if kind in ("ode45", "dopri5"):
        return ODE45Integrator.from_c_library(nx, nu, str(so_path), "ct_ode", lin_sym)
    raise ValueError(
        f"Unknown integrator '{integrator}' (expected 'rk4', 'semi_implicit', 'implicit', or 'ode45')"
    )


def compile_discrete_dynamics(
    nx: int,
    nu: int,
    step_body: str,
    *,
    lin_body: str = "",
    auto_jacobian: bool = False,
    preamble: str = "",
    fd_eps: float = 1e-6,
    fd_scheme=None,
    compiler: str | None = None,
    extra_cflags: Iterable[str] = (),
) -> DiscreteDynamics:
    """Compile a C/C++ discrete step (and optional Jacobian) into native DiscreteDynamics."""
    from ._ct import FiniteDiffScheme

    if fd_scheme is None:
        fd_scheme = FiniteDiffScheme.Forward

    if lin_body.strip():
        lin_sym = "ct_lin"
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
extern "C" void ct_lin(double t, const double* x, const double* u, double* A, double* B) {{
  (void)t;
  (void)x;
  (void)u;
  (void)A;
  (void)B;
{lin_body}
}}
"""
    elif auto_jacobian:
        lin_sym = "ct_lin"
        ntot = nx + nu
        source = f"""#include <cmath>
#include <math.h>
{_DUAL_HEADER}
{preamble}
template <typename Scalar>
static inline void ct_step_tpl(double t, const Scalar* x, const Scalar* u, Scalar* x_next) {{
  using std::sin; using std::cos; using std::tan;
  using std::sinh; using std::cosh; using std::tanh;
  using std::exp; using std::log; using std::sqrt;
  using std::fabs; using std::abs; using std::atan;
  using std::asin; using std::acos; using std::atan2; using std::pow;
  using ct_ad::sin; using ct_ad::cos; using ct_ad::tan;
  using ct_ad::sinh; using ct_ad::cosh; using ct_ad::tanh;
  using ct_ad::exp; using ct_ad::log; using ct_ad::sqrt;
  using ct_ad::fabs; using ct_ad::abs; using ct_ad::atan;
  using ct_ad::asin; using ct_ad::acos; using ct_ad::atan2; using ct_ad::pow;
  (void)t;
  (void)x;
  (void)u;
  (void)x_next;
{step_body}
}}
extern "C" void ct_step(double t, const double* x, const double* u, double* x_next) {{
  ct_step_tpl<double>(t, x, u, x_next);
}}
extern "C" void ct_lin(double t, const double* x, const double* u, double* A, double* B) {{
  constexpr int NX = {nx};
  constexpr int NU = {nu};
  constexpr int NT = {ntot};
  ct_ad::Dual<NT> xd[NX];
  ct_ad::Dual<NT> ud[NU];
  ct_ad::Dual<NT> yd[NX];
  for (int i = 0; i < NX; ++i) xd[i] = ct_ad::Dual<NT>::Seed(x[i], i);
  for (int j = 0; j < NU; ++j) ud[j] = ct_ad::Dual<NT>::Seed(u[j], NX + j);
  ct_step_tpl<ct_ad::Dual<NT>>(t, xd, ud, yd);
  for (int c = 0; c < NX; ++c) {{
    for (int r = 0; r < NX; ++r) A[c * NX + r] = yd[r].grad[c];
  }}
  for (int c = 0; c < NU; ++c) {{
    for (int r = 0; r < NX; ++r) B[c * NX + r] = yd[r].grad[NX + c];
  }}
}}
"""
    else:
        lin_sym = ""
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
"""
    so_path = _compile_shared(source, compiler, extra_cflags)
    return DiscreteDynamics.from_c_library(
        nx, nu, str(so_path), "ct_step", lin_sym, fd_eps, fd_scheme
    )
