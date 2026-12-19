#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include "ct/dynamics.hpp"

namespace ct {
namespace ad {

/// Stack-allocated forward-mode automatic differentiation dual number with
/// fixed tangent dimension N. Performs zero heap allocations.
template <int N>
struct Dual {
  static_assert(N > 0, "Dual tangent dimension N must be positive");

  double val = 0.0;
  std::array<double, static_cast<std::size_t>(N)> grad{};

  constexpr Dual() = default;
  constexpr Dual(double v) : val(v) {}  // NOLINT(google-explicit-constructor)

  static Dual Seed(double v, int idx) {
    Dual d(v);
    if (idx >= 0 && idx < N) {
      d.grad[static_cast<std::size_t>(idx)] = 1.0;
    }
    return d;
  }

  Dual operator+() const { return *this; }
  Dual operator-() const {
    Dual r(-val);
    for (int i = 0; i < N; ++i) {
      r.grad[static_cast<std::size_t>(i)] = -grad[static_cast<std::size_t>(i)];
    }
    return r;
  }

  Dual& operator+=(const Dual& rhs) {
    val += rhs.val;
    for (int i = 0; i < N; ++i) {
      grad[static_cast<std::size_t>(i)] +=
          rhs.grad[static_cast<std::size_t>(i)];
    }
    return *this;
  }
  Dual& operator-=(const Dual& rhs) {
    val -= rhs.val;
    for (int i = 0; i < N; ++i) {
      grad[static_cast<std::size_t>(i)] -=
          rhs.grad[static_cast<std::size_t>(i)];
    }
    return *this;
  }
  Dual& operator*=(const Dual& rhs) {
    for (int i = 0; i < N; ++i) {
      grad[static_cast<std::size_t>(i)] =
          grad[static_cast<std::size_t>(i)] * rhs.val +
          val * rhs.grad[static_cast<std::size_t>(i)];
    }
    val *= rhs.val;
    return *this;
  }
  Dual& operator/=(const Dual& rhs) {
    const double inv = 1.0 / rhs.val;
    const double q = val / rhs.val;
    for (int i = 0; i < N; ++i) {
      const double lhs_g = grad[static_cast<std::size_t>(i)];
      const double rhs_g = rhs.grad[static_cast<std::size_t>(i)];
      grad[static_cast<std::size_t>(i)] =
          (lhs_g == 0.0 && rhs_g == 0.0) ? 0.0 : ((lhs_g - q * rhs_g) * inv);
    }
    val = q;
    return *this;
  }

  friend Dual operator+(Dual a, const Dual& b) { return a += b; }
  friend Dual operator-(Dual a, const Dual& b) { return a -= b; }
  friend Dual operator*(Dual a, const Dual& b) { return a *= b; }
  friend Dual operator/(Dual a, const Dual& b) { return a /= b; }

  friend bool operator==(const Dual& a, const Dual& b) {
    return a.val == b.val;
  }
  friend bool operator!=(const Dual& a, const Dual& b) {
    return a.val != b.val;
  }
  friend bool operator<(const Dual& a, const Dual& b) { return a.val < b.val; }
  friend bool operator<=(const Dual& a, const Dual& b) {
    return a.val <= b.val;
  }
  friend bool operator>(const Dual& a, const Dual& b) { return a.val > b.val; }
  friend bool operator>=(const Dual& a, const Dual& b) {
    return a.val >= b.val;
  }
};

namespace ad_detail {

template <int N>
Dual<N> UnaryChain(const Dual<N>& a, double fval, double df) {
  Dual<N> r(fval);
  for (int i = 0; i < N; ++i) {
    const double g = a.grad[static_cast<std::size_t>(i)];
    r.grad[static_cast<std::size_t>(i)] = (g == 0.0) ? 0.0 : (df * g);
  }
  return r;
}

}  // namespace ad_detail

template <int N>
inline Dual<N> sin(const Dual<N>& a) {
  return ad_detail::UnaryChain(a, std::sin(a.val), std::cos(a.val));
}
template <int N>
inline Dual<N> cos(const Dual<N>& a) {
  return ad_detail::UnaryChain(a, std::cos(a.val), -std::sin(a.val));
}
template <int N>
inline Dual<N> tan(const Dual<N>& a) {
  const double c = std::cos(a.val);
  return ad_detail::UnaryChain(a, std::tan(a.val), 1.0 / (c * c));
}
template <int N>
inline Dual<N> sinh(const Dual<N>& a) {
  return ad_detail::UnaryChain(a, std::sinh(a.val), std::cosh(a.val));
}
template <int N>
inline Dual<N> cosh(const Dual<N>& a) {
  return ad_detail::UnaryChain(a, std::cosh(a.val), std::sinh(a.val));
}
template <int N>
inline Dual<N> tanh(const Dual<N>& a) {
  const double c = std::cosh(a.val);
  return ad_detail::UnaryChain(a, std::tanh(a.val), 1.0 / (c * c));
}
template <int N>
inline Dual<N> exp(const Dual<N>& a) {
  const double ev = std::exp(a.val);
  return ad_detail::UnaryChain(a, ev, ev);
}
template <int N>
inline Dual<N> log(const Dual<N>& a) {
  return ad_detail::UnaryChain(a, std::log(a.val), 1.0 / a.val);
}
template <int N>
inline Dual<N> sqrt(const Dual<N>& a) {
  const double sv = std::sqrt(a.val);
  return ad_detail::UnaryChain(a, sv, 0.5 / sv);
}
template <int N>
inline Dual<N> fabs(const Dual<N>& a) {
  return ad_detail::UnaryChain(a, std::abs(a.val), a.val >= 0.0 ? 1.0 : -1.0);
}
template <int N>
inline Dual<N> abs(const Dual<N>& a) {
  return fabs(a);
}
template <int N>
inline Dual<N> asin(const Dual<N>& a) {
  return ad_detail::UnaryChain(a, std::asin(a.val),
                               1.0 / std::sqrt(1.0 - a.val * a.val));
}
template <int N>
inline Dual<N> acos(const Dual<N>& a) {
  return ad_detail::UnaryChain(a, std::acos(a.val),
                               -1.0 / std::sqrt(1.0 - a.val * a.val));
}
template <int N>
inline Dual<N> atan(const Dual<N>& a) {
  return ad_detail::UnaryChain(a, std::atan(a.val),
                               1.0 / (1.0 + a.val * a.val));
}
template <int N>
inline Dual<N> atan2(const Dual<N>& y, const Dual<N>& x) {
  Dual<N> r(std::atan2(y.val, x.val));
  const double s = std::max(std::abs(x.val), std::abs(y.val));
  if (s == 0.0 || !std::isfinite(s)) {
    return r;
  }
  const double xs = x.val / s;
  const double ys = y.val / s;
  const double denom = xs * xs + ys * ys;
  for (int i = 0; i < N; ++i) {
    const double yg = y.grad[static_cast<std::size_t>(i)];
    const double xg = x.grad[static_cast<std::size_t>(i)];
    if (yg == 0.0 && xg == 0.0) {
      r.grad[static_cast<std::size_t>(i)] = 0.0;
    } else {
      r.grad[static_cast<std::size_t>(i)] = ((xs * yg - ys * xg) / denom) / s;
    }
  }
  return r;
}
template <int N>
inline Dual<N> atan2(const Dual<N>& y, double x) {
  return atan2(y, Dual<N>(x));
}
template <int N>
inline Dual<N> atan2(double y, const Dual<N>& x) {
  return atan2(Dual<N>(y), x);
}
template <int N>
inline Dual<N> pow(const Dual<N>& a, double p) {
  const double pv = std::pow(a.val, p);
  const double df = (p == 0.0) ? 0.0 : (p * std::pow(a.val, p - 1.0));
  return ad_detail::UnaryChain(a, pv, df);
}
template <int N>
inline Dual<N> pow(const Dual<N>& a, const Dual<N>& b) {
  const double pv = std::pow(a.val, b.val);
  const double da =
      (b.val == 0.0) ? 0.0 : (b.val * std::pow(a.val, b.val - 1.0));
  double db = 0.0;
  if (a.val > 0.0) {
    db = (pv == 0.0) ? 0.0 : (pv * std::log(a.val));
  } else if (a.val == 0.0) {
    db = (b.val > 0.0) ? 0.0 : std::numeric_limits<double>::quiet_NaN();
  } else {
    db = std::numeric_limits<double>::quiet_NaN();
  }
  Dual<N> r(pv);
  for (int i = 0; i < N; ++i) {
    const double ag = a.grad[static_cast<std::size_t>(i)];
    const double bg = b.grad[static_cast<std::size_t>(i)];
    const double ta = (ag == 0.0) ? 0.0 : (da * ag);
    const double tb = (bg == 0.0) ? 0.0 : (db * bg);
    r.grad[static_cast<std::size_t>(i)] = ta + tb;
  }
  return r;
}
template <int N>
inline Dual<N> pow(double a, const Dual<N>& b) {
  return pow(Dual<N>(a), b);
}

template <int N>
inline bool isfinite(const Dual<N>& a) {
  return std::isfinite(a.val);
}
template <int N>
inline bool isinf(const Dual<N>& a) {
  return std::isinf(a.val);
}
template <int N>
inline bool isnan(const Dual<N>& a) {
  return std::isnan(a.val);
}

}  // namespace ad

using ad::Dual;

/// Builds an exact (ContinuousOdeFn, LinearizeFn) pair from any templated ODE
/// functor `fn(double t, const S* x, const S* u, S* dx)` using zero-malloc
/// forward-mode dual numbers.
template <int Nx, int Nu, typename TemplatedOdeFn>
std::pair<ContinuousOdeFn, LinearizeFn> MakeAutoDiffOde(TemplatedOdeFn fn) {
  static_assert(Nx > 0 && Nu >= 0, "MakeAutoDiffOde dimensions invalid");
  ContinuousOdeFn ode_fn = [fn](double t, const ConstVectorRef& x,
                                const ConstVectorRef& u, VectorRef dx) {
    std::array<double, static_cast<std::size_t>(Nx)> x_arr{};
    std::array<double, static_cast<std::size_t>(Nu)> u_arr{};
    std::array<double, static_cast<std::size_t>(Nx)> dx_arr{};
    for (int i = 0; i < Nx; ++i) x_arr[static_cast<std::size_t>(i)] = x(i);
    for (int j = 0; j < Nu; ++j) u_arr[static_cast<std::size_t>(j)] = u(j);
    fn(t, x_arr.data(), u_arr.data(), dx_arr.data());
    for (int i = 0; i < Nx; ++i) dx(i) = dx_arr[static_cast<std::size_t>(i)];
  };
  LinearizeFn lin_fn = [fn](double t, const ConstVectorRef& x,
                            const ConstVectorRef& u, MatrixRef A, MatrixRef B) {
    constexpr int kDim = Nx + Nu;
    std::array<Dual<kDim>, static_cast<std::size_t>(Nx)> x_ad{};
    std::array<Dual<kDim>, static_cast<std::size_t>(Nu)> u_ad{};
    std::array<Dual<kDim>, static_cast<std::size_t>(Nx)> dx_ad{};
    for (int i = 0; i < Nx; ++i) {
      x_ad[static_cast<std::size_t>(i)] = Dual<kDim>::Seed(x(i), i);
    }
    for (int j = 0; j < Nu; ++j) {
      u_ad[static_cast<std::size_t>(j)] = Dual<kDim>::Seed(u(j), Nx + j);
    }
    fn(t, x_ad.data(), u_ad.data(), dx_ad.data());
    for (int i = 0; i < Nx; ++i) {
      const auto& g = dx_ad[static_cast<std::size_t>(i)].grad;
      for (int c = 0; c < Nx; ++c) {
        A(i, c) = g[static_cast<std::size_t>(c)];
      }
      for (int c = 0; c < Nu; ++c) {
        B(i, c) = g[static_cast<std::size_t>(Nx + c)];
      }
    }
  };
  return {std::move(ode_fn), std::move(lin_fn)};
}

/// Builds a DiscreteDynamics directly from any templated discrete step functor
/// `fn(double t, const S* x, const S* u, S* x_next)` with exact AD Jacobians.
template <int Nx, int Nu, typename TemplatedStepFn>
DiscreteDynamics MakeAutoDiffDiscrete(TemplatedStepFn fn) {
  auto [step_raw, lin_fn] = MakeAutoDiffOde<Nx, Nu>(std::move(fn));
  return DiscreteDynamics(Nx, Nu, std::move(step_raw), std::move(lin_fn));
}

}  // namespace ct
