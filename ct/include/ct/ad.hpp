#pragma once

#include <array>
#include <cmath>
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
  std::array<double, N> grad{};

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
    const double inv2 = inv * inv;
    for (int i = 0; i < N; ++i) {
      grad[static_cast<std::size_t>(i)] =
          (grad[static_cast<std::size_t>(i)] * rhs.val -
           val * rhs.grad[static_cast<std::size_t>(i)]) *
          inv2;
    }
    val *= inv;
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
    r.grad[static_cast<std::size_t>(i)] =
        df * a.grad[static_cast<std::size_t>(i)];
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
  const double denom = x.val * x.val + y.val * y.val;
  Dual<N> r(std::atan2(y.val, x.val));
  for (int i = 0; i < N; ++i) {
    r.grad[static_cast<std::size_t>(i)] =
        (x.val * y.grad[static_cast<std::size_t>(i)] -
         y.val * x.grad[static_cast<std::size_t>(i)]) /
        denom;
  }
  return r;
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
  const double db = pv * std::log(a.val);
  Dual<N> r(pv);
  for (int i = 0; i < N; ++i) {
    r.grad[static_cast<std::size_t>(i)] =
        da * a.grad[static_cast<std::size_t>(i)] +
        db * b.grad[static_cast<std::size_t>(i)];
  }
  return r;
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
  ContinuousOdeFn ode_fn = [fn](double t, const ConstVectorRef& x,
                                const ConstVectorRef& u, VectorRef dx) {
    std::array<double, Nx> x_arr{};
    std::array<double, Nu> u_arr{};
    std::array<double, Nx> dx_arr{};
    for (int i = 0; i < Nx; ++i) x_arr[static_cast<std::size_t>(i)] = x(i);
    for (int j = 0; j < Nu; ++j) u_arr[static_cast<std::size_t>(j)] = u(j);
    fn(t, x_arr.data(), u_arr.data(), dx_arr.data());
    for (int i = 0; i < Nx; ++i) dx(i) = dx_arr[static_cast<std::size_t>(i)];
  };
  LinearizeFn lin_fn = [fn](double t, const ConstVectorRef& x,
                            const ConstVectorRef& u, MatrixRef A, MatrixRef B) {
    constexpr int kDim = Nx + Nu;
    std::array<Dual<kDim>, Nx> x_ad{};
    std::array<Dual<kDim>, Nu> u_ad{};
    std::array<Dual<kDim>, Nx> dx_ad{};
    for (int i = 0; i < Nx; ++i) {
      x_ad[static_cast<std::size_t>(i)] = Dual<kDim>::Seed(x(i), i);
    }
    for (int j = 0; j < Nu; ++j) {
      u_ad[static_cast<std::size_t>(j)] = Dual<kDim>::Seed(u(j), Nx + j);
    }
    fn(t, x_ad.data(), u_ad.data(), dx_ad.data());
    for (int i = 0; i < Nx; ++i) {
      const auto& g = dx_ad[static_cast<std::size_t>(i)].grad;
      for (int c = 0; c < Nx; ++c) A(i, c) = g[static_cast<std::size_t>(c)];
      for (int c = 0; c < Nu; ++c)
        B(i, c) = g[static_cast<std::size_t>(Nx + c)];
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
