#include "ct/cost.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ct {

namespace {

double Sigmoid(double z) {
  if (z >= 0.0) {
    const double ez = std::exp(-z);
    return 1.0 / (1.0 + ez);
  }
  const double ez = std::exp(z);
  return ez / (1.0 + ez);
}

// Numerically stable softplus s(z) = mu * log(1 + exp(z / mu)) and derivatives.
void SoftplusDerivs(double z, double mu, double* val, double* d1, double* d2) {
  const double scaled = z / mu;
  const double sig = Sigmoid(scaled);
  double sp = 0.0;
  if (scaled > 20.0) {
    sp = z;
  } else if (scaled < -30.0) {
    sp = mu * std::exp(scaled);
  } else {
    sp = mu * std::log1p(std::exp(scaled));
  }
  *val = sp;
  *d1 = sig;
  *d2 = (sig * (1.0 - sig)) / mu;
}

// Smooth squared-softplus hinge barrier: 0.5 * weight * sp(violation +
// margin)^2, providing C^infty gradients and strictly positive-semidefinite
// Hessians.
double EvaluateSoftBarrier(const ConstVectorRef& z, const ConstVectorRef& lb,
                           const ConstVectorRef& ub, double weight,
                           double margin, double softness) {
  double v = 0.0;
  for (int i = 0; i < z.size(); ++i) {
    if (std::isfinite(ub(i))) {
      double sp = 0.0, d1 = 0.0, d2 = 0.0;
      SoftplusDerivs(z(i) - (ub(i) - margin), softness, &sp, &d1, &d2);
      v += 0.5 * weight * sp * sp;
    }
    if (std::isfinite(lb(i))) {
      double sp = 0.0, d1 = 0.0, d2 = 0.0;
      SoftplusDerivs((lb(i) + margin) - z(i), softness, &sp, &d1, &d2);
      v += 0.5 * weight * sp * sp;
    }
  }
  return v;
}

void AccumulateSoftBarrierQuad(const ConstVectorRef& z,
                               const ConstVectorRef& lb,
                               const ConstVectorRef& ub, double weight,
                               double margin, double softness, MatrixRef H,
                               VectorRef g) {
  for (int i = 0; i < z.size(); ++i) {
    if (std::isfinite(ub(i))) {
      double sp = 0.0, d1 = 0.0, d2 = 0.0;
      SoftplusDerivs(z(i) - (ub(i) - margin), softness, &sp, &d1, &d2);
      g(i) += weight * sp * d1;
      H(i, i) += weight * (d1 * d1 + sp * d2);
    }
    if (std::isfinite(lb(i))) {
      double sp = 0.0, d1 = 0.0, d2 = 0.0;
      SoftplusDerivs((lb(i) + margin) - z(i), softness, &sp, &d1, &d2);
      g(i) -= weight * sp * d1;
      H(i, i) += weight * (d1 * d1 + sp * d2);
    }
  }
}

void FDQuadraticizeStage(const CostTerm::StageCostFn& fn, int nx, int nu,
                         double fd_eps, double t, const ConstVectorRef& x,
                         const ConstVectorRef& u, VectorRef x_pert,
                         VectorRef u_pert, MatrixRef Q, MatrixRef R,
                         MatrixRef P, VectorRef q, VectorRef r) {
  const double c0 = fn(t, x, u);
  x_pert = x;
  if (nu > 0) {
    u_pert = u;
  }
  Q.setZero();
  R.setZero();
  P.setZero();
  const double eps2 = std::max(1e-4, std::sqrt(fd_eps) * 0.1);

  for (int i = 0; i < nx; ++i) {
    const double h1 = fd_eps * std::max(1.0, std::abs(x(i)));
    x_pert(i) = x(i) + h1;
    const double cp = fn(t, x_pert, u);
    x_pert(i) = x(i) - h1;
    const double cm = fn(t, x_pert, u);
    q(i) = (cp - cm) / (2.0 * h1);

    const double h2 = eps2 * std::max(1.0, std::abs(x(i)));
    x_pert(i) = x(i) + h2;
    const double cpp = fn(t, x_pert, u);
    x_pert(i) = x(i) - h2;
    const double cmm = fn(t, x_pert, u);
    x_pert(i) = x(i);
    Q(i, i) = (cpp - 2.0 * c0 + cmm) / (h2 * h2);

    for (int j = i + 1; j < nx; ++j) {
      const double hj = eps2 * std::max(1.0, std::abs(x(j)));
      x_pert(i) = x(i) + h2;
      x_pert(j) = x(j) + hj;
      const double fpp = fn(t, x_pert, u);
      x_pert(j) = x(j) - hj;
      const double fpm = fn(t, x_pert, u);
      x_pert(i) = x(i) - h2;
      const double fmm = fn(t, x_pert, u);
      x_pert(j) = x(j) + hj;
      const double fmp = fn(t, x_pert, u);
      x_pert(i) = x(i);
      x_pert(j) = x(j);
      const double hij = (fpp - fpm - fmp + fmm) / (4.0 * h2 * hj);
      Q(i, j) = hij;
      Q(j, i) = hij;
    }
  }

  for (int i = 0; i < nu; ++i) {
    const double h1 = fd_eps * std::max(1.0, std::abs(u(i)));
    u_pert(i) = u(i) + h1;
    const double cp = fn(t, x, u_pert);
    u_pert(i) = u(i) - h1;
    const double cm = fn(t, x, u_pert);
    r(i) = (cp - cm) / (2.0 * h1);

    const double h2 = eps2 * std::max(1.0, std::abs(u(i)));
    u_pert(i) = u(i) + h2;
    const double cpp = fn(t, x, u_pert);
    u_pert(i) = u(i) - h2;
    const double cmm = fn(t, x, u_pert);
    u_pert(i) = u(i);
    R(i, i) = (cpp - 2.0 * c0 + cmm) / (h2 * h2);

    for (int j = i + 1; j < nu; ++j) {
      const double hj = eps2 * std::max(1.0, std::abs(u(j)));
      u_pert(i) = u(i) + h2;
      u_pert(j) = u(j) + hj;
      const double fpp = fn(t, x, u_pert);
      u_pert(j) = u(j) - hj;
      const double fpm = fn(t, x, u_pert);
      u_pert(i) = u(i) - h2;
      const double fmm = fn(t, x, u_pert);
      u_pert(j) = u(j) + hj;
      const double fmp = fn(t, x, u_pert);
      u_pert(i) = u(i);
      u_pert(j) = u(j);
      const double hij = (fpp - fpm - fmp + fmm) / (4.0 * h2 * hj);
      R(i, j) = hij;
      R(j, i) = hij;
    }

    for (int j = 0; j < nx; ++j) {
      const double hj = eps2 * std::max(1.0, std::abs(x(j)));
      u_pert(i) = u(i) + h2;
      x_pert(j) = x(j) + hj;
      const double fpp = fn(t, x_pert, u_pert);
      x_pert(j) = x(j) - hj;
      const double fpm = fn(t, x_pert, u_pert);
      u_pert(i) = u(i) - h2;
      const double fmm = fn(t, x_pert, u_pert);
      x_pert(j) = x(j) + hj;
      const double fmp = fn(t, x_pert, u_pert);
      u_pert(i) = u(i);
      x_pert(j) = x(j);
      P(i, j) = (fpp - fpm - fmp + fmm) / (4.0 * h2 * hj);
    }
  }
}

void FDQuadraticizeTerminal(const CostTerm::TerminalCostFn& fn, int nx,
                            double fd_eps, double t, const ConstVectorRef& x,
                            VectorRef x_pert, MatrixRef Qf, VectorRef qf) {
  const double c0 = fn(t, x);
  x_pert = x;
  Qf.setZero();
  const double eps2 = std::max(1e-4, std::sqrt(fd_eps) * 0.1);

  for (int i = 0; i < nx; ++i) {
    const double h1 = fd_eps * std::max(1.0, std::abs(x(i)));
    x_pert(i) = x(i) + h1;
    const double cp = fn(t, x_pert);
    x_pert(i) = x(i) - h1;
    const double cm = fn(t, x_pert);
    qf(i) = (cp - cm) / (2.0 * h1);

    const double h2 = eps2 * std::max(1.0, std::abs(x(i)));
    x_pert(i) = x(i) + h2;
    const double cpp = fn(t, x_pert);
    x_pert(i) = x(i) - h2;
    const double cmm = fn(t, x_pert);
    x_pert(i) = x(i);
    Qf(i, i) = (cpp - 2.0 * c0 + cmm) / (h2 * h2);

    for (int j = i + 1; j < nx; ++j) {
      const double hj = eps2 * std::max(1.0, std::abs(x(j)));
      x_pert(i) = x(i) + h2;
      x_pert(j) = x(j) + hj;
      const double fpp = fn(t, x_pert);
      x_pert(j) = x(j) - hj;
      const double fpm = fn(t, x_pert);
      x_pert(i) = x(i) - h2;
      const double fmm = fn(t, x_pert);
      x_pert(j) = x(j) + hj;
      const double fmp = fn(t, x_pert);
      x_pert(i) = x(i);
      x_pert(j) = x(j);
      const double hij = (fpp - fpm - fmp + fmm) / (4.0 * h2 * hj);
      Qf(i, j) = hij;
      Qf(j, i) = hij;
    }
  }
}

// Maps a rotation matrix R in SO(3) to its axis-angle vector r = log(R)^vee
// and computes the inverse left Jacobian Jl(r)^{-1} so manifold increments
// pull back cleanly to body/spatial angular Jacobians:
//   - small theta (< 1e-6): Taylor expansion avoids 0/0 division
//   - pi singularity (sin_theta <= 1e-6): extracts unit axis from sym(R+I)/2
void So3LogAndLeftJacobianInv(const Matrix& R, Vector& r_out,
                              Matrix& Jl_inv_out) {
  const double trace_val = R(0, 0) + R(1, 1) + R(2, 2);
  const double cos_theta = std::clamp(0.5 * (trace_val - 1.0), -1.0, 1.0);
  const double wx = 0.5 * (R(2, 1) - R(1, 2));
  const double wy = 0.5 * (R(0, 2) - R(2, 0));
  const double wz = 0.5 * (R(1, 0) - R(0, 1));
  const double sin_theta = std::sqrt(wx * wx + wy * wy + wz * wz);
  const double theta = std::atan2(sin_theta, cos_theta);

  if (theta < 1e-6) {
    const double scale = 1.0 + (sin_theta * sin_theta) / 6.0;
    r_out(0) = scale * wx;
    r_out(1) = scale * wy;
    r_out(2) = scale * wz;
  } else if (sin_theta > 1e-6) {
    const double scale = theta / sin_theta;
    r_out(0) = scale * wx;
    r_out(1) = scale * wy;
    r_out(2) = scale * wz;
  } else {
    int max_i = 0;
    if (R(1, 1) > R(0, 0)) {
      max_i = 1;
    }
    if (R(2, 2) > R(max_i, max_i)) {
      max_i = 2;
    }
    const double diag = std::max(0.0, 0.5 * (R(max_i, max_i) + 1.0));
    const double comp = std::sqrt(diag);
    std::array<double, 3> ax = {0.0, 0.0, 0.0};
    if (comp > 1e-12) {
      ax[static_cast<std::size_t>(max_i)] = comp;
      const double inv_2comp = 0.5 / comp;
      for (int j = 0; j < 3; ++j) {
        if (j != max_i) {
          ax[static_cast<std::size_t>(j)] =
              0.5 * (R(max_i, j) + R(j, max_i)) * inv_2comp;
        }
      }
      const double norm =
          std::sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
      if (norm > 1e-12) {
        ax[0] /= norm;
        ax[1] /= norm;
        ax[2] /= norm;
      }
    } else {
      ax[0] = 1.0;
    }
    if (ax[0] * wx + ax[1] * wy + ax[2] * wz < 0.0) {
      ax[0] = -ax[0];
      ax[1] = -ax[1];
      ax[2] = -ax[2];
    }
    r_out(0) = theta * ax[0];
    r_out(1) = theta * ax[1];
    r_out(2) = theta * ax[2];
  }

  double alpha = 1.0 / 12.0;
  const double theta2 = theta * theta;
  if (theta < 1e-4) {
    alpha = 1.0 / 12.0 + theta2 / 720.0;
  } else {
    const double half = 0.5 * theta;
    const double cot_half = std::cos(half) / std::sin(half);
    alpha = (1.0 / theta2) - (cot_half / (2.0 * theta));
  }

  const double rx = r_out(0);
  const double ry = r_out(1);
  const double rz = r_out(2);
  const double rx2 = rx * rx;
  const double ry2 = ry * ry;
  const double rz2 = rz * rz;
  const double rxry = alpha * rx * ry;
  const double rxrz = alpha * rx * rz;
  const double ryrz = alpha * ry * rz;

  Jl_inv_out(0, 0) = 1.0 - alpha * (ry2 + rz2);
  Jl_inv_out(0, 1) = 0.5 * rz + rxry;
  Jl_inv_out(0, 2) = -0.5 * ry + rxrz;
  Jl_inv_out(1, 0) = -0.5 * rz + rxry;
  Jl_inv_out(1, 1) = 1.0 - alpha * (rx2 + rz2);
  Jl_inv_out(1, 2) = 0.5 * rx + ryrz;
  Jl_inv_out(2, 0) = 0.5 * ry + rxrz;
  Jl_inv_out(2, 1) = -0.5 * rx + ryrz;
  Jl_inv_out(2, 2) = 1.0 - alpha * (rx2 + ry2);
}

bool HasNonZeroWeight(const Matrix& W) {
  return W.size() > 0 && W.cwiseAbs().maxCoeff() > 0.0;
}

Matrix NormalizeWeight3x3(const ConstMatrixRef& W, const char* name) {
  if (W.size() == 0) {
    return Matrix::Zero(3, 3);
  }
  detail::CheckShape(W, 3, 3, name);
  detail::CheckFinite(W, name);
  Matrix out(W);
  detail::SymmetrizeInPlace(out);
  return out;
}

}  // namespace

TimeActivation TimeActivation::Constant(double weight) {
  if (!std::isfinite(weight)) {
    throw std::invalid_argument(
        "TimeActivation::Constant weight must be finite");
  }
  TimeActivation a;
  a.kind_ = Kind::kConstant;
  a.p1_ = weight;
  return a;
}

TimeActivation TimeActivation::Single(double t_start, double t_end,
                                      double weight) {
  if (!std::isfinite(t_start) || !std::isfinite(t_end) || t_end < t_start ||
      !std::isfinite(weight)) {
    throw std::invalid_argument(
        "TimeActivation::Single requires finite t_start <= t_end and finite "
        "weight");
  }
  TimeActivation a;
  a.kind_ = Kind::kSingle;
  a.p1_ = t_start;
  a.p2_ = t_end;
  a.p3_ = weight;
  return a;
}

TimeActivation TimeActivation::Barrier(double t_start, double t_end,
                                       double steepness, double weight) {
  if (!std::isfinite(t_start) || !std::isfinite(t_end) || t_end < t_start ||
      !std::isfinite(steepness) || steepness <= 0.0 || !std::isfinite(weight)) {
    throw std::invalid_argument(
        "TimeActivation::Barrier requires finite t_start <= t_end, steepness "
        "> 0, and finite weight");
  }
  TimeActivation a;
  a.kind_ = Kind::kBarrier;
  a.p1_ = t_start;
  a.p2_ = t_end;
  a.p3_ = steepness;
  a.p4_ = weight;
  return a;
}

TimeActivation TimeActivation::Linear(double t_start, double t_end,
                                      double v_start, double v_end,
                                      bool clamp) {
  if (!std::isfinite(t_start) || !std::isfinite(t_end) || t_end <= t_start ||
      !std::isfinite(v_start) || !std::isfinite(v_end)) {
    throw std::invalid_argument(
        "TimeActivation::Linear requires finite t_start < t_end and values");
  }
  TimeActivation a;
  a.kind_ = Kind::kLinear;
  a.p1_ = t_start;
  a.p2_ = t_end;
  a.p3_ = v_start;
  a.p4_ = v_end;
  a.clamp_ = clamp;
  return a;
}

TimeActivation TimeActivation::Periodic(double period, double duty,
                                        double phase, double active_weight,
                                        double inactive_weight) {
  if (!std::isfinite(period) || period <= 0.0 || !std::isfinite(duty) ||
      duty < 0.0 || duty > 1.0 || !std::isfinite(phase) ||
      !std::isfinite(active_weight) || !std::isfinite(inactive_weight)) {
    throw std::invalid_argument(
        "TimeActivation::Periodic requires finite period > 0, duty in [0, 1], "
        "and finite weights");
  }
  TimeActivation a;
  a.kind_ = Kind::kPeriodic;
  a.p1_ = period;
  a.p2_ = duty;
  a.p3_ = phase;
  a.p4_ = active_weight;
  a.weights_.push_back(inactive_weight);
  return a;
}

TimeActivation TimeActivation::RBFGauss(std::vector<double> centers,
                                        double width, double amplitude,
                                        std::vector<double> weights) {
  if (centers.empty() || !std::isfinite(width) || width <= 0.0) {
    throw std::invalid_argument(
        "TimeActivation::RBFGauss requires non-empty centers and width > 0");
  }
  if (!weights.empty() && weights.size() != centers.size()) {
    throw std::invalid_argument(
        "TimeActivation::RBFGauss weights size must match centers size");
  }
  TimeActivation a;
  a.kind_ = Kind::kRBFGauss;
  a.centers_ = std::move(centers);
  a.weights_ = weights.empty() ? std::vector<double>(a.centers_.size(), 1.0)
                               : std::move(weights);
  a.p1_ = width;
  a.p2_ = amplitude;
  return a;
}

TimeActivation TimeActivation::Custom(CustomFn fn) {
  if (!fn) {
    throw std::invalid_argument("TimeActivation::Custom fn must not be empty");
  }
  TimeActivation a;
  a.kind_ = Kind::kCustom;
  a.custom_fn_ = std::move(fn);
  return a;
}

double TimeActivation::Eval(double t) const {
  switch (kind_) {
    case Kind::kConstant:
      return p1_;
    case Kind::kSingle:
      return (t >= p1_ && t <= p2_) ? p3_ : 0.0;
    case Kind::kBarrier:
      return p4_ * Sigmoid(p3_ * (t - p1_)) * Sigmoid(p3_ * (p2_ - t));
    case Kind::kLinear: {
      double s = (t - p1_) / (p2_ - p1_);
      if (clamp_) {
        s = std::clamp(s, 0.0, 1.0);
      }
      return p3_ + s * (p4_ - p3_);
    }
    case Kind::kPeriodic: {
      const double inactive_w = weights_.empty() ? 0.0 : weights_[0];
      if (p2_ >= 1.0) {
        return p4_;
      }
      if (p2_ <= 0.0) {
        return inactive_w;
      }
      double rem = std::fmod(t - p3_, p1_);
      if (rem < 0.0) {
        rem += p1_;
      }
      const double frac = rem / p1_;
      return (frac < p2_) ? p4_ : inactive_w;
    }
    case Kind::kRBFGauss: {
      const double inv_2var = 0.5 / (p1_ * p1_);
      double acc = 0.0;
      for (std::size_t i = 0; i < centers_.size(); ++i) {
        const double dt = t - centers_[i];
        acc += weights_[i] * std::exp(-dt * dt * inv_2var);
      }
      return p2_ * acc;
    }
    case Kind::kCustom:
      return custom_fn_(t);
  }
  return 1.0;
}

CostTerm CostTerm::Quadratic(const ConstMatrixRef& Q, const ConstMatrixRef& R,
                             const ConstVectorRef& x_ref,
                             const ConstVectorRef& u_ref,
                             const ConstMatrixRef& P,
                             const ConstMatrixRef& Qf) {
  detail::CheckSquare(Q, "Q");
  detail::CheckSquare(R, "R");
  const int nx = static_cast<int>(Q.rows());
  const int nu = static_cast<int>(R.rows());

  CostTerm term;
  term.kind_ = Kind::kQuadratic;
  term.nx_ = nx;
  term.nu_ = nu;
  term.Q_ = 0.5 * (Q + Q.transpose());
  term.R_ = 0.5 * (R + R.transpose());

  if (Qf.size() > 0) {
    detail::CheckShape(Qf, nx, nx, "Qf");
    term.Qf_ = 0.5 * (Qf + Qf.transpose());
  } else {
    term.Qf_ = term.Q_;
  }

  if (P.size() > 0) {
    detail::CheckShape(P, nu, nx, "P");
    term.P_ = P;
    term.has_cross_ = true;
  } else {
    term.P_ = Matrix::Zero(nu, nx);
    term.has_cross_ = false;
  }

  if (x_ref.size() > 0) {
    detail::CheckSize(x_ref, nx, "x_ref");
    term.x_ref_ = x_ref;
  } else {
    term.x_ref_ = Vector::Zero(nx);
  }
  if (u_ref.size() > 0) {
    detail::CheckSize(u_ref, nu, "u_ref");
    term.u_ref_ = u_ref;
  } else {
    term.u_ref_ = Vector::Zero(nu);
  }

  term.dx_.resize(nx);
  term.du_.resize(nu);
  term.tmp_x_.resize(nx);
  term.tmp_u_.resize(nu);
  return term;
}

CostTerm CostTerm::QuadraticTimeVarying(const ConstMatrixRef& Q,
                                        const ConstMatrixRef& R,
                                        TimeRefFn ref_fn,
                                        const ConstMatrixRef& Qf,
                                        const ConstMatrixRef& P) {
  if (!ref_fn) {
    throw std::invalid_argument(
        "CostTerm::QuadraticTimeVarying requires non-empty ref_fn");
  }
  CostTerm term = Quadratic(Q, R, Vector(), Vector(), P, Qf);
  term.kind_ = Kind::kQuadraticTimeVarying;
  term.ref_fn_ = std::move(ref_fn);
  term.x_ref_buf_ = Vector::Zero(term.nx_);
  term.u_ref_buf_ = Vector::Zero(term.nu_);
  return term;
}

CostTerm CostTerm::SmoothAbs(const ConstVectorRef& weights_x,
                             const ConstVectorRef& weights_u,
                             const ConstVectorRef& x_ref,
                             const ConstVectorRef& u_ref, double alpha) {
  const int nx = static_cast<int>(weights_x.size());
  detail::CheckPositive(nx, "weights_x size");
  int nu = 0;
  if (weights_u.size() > 0) {
    nu = static_cast<int>(weights_u.size());
  } else if (u_ref.size() > 0) {
    nu = static_cast<int>(u_ref.size());
  }
  if (!std::isfinite(alpha) || alpha <= 0.0) {
    throw std::invalid_argument("CostTerm::SmoothAbs alpha must be finite > 0");
  }

  CostTerm term;
  term.kind_ = Kind::kSmoothAbs;
  term.nx_ = nx;
  term.nu_ = nu;
  term.weights_x_ = weights_x;
  term.weights_u_ =
      (weights_u.size() > 0) ? Vector(weights_u) : Vector::Zero(nu);
  term.x_ref_ = (x_ref.size() > 0) ? Vector(x_ref) : Vector::Zero(nx);
  term.u_ref_ = (u_ref.size() > 0) ? Vector(u_ref) : Vector::Zero(nu);
  detail::CheckSize(term.x_ref_, nx, "x_ref");
  detail::CheckSize(term.u_ref_, nu, "u_ref");
  term.scalar1_ = alpha;
  term.dx_.resize(nx);
  term.du_.resize(nu);
  return term;
}

CostTerm CostTerm::StateBarrier(const ConstVectorRef& lb,
                                const ConstVectorRef& ub, double weight,
                                double margin, double softness) {
  const int nx = static_cast<int>(lb.size());
  detail::CheckPositive(nx, "lb size");
  detail::CheckBounds(lb, ub, nx, "StateBarrier");
  if (!std::isfinite(weight) || weight < 0.0 || !std::isfinite(margin) ||
      margin < 0.0 || !std::isfinite(softness) || softness <= 0.0) {
    throw std::invalid_argument(
        "CostTerm::StateBarrier requires finite weight >= 0, margin >= 0, "
        "softness > 0");
  }

  CostTerm term;
  term.kind_ = Kind::kStateBarrier;
  term.nx_ = nx;
  term.nu_ = 0;
  term.lb_ = lb;
  term.ub_ = ub;
  term.scalar1_ = weight;
  term.scalar2_ = margin;
  term.scalar3_ = softness;
  return term;
}

CostTerm CostTerm::ControlBarrier(const ConstVectorRef& lb,
                                  const ConstVectorRef& ub, double weight,
                                  double margin, double softness) {
  const int nu = static_cast<int>(lb.size());
  detail::CheckPositive(nu, "lb size");
  detail::CheckBounds(lb, ub, nu, "ControlBarrier");
  if (!std::isfinite(weight) || weight < 0.0 || !std::isfinite(margin) ||
      margin < 0.0 || !std::isfinite(softness) || softness <= 0.0) {
    throw std::invalid_argument(
        "CostTerm::ControlBarrier requires finite weight >= 0, margin >= 0, "
        "softness > 0");
  }

  CostTerm term;
  term.kind_ = Kind::kControlBarrier;
  term.nx_ = 0;
  term.nu_ = nu;
  term.lb_ = lb;
  term.ub_ = ub;
  term.scalar1_ = weight;
  term.scalar2_ = margin;
  term.scalar3_ = softness;
  return term;
}

CostTerm CostTerm::Mixed(const ConstMatrixRef& M_xu,
                         const ConstVectorRef& x_ref,
                         const ConstVectorRef& u_ref) {
  const int nu = static_cast<int>(M_xu.rows());
  const int nx = static_cast<int>(M_xu.cols());
  detail::CheckPositive(nx, "M_xu cols");
  detail::CheckPositive(nu, "M_xu rows");

  CostTerm term;
  term.kind_ = Kind::kMixed;
  term.nx_ = nx;
  term.nu_ = nu;
  term.P_ = M_xu;
  term.has_cross_ = true;
  term.x_ref_ = (x_ref.size() > 0) ? Vector(x_ref) : Vector::Zero(nx);
  term.u_ref_ = (u_ref.size() > 0) ? Vector(u_ref) : Vector::Zero(nu);
  detail::CheckSize(term.x_ref_, nx, "x_ref");
  detail::CheckSize(term.u_ref_, nu, "u_ref");
  term.dx_.resize(nx);
  term.du_.resize(nu);
  term.tmp_u_.resize(nu);
  return term;
}

CostTerm CostTerm::Linear(const ConstVectorRef& c_x,
                          const ConstVectorRef& c_u) {
  const int nx = static_cast<int>(c_x.size());
  detail::CheckPositive(nx, "c_x size");
  const int nu = static_cast<int>(c_u.size());

  CostTerm term;
  term.kind_ = Kind::kLinear;
  term.nx_ = nx;
  term.nu_ = nu;
  term.weights_x_ = c_x;
  term.weights_u_ = (nu > 0) ? Vector(c_u) : Vector();
  return term;
}

CostTerm CostTerm::Custom(int nx, int nu, StageCostFn stage_fn,
                          TerminalCostFn terminal_fn, StageQuadFn stage_quad_fn,
                          TerminalQuadFn terminal_quad_fn, double fd_eps) {
  detail::CheckPositive(nx, "nx");
  detail::CheckNonNegative(nu, "nu");
  if (!stage_fn && !terminal_fn) {
    throw std::invalid_argument(
        "CostTerm::Custom requires at least stage_fn or terminal_fn");
  }
  if (fd_eps <= 0.0) {
    throw std::invalid_argument("fd_eps must be > 0");
  }
  CostTerm term;
  term.kind_ = Kind::kCustom;
  term.nx_ = nx;
  term.nu_ = nu;
  term.stage_fn_ = std::move(stage_fn);
  term.terminal_fn_ = std::move(terminal_fn);
  term.stage_quad_fn_ = std::move(stage_quad_fn);
  term.terminal_quad_fn_ = std::move(terminal_quad_fn);
  term.fd_eps_ = fd_eps;
  term.x_pert_.resize(nx);
  term.u_pert_.resize(nu);
  return term;
}

namespace {

void InitTaskSpaceBuffers(
    CostTerm* term, int nx, int nu, const ConstMatrixRef& Q_pos,
    const ConstMatrixRef& Q_rot, const ConstVectorRef& p_ref,
    const ConstMatrixRef& R_ref, const ConstMatrixRef& Qf_pos,
    const ConstMatrixRef& Qf_rot, bool with_rot, Matrix* Q_pos_out,
    Matrix* Q_rot_out, Matrix* Qf_pos_out, Matrix* Qf_rot_out,
    Vector* p_ref_out, Matrix* R_ref_out, bool* has_stage, bool* has_terminal) {
  detail::CheckPositive(nx, "nx");
  detail::CheckNonNegative(nu, "nu");
  *Q_pos_out = NormalizeWeight3x3(Q_pos, "Q_pos");
  *Qf_pos_out = NormalizeWeight3x3(Qf_pos, "Qf_pos");
  if (with_rot) {
    *Q_rot_out = NormalizeWeight3x3(Q_rot, "Q_rot");
    *Qf_rot_out = NormalizeWeight3x3(Qf_rot, "Qf_rot");
  } else {
    *Q_rot_out = Matrix::Zero(3, 3);
    *Qf_rot_out = Matrix::Zero(3, 3);
  }
  if (p_ref.size() > 0) {
    detail::CheckSize(p_ref, 3, "p_ref");
    *p_ref_out = p_ref;
  } else {
    *p_ref_out = Vector::Zero(3);
  }
  if (with_rot && R_ref.size() > 0) {
    detail::CheckShape(R_ref, 3, 3, "R_ref");
    *R_ref_out = R_ref;
  } else {
    *R_ref_out = Matrix::Identity(3, 3);
  }
  *has_stage = HasNonZeroWeight(*Q_pos_out) ||
               (with_rot && HasNonZeroWeight(*Q_rot_out));
  *has_terminal = HasNonZeroWeight(*Qf_pos_out) ||
                  (with_rot && HasNonZeroWeight(*Qf_rot_out));
  (void)term;
}

}  // namespace

CostTerm CostTerm::TaskSpacePosition(int nx, int nu, TaskPosJacFn pos_fn,
                                     const ConstMatrixRef& Q_pos,
                                     const ConstVectorRef& p_ref,
                                     const ConstMatrixRef& Qf_pos) {
  if (!pos_fn) {
    throw std::invalid_argument(
        "CostTerm::TaskSpacePosition requires non-empty pos_fn");
  }
  CostTerm term;
  term.kind_ = Kind::kTaskSpacePose;
  term.nx_ = nx;
  term.nu_ = nu;
  term.has_task_rot_ = false;
  InitTaskSpaceBuffers(&term, nx, nu, Q_pos, Matrix(), p_ref, Matrix(), Qf_pos,
                       Matrix(), false, &term.Q_, &term.task_Q_rot_, &term.Qf_,
                       &term.task_Qf_rot_, &term.task_p_ref_, &term.task_R_ref_,
                       &term.has_task_stage_, &term.has_task_terminal_);
  term.task_pos_fn_ = std::move(pos_fn);
  term.task_p_ = Vector::Zero(3);
  term.task_e_pos_ = Vector::Zero(3);
  term.task_tmp3_ = Vector::Zero(3);
  term.task_J_pos_ = Matrix::Zero(3, nx);
  term.task_QJ_ = Matrix::Zero(3, nx);
  return term;
}

CostTerm CostTerm::TaskSpacePositionTimeVarying(int nx, int nu,
                                                TaskPosJacFn pos_fn,
                                                const ConstMatrixRef& Q_pos,
                                                TaskPosRefFn ref_fn,
                                                const ConstMatrixRef& Qf_pos) {
  if (!ref_fn) {
    throw std::invalid_argument(
        "CostTerm::TaskSpacePositionTimeVarying requires non-empty ref_fn");
  }
  CostTerm term =
      TaskSpacePosition(nx, nu, std::move(pos_fn), Q_pos, Vector(), Qf_pos);
  term.task_pos_ref_fn_ = std::move(ref_fn);
  return term;
}

CostTerm CostTerm::TaskSpacePose(int nx, int nu, TaskPoseJacFn pose_fn,
                                 const ConstMatrixRef& Q_pos,
                                 const ConstMatrixRef& Q_rot,
                                 const ConstVectorRef& p_ref,
                                 const ConstMatrixRef& R_ref,
                                 const ConstMatrixRef& Qf_pos,
                                 const ConstMatrixRef& Qf_rot) {
  if (!pose_fn) {
    throw std::invalid_argument(
        "CostTerm::TaskSpacePose requires non-empty pose_fn");
  }
  CostTerm term;
  term.kind_ = Kind::kTaskSpacePose;
  term.nx_ = nx;
  term.nu_ = nu;
  term.has_task_rot_ = true;
  InitTaskSpaceBuffers(&term, nx, nu, Q_pos, Q_rot, p_ref, R_ref, Qf_pos,
                       Qf_rot, true, &term.Q_, &term.task_Q_rot_, &term.Qf_,
                       &term.task_Qf_rot_, &term.task_p_ref_, &term.task_R_ref_,
                       &term.has_task_stage_, &term.has_task_terminal_);
  term.task_pose_fn_ = std::move(pose_fn);
  term.task_p_ = Vector::Zero(3);
  term.task_e_pos_ = Vector::Zero(3);
  term.task_e_rot_ = Vector::Zero(3);
  term.task_tmp3_ = Vector::Zero(3);
  term.task_R_ = Matrix::Identity(3, 3);
  term.task_R_err_ = Matrix::Identity(3, 3);
  term.task_Jl_inv_ = Matrix::Identity(3, 3);
  term.task_J_pos_ = Matrix::Zero(3, nx);
  term.task_J_rot_ = Matrix::Zero(3, nx);
  term.task_J_eff_ = Matrix::Zero(3, nx);
  term.task_QJ_ = Matrix::Zero(3, nx);
  return term;
}

CostTerm CostTerm::TaskSpacePoseTimeVarying(
    int nx, int nu, TaskPoseJacFn pose_fn, const ConstMatrixRef& Q_pos,
    const ConstMatrixRef& Q_rot, TaskPoseRefFn ref_fn,
    const ConstMatrixRef& Qf_pos, const ConstMatrixRef& Qf_rot) {
  if (!ref_fn) {
    throw std::invalid_argument(
        "CostTerm::TaskSpacePoseTimeVarying requires non-empty ref_fn");
  }
  CostTerm term = TaskSpacePose(nx, nu, std::move(pose_fn), Q_pos, Q_rot,
                                Vector(), Matrix(), Qf_pos, Qf_rot);
  term.task_pose_ref_fn_ = std::move(ref_fn);
  return term;
}

CostTerm CostTerm::FeedforwardControl(int nx, int nu, const ConstMatrixRef& R,
                                      FeedforwardCtrlFn u_ff_fn,
                                      bool use_state_jacobian) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  detail::CheckShape(R, nu, nu, "R");
  detail::CheckFinite(R, "R");
  if (!u_ff_fn) {
    throw std::invalid_argument(
        "CostTerm::FeedforwardControl requires non-empty u_ff_fn");
  }
  CostTerm term;
  term.kind_ = Kind::kFeedforwardControl;
  term.nx_ = nx;
  term.nu_ = nu;
  term.R_ = R;
  detail::SymmetrizeInPlace(term.R_);
  term.use_ff_jac_ = use_state_jacobian;
  term.ff_ctrl_fn_ = std::move(u_ff_fn);
  term.u_ref_buf_ = Vector::Zero(nu);
  term.du_ = Vector::Zero(nu);
  term.tmp_u_ = Vector::Zero(nu);
  term.ff_J_uff_ = Matrix::Zero(nu, nx);
  term.ff_Jx_ = Matrix::Zero(nu, nx);
  term.ff_RJ_ = Matrix::Zero(nu, nx);
  return term;
}

void CostTerm::EvalTaskSpaceKinematics(double t,
                                       const ConstVectorRef& x) const {
  if (has_task_rot_) {
    task_pose_fn_(x, VectorRef(task_p_), MatrixRef(task_R_),
                  MatrixRef(task_J_pos_), MatrixRef(task_J_rot_));
    if (task_pose_ref_fn_) {
      task_pose_ref_fn_(t, VectorRef(task_p_ref_), MatrixRef(task_R_ref_));
    }
    task_e_pos_.noalias() = task_p_ - task_p_ref_;
    task_R_err_.noalias() = task_R_ * task_R_ref_.transpose();
    So3LogAndLeftJacobianInv(task_R_err_, task_e_rot_, task_Jl_inv_);
  } else {
    task_pos_fn_(x, VectorRef(task_p_), MatrixRef(task_J_pos_));
    if (task_pos_ref_fn_) {
      task_pos_ref_fn_(t, VectorRef(task_p_ref_));
    }
    task_e_pos_.noalias() = task_p_ - task_p_ref_;
  }
}

double CostTerm::EvaluateTaskSpace(double t, const ConstVectorRef& x,
                                   const Matrix& W_pos,
                                   const Matrix& W_rot) const {
  EvalTaskSpaceKinematics(t, x);
  task_tmp3_.noalias() = W_pos * task_e_pos_;
  double v = 0.5 * task_e_pos_.dot(task_tmp3_);
  if (has_task_rot_) {
    task_tmp3_.noalias() = W_rot * task_e_rot_;
    v += 0.5 * task_e_rot_.dot(task_tmp3_);
  }
  return v;
}

// Gauss-Newton pull-back of SE(3) task-space pose error
// [p - p_ref; log(R R_ref^T)^vee] into state space:
//   J_rot_eff = Jl(e_rot)^{-1} * J_rot
//   q += J_pos^T W_pos e_pos + J_rot_eff^T W_rot e_rot,
//   Q += J_pos^T W_pos J_pos + J_rot_eff^T W_rot J_rot_eff.
void CostTerm::QuadraticizeTaskSpace(double t, const ConstVectorRef& x,
                                     const Matrix& W_pos, const Matrix& W_rot,
                                     MatrixRef Q_out, VectorRef q_out) const {
  EvalTaskSpaceKinematics(t, x);
  task_tmp3_.noalias() = W_pos * task_e_pos_;
  q_out.noalias() = task_J_pos_.transpose() * task_tmp3_;
  task_QJ_.noalias() = W_pos * task_J_pos_;
  Q_out.noalias() = task_J_pos_.transpose() * task_QJ_;
  if (has_task_rot_) {
    task_J_eff_.noalias() = task_Jl_inv_ * task_J_rot_;
    task_tmp3_.noalias() = W_rot * task_e_rot_;
    q_out.noalias() += task_J_eff_.transpose() * task_tmp3_;
    task_QJ_.noalias() = W_rot * task_J_eff_;
    Q_out.noalias() += task_J_eff_.transpose() * task_QJ_;
  }
}

double CostTerm::EvaluateStage(double t, const ConstVectorRef& x,
                               const ConstVectorRef& u) const {
  if (nx_ > 0) {
    detail::CheckSize(x, nx_, "x");
  }
  if (nu_ > 0) {
    detail::CheckSize(u, nu_, "u");
  }
  switch (kind_) {
    case Kind::kQuadratic: {
      dx_.noalias() = x - x_ref_;
      du_.noalias() = u - u_ref_;
      tmp_x_.noalias() = Q_ * dx_;
      tmp_u_.noalias() = R_ * du_;
      double v = 0.5 * dx_.dot(tmp_x_) + 0.5 * du_.dot(tmp_u_);
      if (has_cross_) {
        tmp_u_.noalias() = P_ * dx_;
        v += du_.dot(tmp_u_);
      }
      return v;
    }
    case Kind::kQuadraticTimeVarying: {
      x_ref_buf_.setZero();
      u_ref_buf_.setZero();
      ref_fn_(t, VectorRef(x_ref_buf_), VectorRef(u_ref_buf_));
      dx_.noalias() = x - x_ref_buf_;
      du_.noalias() = u - u_ref_buf_;
      tmp_x_.noalias() = Q_ * dx_;
      tmp_u_.noalias() = R_ * du_;
      double v = 0.5 * dx_.dot(tmp_x_) + 0.5 * du_.dot(tmp_u_);
      if (has_cross_) {
        tmp_u_.noalias() = P_ * dx_;
        v += du_.dot(tmp_u_);
      }
      return v;
    }
    case Kind::kSmoothAbs: {
      dx_.noalias() = x - x_ref_;
      double v = 0.0;
      const double a = scalar1_;
      const double a2 = a * a;
      for (int i = 0; i < nx_; ++i) {
        v += weights_x_(i) * (std::sqrt(dx_(i) * dx_(i) + a2) - a);
      }
      if (nu_ > 0) {
        du_.noalias() = u - u_ref_;
        for (int i = 0; i < nu_; ++i) {
          v += weights_u_(i) * (std::sqrt(du_(i) * du_(i) + a2) - a);
        }
      }
      return v;
    }
    case Kind::kStateBarrier:
      return EvaluateSoftBarrier(x, lb_, ub_, scalar1_, scalar2_, scalar3_);
    case Kind::kControlBarrier:
      return EvaluateSoftBarrier(u, lb_, ub_, scalar1_, scalar2_, scalar3_);
    case Kind::kMixed: {
      dx_.noalias() = x - x_ref_;
      du_.noalias() = u - u_ref_;
      tmp_u_.noalias() = P_ * dx_;
      return du_.dot(tmp_u_);
    }
    case Kind::kLinear: {
      double v = weights_x_.dot(x);
      if (nu_ > 0) {
        v += weights_u_.dot(u);
      }
      return v;
    }
    case Kind::kCustom:
      return stage_fn_ ? stage_fn_(t, x, u) : 0.0;
    case Kind::kTaskSpacePose:
      return has_task_stage_ ? EvaluateTaskSpace(t, x, Q_, task_Q_rot_) : 0.0;
    case Kind::kFeedforwardControl: {
      ff_J_uff_.setZero();
      ff_ctrl_fn_(t, x, VectorRef(u_ref_buf_), MatrixRef(ff_J_uff_));
      du_.noalias() = u - u_ref_buf_;
      tmp_u_.noalias() = R_ * du_;
      return 0.5 * du_.dot(tmp_u_);
    }
  }
  return 0.0;
}

double CostTerm::EvaluateTerminal(double t, const ConstVectorRef& x) const {
  if (nx_ > 0) {
    detail::CheckSize(x, nx_, "x");
  }
  switch (kind_) {
    case Kind::kQuadratic: {
      dx_.noalias() = x - x_ref_;
      tmp_x_.noalias() = Qf_ * dx_;
      return 0.5 * dx_.dot(tmp_x_);
    }
    case Kind::kQuadraticTimeVarying: {
      x_ref_buf_.setZero();
      u_ref_buf_.setZero();
      ref_fn_(t, VectorRef(x_ref_buf_), VectorRef(u_ref_buf_));
      dx_.noalias() = x - x_ref_buf_;
      tmp_x_.noalias() = Qf_ * dx_;
      return 0.5 * dx_.dot(tmp_x_);
    }
    case Kind::kSmoothAbs: {
      dx_.noalias() = x - x_ref_;
      double v = 0.0;
      const double a = scalar1_;
      const double a2 = a * a;
      for (int i = 0; i < nx_; ++i) {
        v += weights_x_(i) * (std::sqrt(dx_(i) * dx_(i) + a2) - a);
      }
      return v;
    }
    case Kind::kStateBarrier:
      return EvaluateSoftBarrier(x, lb_, ub_, scalar1_, scalar2_, scalar3_);
    case Kind::kControlBarrier:
    case Kind::kMixed:
      return 0.0;
    case Kind::kLinear:
      return weights_x_.dot(x);
    case Kind::kCustom:
      if (terminal_fn_) {
        return terminal_fn_(t, x);
      }
      return 0.0;
    case Kind::kTaskSpacePose:
      return has_task_terminal_ ? EvaluateTaskSpace(t, x, Qf_, task_Qf_rot_)
                                : 0.0;
    case Kind::kFeedforwardControl:
      return 0.0;
  }
  return 0.0;
}

void CostTerm::QuadraticizeStage(double t, const ConstVectorRef& x,
                                 const ConstVectorRef& u, MatrixRef Q,
                                 MatrixRef R, MatrixRef P, VectorRef q,
                                 VectorRef r) const {
  const int target_nu = static_cast<int>(R.rows());
  Q.setZero();
  R.setZero();
  P.setZero();
  q.setZero();
  r.setZero();

  switch (kind_) {
    case Kind::kQuadratic: {
      dx_.noalias() = x - x_ref_;
      du_.noalias() = u - u_ref_;
      Q = Q_;
      R = R_;
      P = P_;
      q.noalias() = Q_ * dx_;
      r.noalias() = R_ * du_;
      if (has_cross_) {
        q.noalias() += P_.transpose() * du_;
        r.noalias() += P_ * dx_;
      }
      return;
    }
    case Kind::kQuadraticTimeVarying: {
      x_ref_buf_.setZero();
      u_ref_buf_.setZero();
      ref_fn_(t, VectorRef(x_ref_buf_), VectorRef(u_ref_buf_));
      dx_.noalias() = x - x_ref_buf_;
      du_.noalias() = u - u_ref_buf_;
      Q = Q_;
      R = R_;
      P = P_;
      q.noalias() = Q_ * dx_;
      r.noalias() = R_ * du_;
      if (has_cross_) {
        q.noalias() += P_.transpose() * du_;
        r.noalias() += P_ * dx_;
      }
      return;
    }
    case Kind::kSmoothAbs: {
      dx_.noalias() = x - x_ref_;
      const double a2 = scalar1_ * scalar1_;
      for (int i = 0; i < nx_; ++i) {
        const double s = std::sqrt(dx_(i) * dx_(i) + a2);
        q(i) = weights_x_(i) * (dx_(i) / s);
        Q(i, i) = weights_x_(i) * (a2 / (s * s * s));
      }
      if (nu_ > 0 && target_nu == nu_) {
        du_.noalias() = u - u_ref_;
        for (int i = 0; i < nu_; ++i) {
          const double s = std::sqrt(du_(i) * du_(i) + a2);
          r(i) = weights_u_(i) * (du_(i) / s);
          R(i, i) = weights_u_(i) * (a2 / (s * s * s));
        }
      }
      return;
    }
    case Kind::kStateBarrier:
      AccumulateSoftBarrierQuad(x, lb_, ub_, scalar1_, scalar2_, scalar3_, Q,
                                q);
      return;
    case Kind::kControlBarrier:
      if (target_nu == nu_) {
        AccumulateSoftBarrierQuad(u, lb_, ub_, scalar1_, scalar2_, scalar3_, R,
                                  r);
      }
      return;
    case Kind::kMixed: {
      dx_.noalias() = x - x_ref_;
      du_.noalias() = u - u_ref_;
      P = P_;
      q.noalias() = P_.transpose() * du_;
      r.noalias() = P_ * dx_;
      return;
    }
    case Kind::kLinear: {
      q = weights_x_;
      if (nu_ > 0 && target_nu == nu_) {
        r = weights_u_;
      }
      return;
    }
    case Kind::kCustom:
      if (stage_quad_fn_) {
        stage_quad_fn_(t, x, u, Q, R, P, q, r);
      } else if (stage_fn_) {
        FDQuadraticizeStage(stage_fn_, nx_, nu_, fd_eps_, t, x, u,
                            VectorRef(x_pert_), VectorRef(u_pert_), Q, R, P, q,
                            r);
      }
      return;
    case Kind::kTaskSpacePose:
      if (has_task_stage_) {
        QuadraticizeTaskSpace(t, x, Q_, task_Q_rot_, Q, q);
      }
      return;
    case Kind::kFeedforwardControl: {
      if (target_nu != nu_) {
        return;
      }
      ff_J_uff_.setZero();
      ff_ctrl_fn_(t, x, VectorRef(u_ref_buf_), MatrixRef(ff_J_uff_));
      du_.noalias() = u - u_ref_buf_;
      R = R_;
      r.noalias() = R_ * du_;
      if (use_ff_jac_) {
        ff_Jx_.noalias() = -ff_J_uff_;
        q.noalias() = ff_Jx_.transpose() * r;
        ff_RJ_.noalias() = R_ * ff_Jx_;
        P = ff_RJ_;
        Q.noalias() = ff_Jx_.transpose() * ff_RJ_;
      }
      return;
    }
  }
}

void CostTerm::QuadraticizeTerminal(double t, const ConstVectorRef& x,
                                    MatrixRef Qf, VectorRef qf) const {
  Qf.setZero();
  qf.setZero();

  switch (kind_) {
    case Kind::kQuadratic:
      dx_.noalias() = x - x_ref_;
      Qf = Qf_;
      qf.noalias() = Qf_ * dx_;
      return;
    case Kind::kQuadraticTimeVarying:
      x_ref_buf_.setZero();
      u_ref_buf_.setZero();
      ref_fn_(t, VectorRef(x_ref_buf_), VectorRef(u_ref_buf_));
      dx_.noalias() = x - x_ref_buf_;
      Qf = Qf_;
      qf.noalias() = Qf_ * dx_;
      return;
    case Kind::kSmoothAbs: {
      dx_.noalias() = x - x_ref_;
      const double a2 = scalar1_ * scalar1_;
      for (int i = 0; i < nx_; ++i) {
        const double s = std::sqrt(dx_(i) * dx_(i) + a2);
        qf(i) = weights_x_(i) * (dx_(i) / s);
        Qf(i, i) = weights_x_(i) * (a2 / (s * s * s));
      }
      return;
    }
    case Kind::kStateBarrier:
      AccumulateSoftBarrierQuad(x, lb_, ub_, scalar1_, scalar2_, scalar3_, Qf,
                                qf);
      return;
    case Kind::kControlBarrier:
    case Kind::kMixed:
      return;
    case Kind::kLinear:
      qf = weights_x_;
      return;
    case Kind::kCustom:
      if (terminal_quad_fn_) {
        terminal_quad_fn_(t, x, Qf, qf);
      } else if (terminal_fn_) {
        FDQuadraticizeTerminal(terminal_fn_, nx_, fd_eps_, t, x,
                               VectorRef(x_pert_), Qf, qf);
      }
      return;
    case Kind::kTaskSpacePose:
      if (has_task_terminal_) {
        QuadraticizeTaskSpace(t, x, Qf_, task_Qf_rot_, Qf, qf);
      }
      return;
    case Kind::kFeedforwardControl:
      return;
  }
}

}  // namespace ct
