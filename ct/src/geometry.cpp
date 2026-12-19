#include "ct/geometry.hpp"

#include <Eigen/Eigenvalues>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace ct {

namespace {

Eigen::Vector3d ToVec3(const ConstVectorRef& v, const char* name) {
  detail::CheckSize(v, 3, name);
  detail::CheckFinite(v, name);
  return {v(0), v(1), v(2)};
}

}  // namespace

Plane::Plane() = default;

Plane::Plane(const ConstVectorRef& normal, double offset) {
  const Eigen::Vector3d n = ToVec3(normal, "normal");
  const double len = n.norm();
  if (len <= 1e-12) {
    throw std::invalid_argument("Plane normal must be non-zero");
  }
  if (!std::isfinite(offset)) {
    throw std::invalid_argument("Plane offset must be finite");
  }
  normal_ = n / len;
  offset_ = offset / len;
}

Plane Plane::FromPointAndNormal(const ConstVectorRef& point,
                                const ConstVectorRef& normal) {
  const Eigen::Vector3d p = ToVec3(point, "point");
  const Eigen::Vector3d n = ToVec3(normal, "normal");
  const double len = n.norm();
  if (len <= 1e-12) {
    throw std::invalid_argument("Plane normal must be non-zero");
  }
  const Eigen::Vector3d unit_n = n / len;
  return {unit_n, unit_n.dot(p)};
}

Plane Plane::FromCoefficients(double a, double b, double c, double d) {
  Eigen::Vector3d n(a, b, c);
  return {n, d};
}

double Plane::SignedDistance(const ConstVectorRef& point) const {
  return normal_.dot(ToVec3(point, "point")) - offset_;
}

double Plane::Distance(const ConstVectorRef& point) const {
  return std::abs(SignedDistance(point));
}

Vector Plane::Project(const ConstVectorRef& point) const {
  const Eigen::Vector3d p = ToVec3(point, "point");
  const double sd = normal_.dot(p) - offset_;
  return p - sd * normal_;
}

double Plane::SolveX(double y, double z) const {
  if (std::abs(normal_(0)) <= 1e-12) {
    throw std::runtime_error("Plane is parallel to the x-axis");
  }
  return (offset_ - normal_(1) * y - normal_(2) * z) / normal_(0);
}

double Plane::SolveY(double x, double z) const {
  if (std::abs(normal_(1)) <= 1e-12) {
    throw std::runtime_error("Plane is parallel to the y-axis");
  }
  return (offset_ - normal_(0) * x - normal_(2) * z) / normal_(1);
}

double Plane::SolveZ(double x, double y) const {
  if (std::abs(normal_(2)) <= 1e-12) {
    throw std::runtime_error("Plane is parallel to the z-axis");
  }
  return (offset_ - normal_(0) * x - normal_(1) * y) / normal_(2);
}

Vector Plane::coefficients() const {
  Vector coeff(4);
  coeff << normal_(0), normal_(1), normal_(2), offset_;
  return coeff;
}

Plane PlaneEstimator::Estimate(const ConstMatrixRef& points_nx3,
                               double* rms_error_out) {
  if (points_nx3.rows() < 3 || points_nx3.cols() != 3) {
    throw std::invalid_argument(
        "PlaneEstimator::Estimate requires an (N x 3) matrix with N >= 3");
  }
  detail::CheckFinite(points_nx3, "points_nx3");

  const Eigen::Vector3d centroid = points_nx3.colwise().mean().transpose();
  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
  for (Eigen::Index i = 0; i < points_nx3.rows(); ++i) {
    const Eigen::Vector3d d = points_nx3.row(i).transpose() - centroid;
    scatter.noalias() += d * d.transpose();
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
  if (eig.info() != Eigen::Success) {
    throw std::runtime_error("PlaneEstimator eigendecomposition failed");
  }
  const auto& evals = eig.eigenvalues();
  if (evals(2) <= 0.0 || evals(1) <= 1e-12 * evals(2)) {
    throw std::invalid_argument(
        "PlaneEstimator points are collinear or degenerate");
  }
  const Eigen::Vector3d normal = eig.eigenvectors().col(0).normalized();
  if (rms_error_out != nullptr) {
    double sq_sum = 0.0;
    for (Eigen::Index i = 0; i < points_nx3.rows(); ++i) {
      const double sd = normal.dot(points_nx3.row(i).transpose() - centroid);
      sq_sum += sd * sd;
    }
    *rms_error_out = std::sqrt(sq_sum / static_cast<double>(points_nx3.rows()));
  }
  return Plane::FromPointAndNormal(centroid, normal);
}

Plane PlaneEstimator::Estimate(const std::vector<Vector>& points,
                               double* rms_error_out) {
  if (points.size() < 3) {
    throw std::invalid_argument(
        "PlaneEstimator::Estimate requires at least 3 points");
  }
  Matrix mat(static_cast<Eigen::Index>(points.size()), 3);
  for (std::size_t i = 0; i < points.size(); ++i) {
    detail::CheckSize(points[i], 3, "point");
    mat.row(static_cast<Eigen::Index>(i)) = points[i].transpose();
  }
  return Estimate(mat, rms_error_out);
}

Ellipsoid::Ellipsoid() = default;

Ellipsoid Ellipsoid::FromRadii(const ConstVectorRef& center,
                               const ConstVectorRef& radii,
                               const ConstMatrixRef& rotation) {
  const Eigen::Vector3d c = ToVec3(center, "center");
  const Eigen::Vector3d r = ToVec3(radii, "radii");
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(r(i)) || r(i) <= 0.0) {
      throw std::invalid_argument("Ellipsoid radii must be finite and > 0");
    }
  }
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  if (rotation.size() > 0) {
    detail::CheckShape(rotation, 3, 3, "rotation");
    detail::CheckFinite(rotation, "rotation");
    if ((rotation.transpose() * rotation - Eigen::Matrix3d::Identity())
            .cwiseAbs()
            .maxCoeff() > 1e-5) {
      throw std::invalid_argument("Ellipsoid rotation must be orthogonal");
    }
    R = rotation;
  }
  const Eigen::Vector3d inv_sq = r.cwiseInverse().array().square();
  Ellipsoid e;
  e.center_ = c;
  e.Q_e_ = R * inv_sq.asDiagonal() * R.transpose();
  return e;
}

Ellipsoid Ellipsoid::Sphere(const ConstVectorRef& center, double radius) {
  Eigen::Vector3d r = Eigen::Vector3d::Constant(radius);
  return FromRadii(center, r);
}

Ellipsoid Ellipsoid::FromPrecision(const ConstVectorRef& center,
                                   const ConstMatrixRef& Q_e) {
  detail::CheckShape(Q_e, 3, 3, "Q_e");
  detail::CheckFinite(Q_e, "Q_e");
  Ellipsoid e;
  e.center_ = ToVec3(center, "center");
  e.Q_e_ = 0.5 * (Q_e + Q_e.transpose());
  Eigen::LLT<Eigen::Matrix3d> llt(e.Q_e_);
  if (llt.info() != Eigen::Success) {
    throw std::invalid_argument("Ellipsoid Q_e must be positive definite");
  }
  return e;
}

double Ellipsoid::SignedLevelSet(const ConstVectorRef& p) const {
  const Eigen::Vector3d d = ToVec3(p, "p") - center_;
  return d.dot(Q_e_ * d) - 1.0;
}

Vector Ellipsoid::Gradient(const ConstVectorRef& p) const {
  const Eigen::Vector3d d = ToVec3(p, "p") - center_;
  return 2.0 * (Q_e_ * d);
}

void Ellipsoid::EvaluateAndGradient(const ConstVectorRef& p, double* value_out,
                                    VectorRef grad_out) const {
  detail::CheckSize(p, 3, "p");
  detail::CheckSize(grad_out, 3, "grad_out");
  const Eigen::Vector3d d(p(0) - center_(0), p(1) - center_(1),
                          p(2) - center_(2));
  const Eigen::Vector3d Qd = Q_e_ * d;
  if (value_out != nullptr) {
    *value_out = d.dot(Qd) - 1.0;
  }
  grad_out(0) = 2.0 * Qd(0);
  grad_out(1) = 2.0 * Qd(1);
  grad_out(2) = 2.0 * Qd(2);
}

bool Ellipsoid::IsInside(const ConstVectorRef& p) const {
  return SignedLevelSet(p) <= 0.0;
}

void Ellipsoid::AddPathConstraint(ConstraintSet& constraints, int nx, int nu,
                                  const PosJacFn& pos_jac_fn,
                                  double clearance_level) const {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  if (!pos_jac_fn) {
    throw std::invalid_argument(
        "Ellipsoid::AddPathConstraint requires a valid pos_jac_fn");
  }
  if (!std::isfinite(clearance_level)) {
    throw std::invalid_argument("clearance_level must be finite");
  }
  const Ellipsoid copy = *this;
  Vector lb(1), ub(1);
  lb(0) = clearance_level;
  ub(0) = std::numeric_limits<double>::infinity();

  auto eval_fn = [copy, pos_jac_fn, nx](double t, const ConstVectorRef& x,
                                        const ConstVectorRef& /*u*/,
                                        VectorRef g) {
    thread_local Vector p_buf(3);
    thread_local Matrix J_unused;
    if (J_unused.rows() != 3 || J_unused.cols() != nx) {
      J_unused.resize(3, nx);
    }
    pos_jac_fn(t, x, VectorRef(p_buf), MatrixRef(J_unused));
    g(0) = copy.SignedLevelSet(p_buf);
  };
  auto jac_fn = [copy, pos_jac_fn, nx](double t, const ConstVectorRef& x,
                                       const ConstVectorRef& /*u*/, MatrixRef C,
                                       MatrixRef D) {
    thread_local Vector p_buf(3);
    thread_local Vector grad_buf(3);
    thread_local Matrix J_pos;
    if (J_pos.rows() != 3 || J_pos.cols() != nx) {
      J_pos.resize(3, nx);
    }
    pos_jac_fn(t, x, VectorRef(p_buf), MatrixRef(J_pos));
    copy.EvaluateAndGradient(p_buf, nullptr, VectorRef(grad_buf));
    C.row(0).noalias() = grad_buf.transpose() * J_pos;
    D.setZero();
  };
  constraints.AddPathConstraint(1, std::move(eval_fn), lb, ub,
                                std::move(jac_fn));
}

}  // namespace ct
