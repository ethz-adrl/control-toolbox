#pragma once

#include <functional>
#include <vector>

#include "ct/constraints.hpp"
#include "ct/types.hpp"

namespace ct {

/// Normalized 3D plane defined by unit normal n and signed offset d:
///   n^T * p = d  (equivalently n^T * p - d = 0).
class Plane {
 public:
  Plane();
  Plane(const ConstVectorRef& normal, double offset);

  [[nodiscard]] static Plane FromPointAndNormal(const ConstVectorRef& point,
                                                const ConstVectorRef& normal);
  [[nodiscard]] static Plane FromCoefficients(double a, double b, double c,
                                              double d);

  [[nodiscard]] double SignedDistance(const ConstVectorRef& point) const;
  [[nodiscard]] double Distance(const ConstVectorRef& point) const;
  [[nodiscard]] Vector Project(const ConstVectorRef& point) const;

  [[nodiscard]] double SolveX(double y, double z) const;
  [[nodiscard]] double SolveY(double x, double z) const;
  [[nodiscard]] double SolveZ(double x, double y) const;

  [[nodiscard]] Vector normal() const { return normal_; }
  [[nodiscard]] double offset() const { return offset_; }
  /// Returns [nx, ny, nz, d] for nx*x + ny*y + nz*z = d.
  [[nodiscard]] Vector coefficients() const;

 private:
  Eigen::Vector3d normal_{0.0, 0.0, 1.0};
  double offset_ = 0.0;
};

/// Exact orthogonal total-least-squares 3D plane fitter from >= 3 points.
class PlaneEstimator {
 public:
  /// Fits a unit-normal Plane minimizing sum of squared orthogonal point
  /// distances. Optionally writes the RMS orthogonal fit residual.
  [[nodiscard]] static Plane Estimate(const ConstMatrixRef& points_nx3,
                                      double* rms_error_out = nullptr);

  [[nodiscard]] static Plane Estimate(const std::vector<Vector>& points,
                                      double* rms_error_out = nullptr);
};

/// Oriented 3D ellipsoid obstacle:
///   phi(p) = (p - c)^T Q_e (p - c) - 1,  with Q_e = R diag(1/r_i^2) R^T.
/// Inside the ellipsoid: phi(p) <= 0; boundary: phi(p) == 0; outside: > 0.
class Ellipsoid {
 public:
  /// Computes 3D position p(x) (3) and state Jacobian J_pos(x) (3 x nx).
  using PosJacFn = std::function<void(double t, const ConstVectorRef& x,
                                      VectorRef p, MatrixRef J_pos)>;

  Ellipsoid();

  [[nodiscard]] static Ellipsoid FromRadii(
      const ConstVectorRef& center, const ConstVectorRef& radii,
      const ConstMatrixRef& rotation = Matrix());

  [[nodiscard]] static Ellipsoid Sphere(const ConstVectorRef& center,
                                        double radius);

  [[nodiscard]] static Ellipsoid FromPrecision(const ConstVectorRef& center,
                                               const ConstMatrixRef& Q_e);

  [[nodiscard]] double SignedLevelSet(const ConstVectorRef& p) const;
  [[nodiscard]] Vector Gradient(const ConstVectorRef& p) const;
  void EvaluateAndGradient(const ConstVectorRef& p, double* value_out,
                           VectorRef grad_out) const;
  [[nodiscard]] bool IsInside(const ConstVectorRef& p) const;

  /// Registers hard inequality constraint phi(p(x)) >= clearance_level
  /// into ConstraintSet using exact analytical Jacobian 2 (p - c)^T Q_e J_pos.
  void AddPathConstraint(ConstraintSet& constraints, int nx, int nu,
                         const PosJacFn& pos_jac_fn,
                         double clearance_level = 0.0) const;

  [[nodiscard]] Vector center() const { return center_; }
  [[nodiscard]] Matrix precision() const { return Q_e_; }

 private:
  Eigen::Vector3d center_{0.0, 0.0, 0.0};
  Eigen::Matrix3d Q_e_{Eigen::Matrix3d::Identity()};
};

}  // namespace ct
