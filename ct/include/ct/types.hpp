#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>
#include <string>

namespace ct {

using Vector = Eigen::VectorXd;
using Matrix = Eigen::MatrixXd;
using IndexVector = Eigen::VectorXi;
using VectorRef = Eigen::Ref<Vector>;
using ConstVectorRef = Eigen::Ref<const Vector>;
using MatrixRef = Eigen::Ref<Matrix>;
using ConstMatrixRef = Eigen::Ref<const Matrix>;

namespace detail {

inline void CheckPositive(int value, const char* name) {
  if (value <= 0) {
    throw std::invalid_argument(std::string(name) + " must be > 0, got " +
                                std::to_string(value));
  }
}

inline void CheckNonNegative(int value, const char* name) {
  if (value < 0) {
    throw std::invalid_argument(std::string(name) + " must be >= 0, got " +
                                std::to_string(value));
  }
}

inline void CheckSize(const ConstVectorRef& vec, Eigen::Index expected,
                      const char* name) {
  if (vec.size() != expected) {
    throw std::invalid_argument(
        std::string(name) + " size mismatch: expected " +
        std::to_string(expected) + ", got " + std::to_string(vec.size()));
  }
}

inline void CheckShape(const ConstMatrixRef& mat, Eigen::Index expected_rows,
                       Eigen::Index expected_cols, const char* name) {
  if (mat.rows() != expected_rows || mat.cols() != expected_cols) {
    throw std::invalid_argument(
        std::string(name) + " shape mismatch: expected (" +
        std::to_string(expected_rows) + "x" + std::to_string(expected_cols) +
        "), got (" + std::to_string(mat.rows()) + "x" +
        std::to_string(mat.cols()) + ")");
  }
}

inline void CheckSquare(const ConstMatrixRef& mat, const char* name) {
  if (mat.rows() == 0 || mat.rows() != mat.cols()) {
    throw std::invalid_argument(
        std::string(name) + " must be non-empty square, got (" +
        std::to_string(mat.rows()) + "x" + std::to_string(mat.cols()) + ")");
  }
}

inline void CheckFinite(const ConstMatrixRef& mat, const char* name) {
  if (!mat.allFinite()) {
    throw std::invalid_argument(std::string(name) +
                                " contains non-finite values (NaN/Inf)");
  }
}

inline void CheckBounds(const ConstVectorRef& lb, const ConstVectorRef& ub,
                        Eigen::Index expected, const char* name) {
  CheckSize(lb, expected, name);
  CheckSize(ub, expected, name);
  for (Eigen::Index i = 0; i < expected; ++i) {
    if (std::isnan(lb(i)) || std::isnan(ub(i))) {
      throw std::invalid_argument(std::string(name) + " bounds contain NaN");
    }
    if (lb(i) > ub(i)) {
      throw std::invalid_argument(std::string(name) +
                                  " lower bound exceeds upper bound at index " +
                                  std::to_string(i));
    }
  }
}

inline void SymmetrizeInPlace(MatrixRef mat) {
  const Eigen::Index n = mat.rows();
  for (Eigen::Index j = 0; j < n; ++j) {
    for (Eigen::Index i = j + 1; i < n; ++i) {
      const double avg = 0.5 * (mat(i, j) + mat(j, i));
      mat(i, j) = avg;
      mat(j, i) = avg;
    }
  }
}

}  // namespace detail
}  // namespace ct
