#pragma once

#include <Eigen/Dense>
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

}  // namespace detail
}  // namespace ct
