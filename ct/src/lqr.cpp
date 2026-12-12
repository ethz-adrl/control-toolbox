#include "ct/lqr.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ct {

namespace {

void ValidateLqrShapes(const ConstMatrixRef& A, const ConstMatrixRef& B,
                       const ConstMatrixRef& Q, const ConstMatrixRef& R,
                       const ConstMatrixRef* N, const ConstMatrixRef& K,
                       const ConstMatrixRef& P) {
  detail::CheckSquare(A, "A");
  const Eigen::Index nx = A.rows();
  detail::CheckShape(B, nx, B.cols(), "B");
  const Eigen::Index nu = B.cols();
  detail::CheckPositive(static_cast<int>(nu), "nu");
  detail::CheckShape(Q, nx, nx, "Q");
  detail::CheckShape(R, nu, nu, "R");
  if (N != nullptr) {
    detail::CheckShape(*N, nx, nu, "N");
  }
  detail::CheckShape(K, nu, nx, "K");
  detail::CheckShape(P, nx, nx, "P");
}

}  // namespace

CARE::CARE(int nx, int nu) { Resize(nx, nu); }

void CARE::Resize(int nx, int nu) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  if (nx == nx_ && nu == nu_) {
    return;
  }
  nx_ = nx;
  nu_ = nu;

  A_eff_.resize(nx, nx);
  Q_eff_.resize(nx, nx);
  R_inv_B_T_.resize(nu, nx);
  R_inv_N_T_.resize(nu, nx);
  S_.resize(nx, nx);
  H_.resize(2 * nx, 2 * nx);
  Z_.resize(2 * nx, 2 * nx);
  Z_inv_.resize(2 * nx, 2 * nx);
  I_2n_ = Matrix::Identity(2 * nx, 2 * nx);
  Z_next_.resize(2 * nx, 2 * nx);
  ls_A_.resize(2 * nx, nx);
  ls_B_.resize(2 * nx, nx);
  normal_mat_.resize(nx, nx);
  normal_rhs_.resize(nx, nx);
  B_T_P_.resize(nu, nx);

  r_llt_ = Eigen::LLT<Matrix>(nu);
  h_lu_ = Eigen::PartialPivLU<Matrix>(2 * nx);
  normal_llt_ = Eigen::LLT<Matrix>(nx);
  qr_solver_ = Eigen::ColPivHouseholderQR<Matrix>(2 * nx, nx);
}

void CARE::EnsureSize(int nx, int nu) const {
  if (nx_ != nx || nu_ != nu) {
    const_cast<CARE*>(this)->Resize(nx, nu);
  }
}

bool CARE::Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
                 const ConstMatrixRef& Q, const ConstMatrixRef& R, MatrixRef K,
                 MatrixRef P, const Options& opts) const {
  ValidateLqrShapes(A, B, Q, R, nullptr, K, P);
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  EnsureSize(nx, nu);

  r_llt_.compute(R);
  if (r_llt_.info() != Eigen::Success) {
    return false;
  }
  R_inv_B_T_.noalias() = B.transpose();
  r_llt_.solveInPlace(R_inv_B_T_);
  S_.noalias() = B * R_inv_B_T_;
  S_ = 0.5 * (S_ + S_.transpose());

  // Hamiltonian matrix H = [[A, -S], [-Q, -A^T]].
  H_.topLeftCorner(nx, nx) = A;
  H_.topRightCorner(nx, nx) = -S_;
  H_.bottomLeftCorner(nx, nx) = -0.5 * (Q + Q.transpose());
  H_.bottomRightCorner(nx, nx) = -A.transpose();

  Z_ = H_;
  bool converged = false;
  for (int iter = 0; iter < opts.max_iterations; ++iter) {
    h_lu_.compute(Z_);
    Z_inv_.noalias() = h_lu_.solve(I_2n_);
    double scale = 1.0;
    if (opts.determinant_scaling) {
      const double norm_z = Z_.norm();
      const double norm_zi = Z_inv_.norm();
      if (norm_z > 0.0 && norm_zi > 0.0) {
        scale = std::sqrt(norm_zi / norm_z);
      }
    }
    Z_next_.noalias() = 0.5 * (scale * Z_ + (1.0 / scale) * Z_inv_);

    const double diff = (Z_next_ - Z_).cwiseAbs().maxCoeff();
    const double rel = diff / std::max(1.0, Z_next_.cwiseAbs().maxCoeff());
    Z_ = Z_next_;
    if (rel < opts.tolerance) {
      converged = true;
      break;
    }
  }

  // (Z + I) * [I; P] = 0 -> [Z12; Z22 + I] * P = -[Z11 + I; Z21].
  ls_A_.topRows(nx) = Z_.topRightCorner(nx, nx);
  ls_A_.bottomRows(nx) = Z_.bottomRightCorner(nx, nx);
  ls_A_.bottomRows(nx).diagonal().array() += 1.0;

  ls_B_.topRows(nx) = -Z_.topLeftCorner(nx, nx);
  ls_B_.topRows(nx).diagonal().array() -= 1.0;
  ls_B_.bottomRows(nx) = -Z_.bottomLeftCorner(nx, nx);

  normal_mat_.noalias() = ls_A_.transpose() * ls_A_;
  normal_mat_ = 0.5 * (normal_mat_ + normal_mat_.transpose());
  normal_rhs_.noalias() = ls_A_.transpose() * ls_B_;
  normal_llt_.compute(normal_mat_);
  if (normal_llt_.info() == Eigen::Success) {
    P.noalias() = normal_llt_.solve(normal_rhs_);
  } else {
    qr_solver_.compute(ls_A_);
    P.noalias() = qr_solver_.solve(ls_B_);
  }
  P = 0.5 * (P + P.transpose());

  B_T_P_.noalias() = B.transpose() * P;
  K = B_T_P_;
  r_llt_.solveInPlace(K);
  return converged && P.allFinite() && K.allFinite();
}

bool CARE::Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
                 const ConstMatrixRef& Q, const ConstMatrixRef& R,
                 const ConstMatrixRef& N, MatrixRef K, MatrixRef P,
                 const Options& opts) const {
  ValidateLqrShapes(A, B, Q, R, &N, K, P);
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  EnsureSize(nx, nu);

  r_llt_.compute(R);
  if (r_llt_.info() != Eigen::Success) {
    return false;
  }
  R_inv_N_T_.noalias() = N.transpose();
  r_llt_.solveInPlace(R_inv_N_T_);

  // Eliminate cross term via u = v - R^-1 N^T x:
  //   A_eff = A - B R^-1 N^T, Q_eff = Q - N R^-1 N^T.
  A_eff_.noalias() = A - B * R_inv_N_T_;
  Q_eff_.noalias() = Q - N * R_inv_N_T_;
  Q_eff_ = 0.5 * (Q_eff_ + Q_eff_.transpose());

  if (!Solve(A_eff_, B, Q_eff_, R, K, P, opts)) {
    return false;
  }
  K += R_inv_N_T_;
  return K.allFinite() && P.allFinite();
}

DARE::DARE(int nx, int nu) { Resize(nx, nu); }

void DARE::Resize(int nx, int nu) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  if (nx == nx_ && nu == nu_) {
    return;
  }
  nx_ = nx;
  nu_ = nu;

  A_cl_.resize(nx, nx);
  B_T_P_.resize(nu, nx);
  H_.resize(nu, nu);
  G_.resize(nu, nx);
  P_next_.resize(nx, nx);
  tmp_nx_nx_.resize(nx, nx);
  tmp_nx_nx_2_.resize(nx, nx);
  tmp_nu_nx_.resize(nu, nx);

  Ak_.resize(nx, nx);
  Gk_.resize(nx, nx);
  Hk_.resize(nx, nx);
  Ak_next_.resize(nx, nx);
  Gk_next_.resize(nx, nx);
  Hk_next_.resize(nx, nx);
  W1_.resize(nx, nx);
  W2_.resize(nx, nx);
  LU_W1_.resize(nx, nx);
  invW1_Ak_.resize(nx, nx);
  invW1_Gk_.resize(nx, nx);
  W2_solve_.resize(nx, nx);
  R_inv_B_T_.resize(nu, nx);
  R_inv_N_T_.resize(nu, nx);
  A_eff_.resize(nx, nx);
  Q_eff_.resize(nx, nx);

  llt_nu_ = Eigen::LLT<Matrix>(nu);
  lu_nx_ = Eigen::PartialPivLU<Matrix>(nx);
}

void DARE::EnsureSize(int nx, int nu) const {
  if (nx_ != nx || nu_ != nu) {
    const_cast<DARE*>(this)->Resize(nx, nu);
  }
}

void DARE::ComputeGainFromP(const ConstMatrixRef& A, const ConstMatrixRef& B,
                            const ConstMatrixRef& R, const ConstMatrixRef* N,
                            const ConstMatrixRef& P, MatrixRef K,
                            double reg) const {
  B_T_P_.noalias() = B.transpose() * P;
  H_ = 0.5 * (R + R.transpose());
  H_.noalias() += B_T_P_ * B;
  if (reg > 0.0) {
    H_.diagonal().array() += reg;
  }
  H_ = 0.5 * (H_ + H_.transpose());

  G_.noalias() = B_T_P_ * A;
  if (N != nullptr) {
    G_.noalias() += N->transpose();
  }

  llt_nu_.compute(H_);
  K = G_;
  llt_nu_.solveInPlace(K);
}

bool DARE::SolveValueIteration(const ConstMatrixRef& A, const ConstMatrixRef& B,
                               const ConstMatrixRef& Q, const ConstMatrixRef& R,
                               const ConstMatrixRef* N, MatrixRef K,
                               MatrixRef P, const Options& opts) const {
  P = 0.5 * (Q + Q.transpose());
  bool converged = false;

  for (int iter = 0; iter < opts.max_iterations; ++iter) {
    ComputeGainFromP(A, B, R, N, P, K, opts.r_regularization);
    if (llt_nu_.info() != Eigen::Success) {
      return false;
    }

    // Joseph stabilized Riccati update:
    //   A_cl = A - B K
    //   P_next = Q + K^T R K - N K - K^T N^T + A_cl^T P A_cl.
    A_cl_.noalias() = A - B * K;
    tmp_nx_nx_.noalias() = A_cl_.transpose() * P;
    P_next_.noalias() = tmp_nx_nx_ * A_cl_;
    P_next_ += 0.5 * (Q + Q.transpose());

    tmp_nu_nx_.noalias() = R * K;
    P_next_.noalias() += K.transpose() * tmp_nu_nx_;

    if (N != nullptr) {
      tmp_nx_nx_.noalias() = (*N) * K;
      P_next_ -= tmp_nx_nx_;
      P_next_ -= tmp_nx_nx_.transpose();
    }
    P_next_ = 0.5 * (P_next_ + P_next_.transpose());

    const double diff = (P_next_ - P).cwiseAbs().maxCoeff();
    const double rel = diff / std::max(1.0, P_next_.cwiseAbs().maxCoeff());
    P = P_next_;
    if (rel < opts.tolerance) {
      converged = true;
      break;
    }
  }

  ComputeGainFromP(A, B, R, N, P, K, opts.r_regularization);
  return converged && P.allFinite() && K.allFinite();
}

bool DARE::SolveDoubling(const ConstMatrixRef& A, const ConstMatrixRef& B,
                         const ConstMatrixRef& Q, const ConstMatrixRef& R,
                         const ConstMatrixRef* N, MatrixRef K, MatrixRef P,
                         const Options& opts) const {
  llt_nu_.compute(0.5 * (R + R.transpose()));
  if (llt_nu_.info() != Eigen::Success) {
    return false;
  }

  R_inv_B_T_.noalias() = B.transpose();
  llt_nu_.solveInPlace(R_inv_B_T_);

  Gk_.noalias() = B * R_inv_B_T_;
  Gk_ = 0.5 * (Gk_ + Gk_.transpose());

  if (N != nullptr) {
    R_inv_N_T_.noalias() = N->transpose();
    llt_nu_.solveInPlace(R_inv_N_T_);
    Ak_.noalias() = A - B * R_inv_N_T_;
    Hk_.noalias() = Q - (*N) * R_inv_N_T_;
    Hk_ = 0.5 * (Hk_ + Hk_.transpose());
  } else {
    Ak_ = A;
    Hk_ = 0.5 * (Q + Q.transpose());
  }

  const int max_doubling = std::min(opts.max_iterations, 60);
  bool converged = false;
  for (int iter = 0; iter < max_doubling; ++iter) {
    // W1 = I + Gk * Hk,  W2 = I + Hk * Gk.
    W1_.noalias() = Gk_ * Hk_;
    W1_.diagonal().array() += 1.0;

    W2_.noalias() = Hk_ * Gk_;
    W2_.diagonal().array() += 1.0;

    lu_nx_.compute(W1_);
    invW1_Ak_ = lu_nx_.solve(Ak_);
    invW1_Gk_ = lu_nx_.solve(Gk_);

    // Ak_next = Ak * (I + Gk * Hk)^-1 * Ak.
    Ak_next_.noalias() = Ak_ * invW1_Ak_;

    // Gk_next = Gk + Ak * (I + Gk * Hk)^-1 * Gk * Ak^T.
    tmp_nx_nx_.noalias() = Ak_ * invW1_Gk_;
    Gk_next_ = Gk_;
    Gk_next_.noalias() += tmp_nx_nx_ * Ak_.transpose();
    Gk_next_ = 0.5 * (Gk_next_ + Gk_next_.transpose());

    // Hk_next = Hk + Ak^T * Hk * (I + Gk * Hk)^-1 * Ak.
    tmp_nx_nx_.noalias() = Ak_.transpose() * Hk_;
    Hk_next_ = Hk_;
    Hk_next_.noalias() += tmp_nx_nx_ * invW1_Ak_;
    Hk_next_ = 0.5 * (Hk_next_ + Hk_next_.transpose());

    const double diff = (Hk_next_ - Hk_).cwiseAbs().maxCoeff();
    const double rel = diff / std::max(1.0, Hk_next_.cwiseAbs().maxCoeff());
    Ak_ = Ak_next_;
    Gk_ = Gk_next_;
    Hk_ = Hk_next_;
    if (rel < opts.tolerance) {
      converged = true;
      break;
    }
  }

  P = Hk_;
  ComputeGainFromP(A, B, R, N, P, K, opts.r_regularization);
  return converged && P.allFinite() && K.allFinite();
}

bool DARE::Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
                 const ConstMatrixRef& Q, const ConstMatrixRef& R, MatrixRef K,
                 MatrixRef P, const Options& opts) const {
  ValidateLqrShapes(A, B, Q, R, nullptr, K, P);
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  EnsureSize(nx, nu);
  if (opts.method == Method::kValueIteration) {
    return SolveValueIteration(A, B, Q, R, nullptr, K, P, opts);
  }
  return SolveDoubling(A, B, Q, R, nullptr, K, P, opts);
}

bool DARE::Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
                 const ConstMatrixRef& Q, const ConstMatrixRef& R,
                 const ConstMatrixRef& N, MatrixRef K, MatrixRef P,
                 const Options& opts) const {
  ValidateLqrShapes(A, B, Q, R, &N, K, P);
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  EnsureSize(nx, nu);
  if (opts.method == Method::kValueIteration) {
    return SolveValueIteration(A, B, Q, R, &N, K, P, opts);
  }
  return SolveDoubling(A, B, Q, R, &N, K, P, opts);
}

LqrResult Lqr(const ConstMatrixRef& A, const ConstMatrixRef& B,
              const ConstMatrixRef& Q, const ConstMatrixRef& R) {
  detail::CheckSquare(A, "A");
  detail::CheckPositive(static_cast<int>(B.cols()), "nu");
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  LqrResult res;
  res.K.resize(nu, nx);
  res.P.resize(nx, nx);
  CARE care(nx, nu);
  res.converged = care.Solve(A, B, Q, R, res.K, res.P);
  return res;
}

LqrResult Lqr(const ConstMatrixRef& A, const ConstMatrixRef& B,
              const ConstMatrixRef& Q, const ConstMatrixRef& R,
              const ConstMatrixRef& N) {
  detail::CheckSquare(A, "A");
  detail::CheckPositive(static_cast<int>(B.cols()), "nu");
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  LqrResult res;
  res.K.resize(nu, nx);
  res.P.resize(nx, nx);
  CARE care(nx, nu);
  res.converged = care.Solve(A, B, Q, R, N, res.K, res.P);
  return res;
}

LqrResult Dlqr(const ConstMatrixRef& A, const ConstMatrixRef& B,
               const ConstMatrixRef& Q, const ConstMatrixRef& R) {
  detail::CheckSquare(A, "A");
  detail::CheckPositive(static_cast<int>(B.cols()), "nu");
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  LqrResult res;
  res.K.resize(nu, nx);
  res.P.resize(nx, nx);
  DARE dare(nx, nu);
  res.converged = dare.Solve(A, B, Q, R, res.K, res.P);
  return res;
}

LqrResult Dlqr(const ConstMatrixRef& A, const ConstMatrixRef& B,
               const ConstMatrixRef& Q, const ConstMatrixRef& R,
               const ConstMatrixRef& N) {
  detail::CheckSquare(A, "A");
  detail::CheckPositive(static_cast<int>(B.cols()), "nu");
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  LqrResult res;
  res.K.resize(nu, nx);
  res.P.resize(nx, nx);
  DARE dare(nx, nu);
  res.converged = dare.Solve(A, B, Q, R, N, res.K, res.P);
  return res;
}

}  // namespace ct
