#include "ct/lqr.hpp"

#include <algorithm>
#include <cmath>
#include <Eigen/Eigenvalues>
#include <complex>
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
  detail::CheckFinite(A, "A");
  detail::CheckFinite(B, "B");
  detail::CheckFinite(Q, "Q");
  detail::CheckFinite(R, "R");
  if (N != nullptr) {
    detail::CheckShape(*N, nx, nu, "N");
    detail::CheckFinite(*N, "N");
  }
  detail::CheckShape(K, nu, nx, "K");
  detail::CheckShape(P, nx, nx, "P");
}

// Reorders stable eigenvalues (Re < -tol) to top-left nx x nx via unitary
// Givens swaps and solves P = Re(U21 * U11^-1) for the stabilizing CARE root.
bool SolveCareComplexSchur(const Matrix& H, int nx, MatrixRef P) {
  const auto n = static_cast<Eigen::Index>(nx);
  const Eigen::Index two_n = 2 * n;
  Eigen::ComplexSchur<Matrix> schur(H, true);
  if (schur.info() != Eigen::Success) {
    return false;
  }

  using CMat = Eigen::MatrixXcd;
  using Complex = std::complex<double>;
  CMat T = schur.matrixT();
  CMat U = schur.matrixU();

  const double scale = std::max(1.0, H.cwiseAbs().maxCoeff());
  const double eig_tol = 1e-11 * scale;

  auto is_stable = [eig_tol](const Complex& z) { return z.real() < -eig_tol; };

  Eigen::Index stable_count = 0;
  for (Eigen::Index k = 0; k < two_n; ++k) {
    if (is_stable(T(k, k))) {
      ++stable_count;
    }
  }
  if (stable_count != n) {
    return false;
  }

  for (Eigen::Index target = 0; target < n; ++target) {
    if (is_stable(T(target, target))) {
      continue;
    }
    Eigen::Index src = target + 1;
    while (src < two_n && !is_stable(T(src, src))) {
      ++src;
    }
    if (src >= two_n) {
      return false;
    }
    for (Eigen::Index j = src; j > target; --j) {
      const Eigen::Index i = j - 1;
      const Complex lam1 = T(i, i);
      const Complex lam2 = T(j, j);
      const Complex t12 = T(i, j);
      Complex v1 = t12;
      Complex v2 = lam2 - lam1;
      const double norm = std::hypot(std::abs(v1), std::abs(v2));
      if (norm <= 0.0) {
        return false;
      }
      v1 /= norm;
      v2 /= norm;

      Eigen::Matrix2cd G;
      G(0, 0) = v1;
      G(1, 0) = v2;
      G(0, 1) = -std::conj(v2);
      G(1, 1) = std::conj(v1);

      T.middleRows(i, 2) = G.adjoint() * T.middleRows(i, 2);
      T.middleCols(i, 2) = T.middleCols(i, 2) * G;
      T(j, i) = Complex(0.0, 0.0);
      U.middleCols(i, 2) = U.middleCols(i, 2) * G;
    }
  }

  const CMat U11 = U.topLeftCorner(n, n);
  const CMat U21 = U.bottomLeftCorner(n, n);
  // Solve (U11^T) P^T = U21^T -> P = (U21 * U11^-1).real().
  Eigen::PartialPivLU<CMat> lu_u11t(U11.transpose());
  if (lu_u11t.matrixLU().diagonal().cwiseAbs().minCoeff() <= 1e-13) {
    return false;
  }
  const CMat P_c = lu_u11t.solve(U21.transpose()).transpose();
  P = 0.5 * (P_c.real() + P_c.real().transpose());
  return P.allFinite();
}

double ComputeCareRelativeResidual(const ConstMatrixRef& A,
                                   const ConstMatrixRef& Q_sym,
                                   const ConstMatrixRef& S,
                                   const ConstMatrixRef& P, Matrix& res,
                                   Matrix& tmp) {
  res.noalias() = A.transpose() * P;
  res.noalias() += P * A;
  tmp.noalias() = P * S;
  res.noalias() -= tmp * P;
  res += Q_sym;
  const double denom =
      std::max({1.0, Q_sym.cwiseAbs().maxCoeff(),
                A.cwiseAbs().maxCoeff() * P.cwiseAbs().maxCoeff()});
  return res.cwiseAbs().maxCoeff() / denom;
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

  const auto n = static_cast<Eigen::Index>(nx);
  const auto m = static_cast<Eigen::Index>(nu);
  const Eigen::Index two_n = 2 * n;

  A_eff_.resize(n, n);
  Q_eff_.resize(n, n);
  Q_sym_.resize(n, n);
  R_sym_.resize(m, m);
  R_inv_B_T_.resize(m, n);
  R_inv_N_T_.resize(m, n);
  S_.resize(n, n);
  H_.resize(two_n, two_n);
  Z_.resize(two_n, two_n);
  Z_inv_.resize(two_n, two_n);
  I_2n_ = Matrix::Identity(two_n, two_n);
  Z_next_.resize(two_n, two_n);
  ls_A_.resize(two_n, n);
  ls_B_.resize(two_n, n);
  normal_mat_.resize(n, n);
  normal_rhs_.resize(n, n);
  B_T_P_.resize(m, n);
  res_.resize(n, n);
  tmp_nx_nx_.resize(n, n);

  r_llt_.compute(Matrix::Identity(m, m));
  h_lu_ = Eigen::PartialPivLU<Matrix>(two_n);
  normal_llt_.compute(Matrix::Identity(n, n));
  qr_solver_ = Eigen::ColPivHouseholderQR<Matrix>(two_n, n);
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

  R_sym_ = R;
  detail::SymmetrizeInPlace(R_sym_);
  r_llt_.compute(R_sym_);
  if (r_llt_.info() != Eigen::Success) {
    return false;
  }
  R_inv_B_T_.noalias() = B.transpose();
  r_llt_.solveInPlace(R_inv_B_T_);
  S_.noalias() = B * R_inv_B_T_;
  detail::SymmetrizeInPlace(S_);

  // Solves the Continuous Algebraic Riccati Equation:
  //   A^T P + P A - P B R^-1 B^T P + Q = 0,  K = R^-1 B^T P
  // Primary method: zero-alloc Matrix Sign iteration on the 2nx Hamiltonian
  //   Z_{k+1} = 0.5 * (c Z_k + Z_k^-1 / c),  c = sqrt(||Z^-1|| / ||Z||)
  // whose stable invariant subspace satisfies (Z_inf + I) * [I; P] = 0.
  // Hamiltonian matrix H = [[A, -S], [-Q_sym, -A^T]].
  // Note: A and Q may alias A_eff_ and Q_eff_ when called from the N overload.
  tmp_nx_nx_ = Q.transpose();
  Q_sym_ = 0.5 * (Q + tmp_nx_nx_);
  H_.topLeftCorner(nx, nx) = A;
  H_.topRightCorner(nx, nx) = -S_;
  H_.bottomLeftCorner(nx, nx) = -Q_sym_;
  H_.bottomRightCorner(nx, nx) = -A.transpose();

  Z_ = H_;
  bool converged = false;
  int sign_iters = 0;
  for (int iter = 0; iter < opts.max_iterations; ++iter) {
    ++sign_iters;
    h_lu_.compute(Z_);
    if (h_lu_.matrixLU().diagonal().cwiseAbs().minCoeff() <= 1e-14) {
      break;
    }
    Z_inv_.noalias() = h_lu_.solve(I_2n_);
    if (!Z_inv_.allFinite()) {
      break;
    }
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

  bool solved_p = false;
  if (converged) {
    // (Z + I) * [I; P] = 0 -> [Z12; Z22 + I] * P = -[Z11 + I; Z21].
    ls_A_.topRows(nx) = Z_.topRightCorner(nx, nx);
    ls_A_.bottomRows(nx) = Z_.bottomRightCorner(nx, nx);
    ls_A_.bottomRows(nx).diagonal().array() += 1.0;

    ls_B_.topRows(nx) = -Z_.topLeftCorner(nx, nx);
    ls_B_.topRows(nx).diagonal().array() -= 1.0;
    ls_B_.bottomRows(nx) = -Z_.bottomLeftCorner(nx, nx);

    // Zero-allocation normal-equations LLT fast path, verified by residual.
    normal_mat_.noalias() = ls_A_.transpose() * ls_A_;
    normal_rhs_ = normal_mat_.transpose();
    normal_mat_ = 0.5 * (normal_mat_ + normal_rhs_);
    normal_rhs_.noalias() = ls_A_.transpose() * ls_B_;
    normal_llt_.compute(normal_mat_);
    if (normal_llt_.info() == Eigen::Success) {
      normal_llt_.solveInPlace(normal_rhs_);
      P = normal_rhs_;
      tmp_nx_nx_ = P.transpose();
      P = 0.5 * (P + tmp_nx_nx_);
      solved_p =
          P.allFinite() && ComputeCareRelativeResidual(A, Q_sym_, S_, P, res_,
                                                       tmp_nx_nx_) <= 1e-6;
    }
    if (!solved_p) {
      qr_solver_.compute(ls_A_);
      P = qr_solver_.solve(ls_B_);
      tmp_nx_nx_ = P.transpose();
      P = 0.5 * (P + tmp_nx_nx_);
      solved_p =
          P.allFinite() && ComputeCareRelativeResidual(A, Q_sym_, S_, P, res_,
                                                       tmp_nx_nx_) <= 1e-6;
    }
  }

  bool ok = solved_p;
  // Fallback when H has eigenvalues too close to the imaginary axis or
  // poorly conditioned sign solves: reorder Schur blocks directly.
  if (!ok) {
    ok =
        SolveCareComplexSchur(H_, nx, P) &&
        ComputeCareRelativeResidual(A, Q_sym_, S_, P, res_, tmp_nx_nx_) <= 1e-5;
  }
  if (!ok) {
    return false;
  }

  last_iterations_ = sign_iters;
  B_T_P_.noalias() = B.transpose() * P;
  K = B_T_P_;
  r_llt_.solveInPlace(K);
  return P.allFinite() && K.allFinite();
}

bool CARE::Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
                 const ConstMatrixRef& Q, const ConstMatrixRef& R,
                 const ConstMatrixRef& N, MatrixRef K, MatrixRef P,
                 const Options& opts) const {
  ValidateLqrShapes(A, B, Q, R, &N, K, P);
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  EnsureSize(nx, nu);

  R_sym_ = R;
  detail::SymmetrizeInPlace(R_sym_);
  r_llt_.compute(R_sym_);
  if (r_llt_.info() != Eigen::Success) {
    return false;
  }
  R_inv_N_T_.noalias() = N.transpose();
  r_llt_.solveInPlace(R_inv_N_T_);

  // Eliminate cross term via u = v - R^-1 N^T x:
  //   A_eff = A - B R^-1 N^T, Q_eff = Q - N R^-1 N^T.
  A_eff_.noalias() = A - B * R_inv_N_T_;
  Q_eff_.noalias() = Q - N * R_inv_N_T_;
  detail::SymmetrizeInPlace(Q_eff_);

  if (!Solve(A_eff_, B, Q_eff_, R_sym_, K, P, opts)) {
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

  R_reg_.resize(nu, nu);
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
  LU_W1_.resize(nx, nx);
  invW1_Ak_.resize(nx, nx);
  invW1_Gk_.resize(nx, nx);
  R_inv_B_T_.resize(nu, nx);
  R_inv_N_T_.resize(nu, nx);
  A_eff_.resize(nx, nx);
  Q_eff_.resize(nx, nx);

  llt_nu_.compute(Matrix::Identity(nu, nu));
  lu_nx_ = Eigen::PartialPivLU<Matrix>(nx);
}

void DARE::EnsureSize(int nx, int nu) const {
  if (nx_ != nx || nu_ != nu) {
    const_cast<DARE*>(this)->Resize(nx, nu);
  }
}

bool DARE::ComputeGainFromP(const ConstMatrixRef& A, const ConstMatrixRef& B,
                            const ConstMatrixRef& R_reg,
                            const ConstMatrixRef* N, const ConstMatrixRef& P,
                            MatrixRef K) const {
  B_T_P_.noalias() = B.transpose() * P;
  H_ = R_reg;
  H_.noalias() += B_T_P_ * B;
  detail::SymmetrizeInPlace(H_);

  G_.noalias() = B_T_P_ * A;
  if (N != nullptr) {
    G_.noalias() += N->transpose();
  }

  llt_nu_.compute(H_);
  if (llt_nu_.info() != Eigen::Success) {
    return false;
  }
  K = G_;
  llt_nu_.solveInPlace(K);
  return K.allFinite();
}

// Discrete Algebraic Riccati Equation via backward dynamic-programming
// value iteration starting from P_0 = Q using the Joseph-stabilized
// closed-loop update. Slower than SDA but monotone when poorly scaled.
bool DARE::SolveValueIteration(const ConstMatrixRef& A, const ConstMatrixRef& B,
                               const ConstMatrixRef& Q, const ConstMatrixRef& R,
                               const ConstMatrixRef* N, MatrixRef K,
                               MatrixRef P, const Options& opts) const {
  if (!std::isfinite(opts.r_regularization) || opts.r_regularization < 0.0) {
    throw std::invalid_argument(
        "DARE r_regularization must be finite and >= 0");
  }
  R_reg_ = R;
  detail::SymmetrizeInPlace(R_reg_);
  if (opts.r_regularization > 0.0) {
    R_reg_.diagonal().array() += opts.r_regularization;
  }

  P = Q;
  detail::SymmetrizeInPlace(P);
  bool converged = false;
  int iters = 0;

  for (int iter = 0; iter < opts.max_iterations; ++iter) {
    ++iters;
    if (!ComputeGainFromP(A, B, R_reg_, N, P, K)) {
      return false;
    }

    // Joseph stabilized Riccati update:
    //   A_cl = A - B K
    //   P_next = Q + K^T R_reg K - N K - K^T N^T + A_cl^T P A_cl.
    A_cl_.noalias() = A - B * K;
    tmp_nx_nx_.noalias() = A_cl_.transpose() * P;
    P_next_.noalias() = tmp_nx_nx_ * A_cl_;
    tmp_nx_nx_2_ = Q;
    detail::SymmetrizeInPlace(tmp_nx_nx_2_);
    P_next_ += tmp_nx_nx_2_;

    tmp_nu_nx_.noalias() = R_reg_ * K;
    P_next_.noalias() += K.transpose() * tmp_nu_nx_;

    if (N != nullptr) {
      tmp_nx_nx_.noalias() = (*N) * K;
      P_next_ -= tmp_nx_nx_;
      P_next_ -= tmp_nx_nx_.transpose();
    }
    detail::SymmetrizeInPlace(P_next_);

    const double diff = (P_next_ - P).cwiseAbs().maxCoeff();
    const double rel = diff / std::max(1.0, P_next_.cwiseAbs().maxCoeff());
    P = P_next_;
    if (rel < opts.tolerance) {
      converged = true;
      break;
    }
  }

  last_iterations_ = iters;
  return ComputeGainFromP(A, B, R_reg_, N, P, K) && converged &&
         P.allFinite() && K.allFinite();
}

// Discrete Algebraic Riccati Equation via the Structure-Preserving Doubling
// Algorithm (SDA): initializes (A_0, G_0 = B R_reg^-1 B^T, H_0 = Q) (after
// cross-term elimination) and squares the symplectic pencil each step for
// quadratic convergence H_k -> P in O(log) iterations.
bool DARE::SolveDoubling(const ConstMatrixRef& A, const ConstMatrixRef& B,
                         const ConstMatrixRef& Q, const ConstMatrixRef& R,
                         const ConstMatrixRef* N, MatrixRef K, MatrixRef P,
                         const Options& opts) const {
  if (!std::isfinite(opts.r_regularization) || opts.r_regularization < 0.0) {
    throw std::invalid_argument(
        "DARE r_regularization must be finite and >= 0");
  }
  R_reg_ = R;
  detail::SymmetrizeInPlace(R_reg_);
  if (opts.r_regularization > 0.0) {
    R_reg_.diagonal().array() += opts.r_regularization;
  }

  llt_nu_.compute(R_reg_);
  if (llt_nu_.info() != Eigen::Success) {
    return false;
  }

  R_inv_B_T_.noalias() = B.transpose();
  llt_nu_.solveInPlace(R_inv_B_T_);

  Gk_.noalias() = B * R_inv_B_T_;
  detail::SymmetrizeInPlace(Gk_);

  if (N != nullptr) {
    R_inv_N_T_.noalias() = N->transpose();
    llt_nu_.solveInPlace(R_inv_N_T_);
    Ak_.noalias() = A - B * R_inv_N_T_;
    Hk_.noalias() = Q - (*N) * R_inv_N_T_;
    detail::SymmetrizeInPlace(Hk_);
  } else {
    Ak_ = A;
    Hk_ = Q;
    detail::SymmetrizeInPlace(Hk_);
  }

  const int max_doubling = std::min(opts.max_iterations, 60);
  bool converged = false;
  int iters = 0;
  for (int iter = 0; iter < max_doubling; ++iter) {
    ++iters;
    // W1 = I + Gk * Hk.
    W1_.noalias() = Gk_ * Hk_;
    W1_.diagonal().array() += 1.0;

    lu_nx_.compute(W1_);
    invW1_Ak_ = lu_nx_.solve(Ak_);
    invW1_Gk_ = lu_nx_.solve(Gk_);

    // Ak_next = Ak * (I + Gk * Hk)^-1 * Ak.
    Ak_next_.noalias() = Ak_ * invW1_Ak_;

    // Gk_next = Gk + Ak * (I + Gk * Hk)^-1 * Gk * Ak^T.
    tmp_nx_nx_.noalias() = Ak_ * invW1_Gk_;
    Gk_next_ = Gk_;
    Gk_next_.noalias() += tmp_nx_nx_ * Ak_.transpose();
    detail::SymmetrizeInPlace(Gk_next_);

    // Hk_next = Hk + Ak^T * Hk * (I + Gk * Hk)^-1 * Ak.
    tmp_nx_nx_.noalias() = Ak_.transpose() * Hk_;
    Hk_next_ = Hk_;
    Hk_next_.noalias() += tmp_nx_nx_ * invW1_Ak_;
    detail::SymmetrizeInPlace(Hk_next_);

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

  last_iterations_ = iters;
  P = Hk_;
  if (!ComputeGainFromP(A, B, R_reg_, N, P, K)) {
    return false;
  }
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
  res.K = Matrix::Zero(nu, nx);
  res.P = Matrix::Zero(nx, nx);
  CARE care(nx, nu);
  res.converged = care.Solve(A, B, Q, R, res.K, res.P);
  res.iterations = care.last_iterations();
  if (!res.converged) {
    res.K.setZero();
    res.P.setZero();
  }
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
  res.K = Matrix::Zero(nu, nx);
  res.P = Matrix::Zero(nx, nx);
  CARE care(nx, nu);
  res.converged = care.Solve(A, B, Q, R, N, res.K, res.P);
  res.iterations = care.last_iterations();
  if (!res.converged) {
    res.K.setZero();
    res.P.setZero();
  }
  return res;
}

LqrResult Dlqr(const ConstMatrixRef& A, const ConstMatrixRef& B,
               const ConstMatrixRef& Q, const ConstMatrixRef& R) {
  detail::CheckSquare(A, "A");
  detail::CheckPositive(static_cast<int>(B.cols()), "nu");
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  LqrResult res;
  res.K = Matrix::Zero(nu, nx);
  res.P = Matrix::Zero(nx, nx);
  DARE dare(nx, nu);
  res.converged = dare.Solve(A, B, Q, R, res.K, res.P);
  res.iterations = dare.last_iterations();
  if (!res.converged) {
    res.K.setZero();
    res.P.setZero();
  }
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
  res.K = Matrix::Zero(nu, nx);
  res.P = Matrix::Zero(nx, nx);
  DARE dare(nx, nu);
  res.converged = dare.Solve(A, B, Q, R, N, res.K, res.P);
  res.iterations = dare.last_iterations();
  if (!res.converged) {
    res.K.setZero();
    res.P.setZero();
  }
  return res;
}

FHDTLQR::FHDTLQR(int nx, int nu) { Resize(nx, nu); }

void FHDTLQR::Resize(int nx, int nu) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  nx_ = nx;
  nu_ = nu;
  A_buf_.resize(nx, nx);
  B_buf_.resize(nx, nu);
  Q_buf_.resize(nx, nx);
  R_buf_.resize(nu, nu);
  N_buf_.resize(nx, nu);
  k1_.resize(nx, nx);
  k2_.resize(nx, nx);
  k3_.resize(nx, nx);
  k4_.resize(nx, nx);
  P_cur_.resize(nx, nx);
  P_tmp_.resize(nx, nx);
  BT_P_.resize(nu, nx);
  K_tmp_.resize(nu, nx);
}

void FHDTLQR::EnsureSize(int nx, int nu) const {
  if (nx_ != nx || nu_ != nu) {
    const_cast<FHDTLQR*>(this)->Resize(nx, nu);
  }
}

bool FHDTLQR::RiccatiRhs(double t, const ConstMatrixRef& P,
                         const TimeVaryingModelFn& model_fn, MatrixRef P_dot,
                         MatrixRef K_out) const {
  A_buf_.setZero();
  B_buf_.setZero();
  Q_buf_.setZero();
  R_buf_.setZero();
  N_buf_.setZero();
  model_fn(t, MatrixRef(A_buf_), MatrixRef(B_buf_), MatrixRef(Q_buf_),
           MatrixRef(R_buf_), MatrixRef(N_buf_));

  detail::SymmetrizeInPlace(R_buf_);
  r_llt_.compute(R_buf_);
  if (r_llt_.info() != Eigen::Success) {
    return false;
  }

  BT_P_.noalias() = B_buf_.transpose() * P;
  BT_P_.noalias() += N_buf_.transpose();
  K_out = BT_P_;
  r_llt_.solveInPlace(K_out);

  // Backward-time derivative dP/dtau = -dP/dt for finite-horizon LQR ODE:
  // dP/d(tau) = Q + A^T P + P A - (P B + N) R^-1 (B^T P + N^T)
  P_dot = Q_buf_;
  detail::SymmetrizeInPlace(P_dot);
  P_dot.noalias() += A_buf_.transpose() * P;
  P_dot.noalias() += P * A_buf_;
  P_dot.noalias() -= BT_P_.transpose() * K_out;
  detail::SymmetrizeInPlace(P_dot);
  return P_dot.allFinite() && K_out.allFinite();
}

FHDTLQR::Result FHDTLQR::Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
                               const ConstMatrixRef& Q, const ConstMatrixRef& R,
                               const ConstMatrixRef& Qf, double t0, double tf,
                               int num_steps, const ConstMatrixRef& N) const {
  detail::CheckSquare(A, "A");
  detail::CheckPositive(static_cast<int>(B.cols()), "nu");
  const int nx = static_cast<int>(A.rows());
  const int nu = static_cast<int>(B.cols());
  detail::CheckShape(B, nx, nu, "B");
  detail::CheckShape(Q, nx, nx, "Q");
  detail::CheckShape(R, nu, nu, "R");
  detail::CheckShape(Qf, nx, nx, "Qf");
  if (N.size() > 0) {
    detail::CheckShape(N, nx, nu, "N");
  }

  Matrix A_c = A;
  Matrix B_c = B;
  Matrix Q_c = Q;
  Matrix R_c = R;
  Matrix N_c = (N.size() > 0) ? Matrix(N) : Matrix::Zero(nx, nu);

  return Solve(
      nx, nu,
      [A_c, B_c, Q_c, R_c, N_c](double /*t*/, MatrixRef Am, MatrixRef Bm,
                                MatrixRef Qm, MatrixRef Rm, MatrixRef Nm) {
        Am = A_c;
        Bm = B_c;
        Qm = Q_c;
        Rm = R_c;
        Nm = N_c;
      },
      Qf, t0, tf, num_steps);
}

FHDTLQR::Result FHDTLQR::Solve(int nx, int nu,
                               const TimeVaryingModelFn& model_fn,
                               const ConstMatrixRef& Qf, double t0, double tf,
                               int num_steps) const {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  detail::CheckPositive(num_steps, "num_steps");
  detail::CheckShape(Qf, nx, nx, "Qf");
  if (!model_fn) {
    throw std::invalid_argument("FHDTLQR model_fn must not be empty");
  }
  if (!std::isfinite(t0) || !std::isfinite(tf) || tf <= t0) {
    throw std::invalid_argument("FHDTLQR requires finite t0 < tf");
  }

  EnsureSize(nx, nu);

  Result res;
  res.time.resize(static_cast<std::size_t>(num_steps) + 1);
  res.P.assign(static_cast<std::size_t>(num_steps) + 1, Matrix::Zero(nx, nx));
  res.K.assign(static_cast<std::size_t>(num_steps) + 1, Matrix::Zero(nu, nx));
  res.policy.Resize(nx, nu, num_steps + 1);

  const double h = (tf - t0) / static_cast<double>(num_steps);
  const double half_h = 0.5 * h;
  const double sixth_h = h / 6.0;

  P_cur_ = 0.5 * (Qf + Qf.transpose());
  res.time[static_cast<std::size_t>(num_steps)] = tf;
  res.P[static_cast<std::size_t>(num_steps)] = P_cur_;

  if (!RiccatiRhs(tf, P_cur_, model_fn, MatrixRef(k1_),
                  MatrixRef(res.K[static_cast<std::size_t>(num_steps)]))) {
    res.converged = false;
    return res;
  }

  // Integrate P(t) backward from P(tf) = Qf down to t0 via 4th-order RK4
  // using positive step h in reversed time tau = tf - t.
  for (int k = num_steps - 1; k >= 0; --k) {
    const double tk = t0 + static_cast<double>(k) * h;
    const double tk_next = tk + h;
    const double tk_mid = tk + half_h;

    if (!RiccatiRhs(tk_next, P_cur_, model_fn, MatrixRef(k1_),
                    MatrixRef(K_tmp_))) {
      res.converged = false;
      return res;
    }
    P_tmp_.noalias() = P_cur_ + half_h * k1_;
    if (!RiccatiRhs(tk_mid, P_tmp_, model_fn, MatrixRef(k2_),
                    MatrixRef(K_tmp_))) {
      res.converged = false;
      return res;
    }
    P_tmp_.noalias() = P_cur_ + half_h * k2_;
    if (!RiccatiRhs(tk_mid, P_tmp_, model_fn, MatrixRef(k3_),
                    MatrixRef(K_tmp_))) {
      res.converged = false;
      return res;
    }
    P_tmp_.noalias() = P_cur_ + h * k3_;
    if (!RiccatiRhs(tk, P_tmp_, model_fn, MatrixRef(k4_), MatrixRef(K_tmp_))) {
      res.converged = false;
      return res;
    }

    P_cur_.noalias() += sixth_h * (k1_ + 2.0 * k2_ + 2.0 * k3_ + k4_);
    detail::SymmetrizeInPlace(P_cur_);
    if (!P_cur_.allFinite()) {
      res.converged = false;
      return res;
    }

    const auto idx = static_cast<std::size_t>(k);
    res.time[idx] = tk;
    res.P[idx] = P_cur_;
    if (!RiccatiRhs(tk, P_cur_, model_fn, MatrixRef(k1_),
                    MatrixRef(res.K[idx]))) {
      res.converged = false;
      return res;
    }
  }

  const std::vector<Vector> zeros_x(static_cast<std::size_t>(num_steps) + 1,
                                    Vector::Zero(nx));
  const std::vector<Vector> zeros_u(static_cast<std::size_t>(num_steps) + 1,
                                    Vector::Zero(nu));
  std::vector<Matrix> policy_K(res.K.size());
  for (std::size_t i = 0; i < res.K.size(); ++i) {
    policy_K[i] = -res.K[i];
  }
  res.policy.SetTrajectory(res.time, zeros_x, zeros_u, policy_K,
                           InterpolationType::kLinear);
  res.converged = true;
  return res;
}

}  // namespace ct
