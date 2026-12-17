#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include "ct/control.hpp"

#include "ct/types.hpp"

namespace ct {

/// Result of LQR/CARE/DARE solve under stabilizing convention u = -K * x.
struct LqrResult {
  bool converged = false;
  int iterations = 0;
  Matrix K;
  Matrix P;
};

/// Continuous Algebraic Riccati Equation solver:
///   A^T P + P A - (P B + N) R^-1 (B^T P + N^T) + Q = 0
///   K = R^-1 (B^T P + N^T), u = -K * x.
/// Uses Hamiltonian Matrix Sign iteration with pre-allocated workspaces so
/// steady-state solves perform zero heap allocations once Resize(nx, nu) has
/// been called (Schur fallback may allocate on borderline cases).
class CARE {
 public:
  struct Options {
    int max_iterations = 100;
    double tolerance = 1e-11;
    bool determinant_scaling = true;
  };

  CARE() = default;
  CARE(int nx, int nu);

  void Resize(int nx, int nu);
  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] int last_iterations() const { return last_iterations_; }

  bool Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
             const ConstMatrixRef& Q, const ConstMatrixRef& R, MatrixRef K,
             MatrixRef P, const Options& opts) const;

  bool Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
             const ConstMatrixRef& Q, const ConstMatrixRef& R, MatrixRef K,
             MatrixRef P) const {
    return Solve(A, B, Q, R, K, P, Options{});
  }

  /// Cross-term overload with x^T Q x + u^T R u + 2 x^T N u (N is nx x nu).
  bool Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
             const ConstMatrixRef& Q, const ConstMatrixRef& R,
             const ConstMatrixRef& N, MatrixRef K, MatrixRef P,
             const Options& opts) const;

  bool Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
             const ConstMatrixRef& Q, const ConstMatrixRef& R,
             const ConstMatrixRef& N, MatrixRef K, MatrixRef P) const {
    return Solve(A, B, Q, R, N, K, P, Options{});
  }

 private:
  void EnsureSize(int nx, int nu) const;

  mutable int nx_ = 0;
  mutable int nu_ = 0;
  mutable int last_iterations_ = 0;

  mutable Matrix A_eff_;
  mutable Matrix Q_eff_;
  mutable Matrix Q_sym_;
  mutable Matrix R_sym_;
  mutable Matrix R_inv_B_T_;
  mutable Matrix R_inv_N_T_;
  mutable Matrix S_;
  mutable Matrix H_;
  mutable Matrix Z_;
  mutable Matrix Z_inv_;
  mutable Matrix I_2n_;
  mutable Matrix Z_next_;
  mutable Matrix ls_A_;
  mutable Matrix ls_B_;
  mutable Matrix normal_mat_;
  mutable Matrix normal_rhs_;
  mutable Matrix B_T_P_;
  mutable Matrix res_;
  mutable Matrix tmp_nx_nx_;

  mutable Eigen::LLT<Matrix> r_llt_{Matrix::Zero(0, 0)};
  mutable Eigen::PartialPivLU<Matrix> h_lu_;
  mutable Eigen::LLT<Matrix> normal_llt_{Matrix::Zero(0, 0)};
  mutable Eigen::ColPivHouseholderQR<Matrix> qr_solver_;
};

/// Discrete Algebraic Riccati Equation solver:
///   P = Q + A^T P A - (A^T P B + N)(R + B^T P B)^-1 (B^T P A + N^T)
///   K = (R + B^T P B)^-1 (B^T P A + N^T), u = -K * x.
/// Supports quadratic Structure-Preserving Doubling (SDA) and Joseph-form
/// value iteration with zero runtime allocations after Resize(nx, nu).
class DARE {
 public:
  enum class Method : std::uint8_t {
    kDoubling,
    kValueIteration,
  };

  struct Options {
    Method method = Method::kDoubling;
    int max_iterations = 200;
    double tolerance = 1e-11;
    double r_regularization = 0.0;
  };

  DARE() = default;
  DARE(int nx, int nu);

  void Resize(int nx, int nu);
  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] int last_iterations() const { return last_iterations_; }

  bool Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
             const ConstMatrixRef& Q, const ConstMatrixRef& R, MatrixRef K,
             MatrixRef P, const Options& opts) const;

  bool Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
             const ConstMatrixRef& Q, const ConstMatrixRef& R, MatrixRef K,
             MatrixRef P) const {
    return Solve(A, B, Q, R, K, P, Options{});
  }

  /// Cross-term overload with x^T Q x + u^T R u + 2 x^T N u (N is nx x nu).
  bool Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
             const ConstMatrixRef& Q, const ConstMatrixRef& R,
             const ConstMatrixRef& N, MatrixRef K, MatrixRef P,
             const Options& opts) const;

  bool Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
             const ConstMatrixRef& Q, const ConstMatrixRef& R,
             const ConstMatrixRef& N, MatrixRef K, MatrixRef P) const {
    return Solve(A, B, Q, R, N, K, P, Options{});
  }

 private:
  void EnsureSize(int nx, int nu) const;
  bool SolveDoubling(const ConstMatrixRef& A, const ConstMatrixRef& B,
                     const ConstMatrixRef& Q, const ConstMatrixRef& R,
                     const ConstMatrixRef* N, MatrixRef K, MatrixRef P,
                     const Options& opts) const;
  bool SolveValueIteration(const ConstMatrixRef& A, const ConstMatrixRef& B,
                           const ConstMatrixRef& Q, const ConstMatrixRef& R,
                           const ConstMatrixRef* N, MatrixRef K, MatrixRef P,
                           const Options& opts) const;
  bool ComputeGainFromP(const ConstMatrixRef& A, const ConstMatrixRef& B,
                        const ConstMatrixRef& R_reg, const ConstMatrixRef* N,
                        const ConstMatrixRef& P, MatrixRef K) const;

  mutable int nx_ = 0;
  mutable int nu_ = 0;
  mutable int last_iterations_ = 0;
  mutable Matrix R_reg_;

  // Value-iteration + gain scratch
  mutable Matrix A_cl_;
  mutable Matrix B_T_P_;
  mutable Matrix H_;
  mutable Matrix G_;
  mutable Matrix P_next_;
  mutable Matrix tmp_nx_nx_;
  mutable Matrix tmp_nx_nx_2_;
  mutable Matrix tmp_nu_nx_;

  // Doubling (SDA) scratch
  mutable Matrix Ak_;
  mutable Matrix Gk_;
  mutable Matrix Hk_;
  mutable Matrix Ak_next_;
  mutable Matrix Gk_next_;
  mutable Matrix Hk_next_;
  mutable Matrix W1_;
  mutable Matrix LU_W1_;
  mutable Matrix invW1_Ak_;
  mutable Matrix invW1_Gk_;
  mutable Matrix R_inv_B_T_;
  mutable Matrix R_inv_N_T_;
  mutable Matrix A_eff_;
  mutable Matrix Q_eff_;

  mutable Eigen::LLT<Matrix> llt_nu_{Matrix::Zero(0, 0)};
  mutable Eigen::PartialPivLU<Matrix> lu_nx_;
};

[[nodiscard]] LqrResult Lqr(const ConstMatrixRef& A, const ConstMatrixRef& B,
                            const ConstMatrixRef& Q, const ConstMatrixRef& R);

[[nodiscard]] LqrResult Lqr(const ConstMatrixRef& A, const ConstMatrixRef& B,
                            const ConstMatrixRef& Q, const ConstMatrixRef& R,
                            const ConstMatrixRef& N);

[[nodiscard]] LqrResult Dlqr(const ConstMatrixRef& A, const ConstMatrixRef& B,
                             const ConstMatrixRef& Q, const ConstMatrixRef& R);

[[nodiscard]] LqrResult Dlqr(const ConstMatrixRef& A, const ConstMatrixRef& B,
                             const ConstMatrixRef& Q, const ConstMatrixRef& R,
                             const ConstMatrixRef& N);

/// Finite-Horizon Continuous-Time Differential LQR (FHDTLQR) solver.
/// Integrates the matrix Differential Riccati Equation backward over [t0, tf]
/// via 4th-order Runge-Kutta and populates a linear StateFeedbackPolicy.
class FHDTLQR {
 public:
  struct Result {
    bool converged = false;
    std::vector<double> time;
    std::vector<Matrix> P;
    std::vector<Matrix> K;
    StateFeedbackPolicy policy;
  };

  using TimeVaryingModelFn =
      std::function<void(double t, MatrixRef A, MatrixRef B, MatrixRef Q,
                         MatrixRef R, MatrixRef N)>;

  FHDTLQR() = default;
  FHDTLQR(int nx, int nu);

  void Resize(int nx, int nu);
  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }

  /// Solve LTI finite-horizon LQR over [t0, tf] with num_steps RK4 intervals.
  [[nodiscard]] Result Solve(const ConstMatrixRef& A, const ConstMatrixRef& B,
                             const ConstMatrixRef& Q, const ConstMatrixRef& R,
                             const ConstMatrixRef& Qf, double t0, double tf,
                             int num_steps,
                             const ConstMatrixRef& N = Matrix()) const;

  /// Solve LTV finite-horizon LQR via continuous time-varying callback.
  [[nodiscard]] Result Solve(int nx, int nu, const TimeVaryingModelFn& model_fn,
                             const ConstMatrixRef& Qf, double t0, double tf,
                             int num_steps) const;

 private:
  void EnsureSize(int nx, int nu) const;
  bool RiccatiRhs(double t, const ConstMatrixRef& P,
                  const TimeVaryingModelFn& model_fn, MatrixRef P_dot,
                  MatrixRef K_out) const;

  mutable int nx_ = 0;
  mutable int nu_ = 0;
  mutable Matrix A_buf_;
  mutable Matrix B_buf_;
  mutable Matrix Q_buf_;
  mutable Matrix R_buf_;
  mutable Matrix N_buf_;
  mutable Matrix k1_;
  mutable Matrix k2_;
  mutable Matrix k3_;
  mutable Matrix k4_;
  mutable Matrix P_cur_;
  mutable Matrix P_tmp_;
  mutable Matrix BT_P_;
  mutable Matrix K_tmp_;
  mutable Eigen::LLT<Matrix> r_llt_{Matrix::Zero(0, 0)};
};

}  // namespace ct
