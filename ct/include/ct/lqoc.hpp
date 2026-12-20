#pragma once

#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "ct/types.hpp"

namespace ct {

/// Linear-Quadratic Optimal Control Problem (differential subproblem form):
///   min  0.5 dx_N^T Q_N dx_N + q_N^T dx_N
///      + sum_{k=0}^{N-1} [ 0.5 dx_k^T Q_k dx_k + 0.5 du_k^T R_k du_k
///                          + du_k^T P_k dx_k + q_k^T dx_k + r_k^T du_k ]
///   s.t. dx_0 = 0
///        dx_{k+1} = A_k dx_k + B_k du_k + b_k
///        du_lb_k <= du_k <= du_ub_k  (optional)
///        dx_lb_k <= dx_k <= dx_ub_k  (optional)
///        d_lb_k  <= C_k dx_k + D_k du_k <= d_ub_k  (optional)
/// All buffers can be resized up-front to eliminate runtime heap allocations.
struct LQOCProblem {
  struct Solution {
    std::vector<Vector> dx;   // N + 1 vectors of size nx
    std::vector<Vector> du;   // N vectors of size nu
    std::vector<Matrix> L;    // N feedback matrices (nu x nx): du = lv + L * dx
    std::vector<Vector> lv;   // N feedforward steps (nu)
    std::vector<Vector> lam;  // N + 1 costates (nx), populated when available
    double cost = 0.0;

    void Resize(int nx, int nu, int horizon);
  };

  void Resize(int nx, int nu, int horizon, int max_ng = 0);
  void ClearConstraints();

  int nx = 0;
  int nu = 0;
  int horizon = 0;
  int ng = 0;

  // Quadratic cost: stages 0..N-1 for R/P/r, 0..N for Q/q.
  std::vector<Matrix> Q;  // size N + 1, each (nx x nx)
  std::vector<Matrix> R;  // size N,     each (nu x nu)
  std::vector<Matrix> P;  // size N,     each (nu x nx)
  std::vector<Vector> q;  // size N + 1, each (nx)
  std::vector<Vector> r;  // size N,     each (nu)

  // Affine dynamics: dx_{k+1} = A_k dx_k + B_k du_k + b_k, k = 0..N-1.
  std::vector<Matrix> A;  // size N, each (nx x nx)
  std::vector<Matrix> B;  // size N, each (nx x nu)
  std::vector<Vector> b;  // size N, each (nx)

  // Optional box bounds on du_k (k = 0..N-1) and dx_k (k = 1..N).
  bool has_u_bounds = false;
  std::vector<Vector> du_lb;  // size N, each (nu)
  std::vector<Vector> du_ub;  // size N, each (nu)

  bool has_x_bounds = false;
  std::vector<Vector> dx_lb;  // size N + 1, each (nx)
  std::vector<Vector> dx_ub;  // size N + 1, each (nx)

  // Optional general affine constraints d_lb <= C dx + D du <= d_ub.
  bool has_general_constraints = false;
  std::vector<Matrix> C;     // size N + 1, each (ng x nx)
  std::vector<Matrix> D;     // size N + 1, each (ng x nu) (unused at N)
  std::vector<Vector> d_lb;  // size N + 1, each (ng)
  std::vector<Vector> d_ub;  // size N + 1, each (ng)
};

/// Dynamic LQOC solver supporting Gauss-Newton Riccati recursion
/// (unconstrained), projected-Newton active-set Box-Riccati (control-box
/// constrained), and HPIPM interior-point QP (state/box/general inequality
/// constrained).
class LQOCSolver {
 public:
  enum class Backend : std::uint8_t {
    kAuto,
    kRiccati,
    kBoxRiccati,
    kHpipm,
  };

  struct Options {
    Backend backend = Backend::kAuto;
    double regularization = 0.0;
    double lm_regularization_step = 1e-6;
    int max_iterations = 50;
    double tolerance = 1e-8;
    double inf_bound_threshold = 1e9;
    bool freeze_allocations = false;
    bool warm_start = true;
    bool soft_x_bounds = false;
    double x_slack_l1 = 1e4;
    double x_slack_l2 = 1e3;
    bool fixed_budget = false;
    /// When false, skips HPIPM extraction of stage-wise lv[0..N-1] and
    /// feedback gains L[1..N-1] while still recovering stage-0 L[0] for
    /// split-RTI Feedback(). Keep true for closed-loop iLQR or offline GNMS
    /// policy export.
    bool extract_full_riccati_gains = true;
    /// When false, skips computing sol.cost (sets sol.cost = 0.0) because outer
    /// SQP/RTI solvers evaluate nonlinear cost directly.
    bool compute_solution_cost = true;
  };

  LQOCSolver();
  ~LQOCSolver();
  LQOCSolver(const LQOCSolver&) = delete;
  LQOCSolver& operator=(const LQOCSolver&) = delete;
  LQOCSolver(LQOCSolver&&) noexcept;
  LQOCSolver& operator=(LQOCSolver&&) noexcept;

  /// Pre-allocates Riccati, Box-Riccati, and (if enabled) HPIPM workspaces.
  void Resize(int nx, int nu, int horizon, int max_ng = 0);

  void SetOptions(const Options& opts);
  [[nodiscard]] const Options& options() const { return opts_; }

  bool Solve(const LQOCProblem& problem, LQOCProblem::Solution& sol);

  /// Re-solves with modified linear RHS terms (b, q, r) while reusing the most
  /// recent Riccati factorization when unconstrained (O(N (nx^2 + nu^2))).
  bool SolveWithFixedFactorization(const LQOCProblem& problem,
                                   LQOCProblem::Solution& sol);

  /// Clears stored HPIPM primal-dual warm-start state.
  void ResetWarmStart();

  /// Shifts stored HPIPM primal-dual warm-start state forward by `shift_steps`
  /// MPC stages with zero runtime heap allocations.
  void ShiftWarmStart(int shift_steps);

  [[nodiscard]] int last_hpipm_iters() const { return last_hpipm_iters_; }
  [[nodiscard]] int last_hpipm_status() const { return last_hpipm_status_; }

  [[nodiscard]] static bool HasHpipmSupport();

 private:
  Backend PrepareSolve(const LQOCProblem& problem, LQOCProblem::Solution& sol);
  bool SolveDispatch(const LQOCProblem& problem, LQOCProblem::Solution& sol,
                     bool allow_factor_reuse);
  bool SolveRiccati(const LQOCProblem& problem, LQOCProblem::Solution& sol);
  bool SolveRiccatiRHS(const LQOCProblem& problem, LQOCProblem::Solution& sol);
  void RunRiccatiForwardPass(const LQOCProblem& problem,
                             LQOCProblem::Solution& sol);
  bool SolveBoxRiccati(const LQOCProblem& problem, LQOCProblem::Solution& sol);
  bool FactorBoxFreeSubspace(int k, double base_reg);
  bool SolveHpipm(const LQOCProblem& problem, LQOCProblem::Solution& sol);
  void EnsureRiccatiSize(int nx, int nu, int horizon);

  Options opts_{};
  int nx_ = 0;
  int nu_ = 0;
  int horizon_ = 0;

  // Pre-allocated Riccati backward/forward scratch buffers.
  bool has_riccati_factor_ = false;
  int factor_nx_ = 0;
  int factor_nu_ = 0;
  int factor_horizon_ = 0;
  double factor_reg_ = 0.0;
  std::vector<Matrix> S_;
  std::vector<Vector> sv_;
  std::vector<Matrix> G_k_;
  std::vector<Matrix> L_k_;
  std::vector<Eigen::LLT<Matrix>> h_llt_k_;
  Matrix G_;
  Vector gv_;
  Matrix H_;
  Matrix L_H_;
  Matrix A_T_S_;
  Matrix B_T_S_;
  Matrix P_T_L_;
  Vector sv_Sb_;
  Vector tmp_nx_;
  Vector tmp_nu_;
  Eigen::LLT<Matrix> h_llt_{Matrix::Zero(0, 0)};

  // Pre-allocated Box-Riccati (Projected-Newton + Active-Set) scratch buffers.
  std::vector<std::vector<std::int8_t>> box_act_;
  std::vector<Vector> box_lb_;
  std::vector<Vector> box_ub_;
  std::vector<Vector> box_local_reg_;
  std::vector<Vector> box_delta_lb_;
  std::vector<Vector> box_delta_ub_;
  Vector box_delta_x_;
  std::vector<Vector> box_du_cur_;
  std::vector<Vector> box_dx_cur_;
  std::vector<Vector> box_du_trial_;
  std::vector<Vector> box_dx_trial_;
  std::vector<Vector> box_lam_;
  std::vector<Vector> box_gu_;
  std::vector<Matrix> box_L_cand_;
  std::vector<Vector> box_lv_cand_;
  std::vector<std::uint64_t> box_hash_hist_;
  Matrix box_H_masked_;
  Vector box_u_fix_;
  Vector box_Hu_;
  Vector box_rhs_u_;

  int last_hpipm_iters_ = 0;
  int last_hpipm_status_ = 0;

  struct HpipmWorkspace;
  std::unique_ptr<HpipmWorkspace> hpipm_ws_;
};

}  // namespace ct
