#pragma once

#include <functional>
#include <vector>

#include "ct/dynamics.hpp"
#include "ct/lqoc.hpp"
#include "ct/types.hpp"

namespace ct {

/// Path constraint evaluation: g(t, x, u) in R^ng with lb <= g <= ub.
using StageConstraintFn = std::function<void(
    double t, const ConstVectorRef& x, const ConstVectorRef& u, VectorRef g)>;

/// Path constraint Jacobian: C = dg/dx (ng x nx), D = dg/du (ng x nu).
using StageConstraintJacFn =
    std::function<void(double t, const ConstVectorRef& x,
                       const ConstVectorRef& u, MatrixRef C, MatrixRef D)>;

/// Terminal constraint evaluation: g(t, x) in R^ng with lb <= g <= ub.
using TerminalConstraintFn =
    std::function<void(double t, const ConstVectorRef& x, VectorRef g)>;

/// Terminal constraint Jacobian: C = dg/dx (ng x nx).
using TerminalConstraintJacFn =
    std::function<void(double t, const ConstVectorRef& x, MatrixRef C)>;

/// Shared container and linearizer for general nonlinear inequality and
/// equality path/terminal constraints (lb <= g <= ub).
/// Supports direct LQOC population (for HPIPM) as well as smooth
/// Rockafellar-Wets Augmented Lagrangian Gauss-Newton evaluation/updates
/// (used with Riccati fallback or when HPIPM is disabled).
class ConstraintSet {
 public:
  void AddPathConstraint(int ng, StageConstraintFn eval_fn,
                         const ConstVectorRef& lb, const ConstVectorRef& ub,
                         StageConstraintJacFn jac_fn = nullptr,
                         double fd_eps = 1e-6);

  void AddTerminalConstraint(int ng, TerminalConstraintFn eval_fn,
                             const ConstVectorRef& lb, const ConstVectorRef& ub,
                             TerminalConstraintJacFn jac_fn = nullptr,
                             double fd_eps = 1e-6);

  void Clear();
  void Resize(int nx, int nu, int horizon);
  void ResetDuals();

  [[nodiscard]] bool empty() const {
    return path_entries_.empty() && term_entries_.empty();
  }
  [[nodiscard]] int total_path_ng() const { return total_path_ng_; }
  [[nodiscard]] int total_term_ng() const { return total_term_ng_; }
  [[nodiscard]] int max_ng() const {
    return (total_path_ng_ > total_term_ng_) ? total_path_ng_ : total_term_ng_;
  }

  /// Returns true when at least one path or terminal entry contains a
  /// non-equality inequality row (lb < ub).
  [[nodiscard]] bool HasInequalities() const;

  /// Total L1 constraint violation across trajectory x[0..N], u[0..N-1].
  [[nodiscard]] double ComputeViolation(
      double t0, double dt, const std::vector<Vector>& x_traj,
      const std::vector<Vector>& u_traj) const;

  /// Total L1 violation restricted to non-equality rows (lb < ub) across
  /// trajectory x[0..N], u[0..N-1].
  [[nodiscard]] double ComputeInequalityViolation(
      double t0, double dt, const std::vector<Vector>& x_traj,
      const std::vector<Vector>& u_traj) const;

  /// Evaluates smooth-L1 buffered hinge penalties over non-equality rows
  /// (lb < ub) across path stages and the terminal state.
  [[nodiscard]] double EvaluateSmoothL1Inequalities(
      double t0, double dt, double weight, double margin, double eps,
      const std::vector<Vector>& x_traj,
      const std::vector<Vector>& u_traj) const;

  /// Adds smooth-L1 inequality first-order gradients (q += grad * C^T,
  /// r += grad * D^T) without injecting non-convex SDF Hessian curvature.
  void AddSmoothL1InequalityStageGradient(double t, double weight,
                                          double margin, double eps,
                                          const ConstVectorRef& x,
                                          const ConstVectorRef& u, VectorRef q,
                                          VectorRef r) const;

  /// Adds smooth-L1 inequality first-order terminal gradients
  /// (qf += grad * C^T).
  void AddSmoothL1InequalityTerminalGradient(double t, double weight,
                                             double margin, double eps,
                                             const ConstVectorRef& x,
                                             VectorRef qf) const;

  /// Populates linearized general constraints into LQOCProblem around
  /// nominal trajectories x_nom[0..N], u_nom[0..N-1].
  void PopulateLQOCProblem(double t0, double dt,
                           const std::vector<Vector>& x_nom,
                           const std::vector<Vector>& u_nom,
                           LQOCProblem& prob) const;

  /// Shifts linearized constraint bounds d_lb/d_ub for Second-Order
  /// Correction (SOC) using the curvature residual at (x_try, u_try).
  void ApplySocBoundOffset(double t0, double dt,
                           const std::vector<Vector>& x_try,
                           const std::vector<Vector>& u_try,
                           const LQOCProblem::Solution& sol,
                           LQOCProblem& prob) const;

  /// Evaluates total Rockafellar-Wets Augmented Lagrangian term across stages
  /// and terminal state.
  [[nodiscard]] double EvaluateAugmentedLagrangian(
      double t0, double dt, double rho, const std::vector<Vector>& x_traj,
      const std::vector<Vector>& u_traj) const;

  void AddAugmentedLagrangianStageQuad(int stage, double t, double rho,
                                       const ConstVectorRef& x,
                                       const ConstVectorRef& u, MatrixRef Q,
                                       MatrixRef R, MatrixRef P, VectorRef q,
                                       VectorRef r) const;

  void AddAugmentedLagrangianTerminalQuad(double t, double rho,
                                          const ConstVectorRef& x, MatrixRef Qf,
                                          VectorRef qf) const;

  void UpdateDuals(double t0, double dt, double rho,
                   const std::vector<Vector>& x_traj,
                   const std::vector<Vector>& u_traj);

  /// Helpers for sparse NLP solvers (DmsSolver): copy raw path/terminal bounds
  /// and evaluate stacked g(t, x, u) and optional dense Jacobians (C, D).
  void FillBounds(VectorRef path_lb, VectorRef path_ub, VectorRef term_lb,
                  VectorRef term_ub) const;
  void EvalStage(double t, const ConstVectorRef& x, const ConstVectorRef& u,
                 VectorRef g, MatrixRef C, MatrixRef D, bool compute_jac) const;
  void EvalTerminal(double t, const ConstVectorRef& x, VectorRef g, MatrixRef C,
                    bool compute_jac) const;

 private:
  struct PathEntry {
    int ng = 0;
    StageConstraintFn eval_fn;
    StageConstraintJacFn jac_fn;
    Vector lb;
    Vector ub;
    double fd_eps = 1e-6;
    FiniteDiffLinearizer fd;
    mutable Vector g;
    mutable Matrix C;
    mutable Matrix D;
  };

  struct TermEntry {
    int ng = 0;
    TerminalConstraintFn eval_fn;
    TerminalConstraintJacFn jac_fn;
    Vector lb;
    Vector ub;
    double fd_eps = 1e-6;
    mutable Vector g;
    mutable Matrix C;
    mutable Vector x_pert;
    mutable Vector g_plus;
    mutable Vector g_minus;
  };

  void EvalPathEntry(const PathEntry& e, double t, const ConstVectorRef& x,
                     const ConstVectorRef& u) const;
  void LinPathEntry(const PathEntry& e, double t, const ConstVectorRef& x,
                    const ConstVectorRef& u) const;
  void EvalTermEntry(const TermEntry& e, double t,
                     const ConstVectorRef& x) const;
  void LinTermEntry(const TermEntry& e, double t,
                    const ConstVectorRef& x) const;
  [[nodiscard]] double ComputeViolationImpl(double t0, double dt,
                                            const std::vector<Vector>& x_traj,
                                            const std::vector<Vector>& u_traj,
                                            bool skip_equalities) const;

  int nx_ = 0;
  int nu_ = 0;
  int horizon_ = 0;
  int total_path_ng_ = 0;
  int total_term_ng_ = 0;

  std::vector<PathEntry> path_entries_;
  std::vector<TermEntry> term_entries_;

  std::vector<Vector> lambda_path_;  // horizon_ vectors of total_path_ng_
  Vector lambda_term_;               // total_term_ng_

  mutable Matrix tmp_xx_;
  mutable Matrix tmp_uu_;
  mutable Matrix tmp_ux_;
  mutable Vector tmp_x_;
  mutable Vector tmp_u_;
  mutable Vector active_grad_;
};

}  // namespace ct
