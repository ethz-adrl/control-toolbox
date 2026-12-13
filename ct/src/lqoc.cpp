#include "ct/lqoc.hpp"

#include <algorithm>
#include <memory>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#ifdef CT_USE_HPIPM
extern "C" {
#include <blasfeo_d_aux_ext_dep.h>
#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_ipm.h>
#include <hpipm_d_ocp_qp_sol.h>
}
#endif

namespace ct {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

void ValidateProblem(const LQOCProblem& p) {
  detail::CheckPositive(p.nx, "LQOCProblem.nx");
  detail::CheckPositive(p.nu, "LQOCProblem.nu");
  detail::CheckPositive(p.horizon, "LQOCProblem.horizon");

  const auto N = static_cast<size_t>(p.horizon);
  if (p.Q.size() != N + 1 || p.q.size() != N + 1 || p.R.size() != N ||
      p.P.size() != N || p.r.size() != N || p.A.size() != N ||
      p.B.size() != N || p.b.size() != N) {
    throw std::invalid_argument(
        "LQOCProblem vector lengths do not match horizon");
  }
  for (size_t k = 0; k <= N; ++k) {
    detail::CheckShape(p.Q[k], p.nx, p.nx, "Q[k]");
    detail::CheckFinite(p.Q[k], "Q[k]");
    detail::CheckSize(p.q[k], p.nx, "q[k]");
    detail::CheckFinite(p.q[k], "q[k]");
  }
  for (size_t k = 0; k < N; ++k) {
    detail::CheckShape(p.R[k], p.nu, p.nu, "R[k]");
    detail::CheckFinite(p.R[k], "R[k]");
    detail::CheckShape(p.P[k], p.nu, p.nx, "P[k]");
    detail::CheckFinite(p.P[k], "P[k]");
    detail::CheckSize(p.r[k], p.nu, "r[k]");
    detail::CheckFinite(p.r[k], "r[k]");
    detail::CheckShape(p.A[k], p.nx, p.nx, "A[k]");
    detail::CheckFinite(p.A[k], "A[k]");
    detail::CheckShape(p.B[k], p.nx, p.nu, "B[k]");
    detail::CheckFinite(p.B[k], "B[k]");
    detail::CheckSize(p.b[k], p.nx, "b[k]");
    detail::CheckFinite(p.b[k], "b[k]");
  }
  if (p.has_u_bounds) {
    if (p.du_lb.size() != N || p.du_ub.size() != N) {
      throw std::invalid_argument(
          "LQOCProblem u bounds length does not match horizon");
    }
    for (size_t k = 0; k < N; ++k) {
      detail::CheckBounds(p.du_lb[k], p.du_ub[k], p.nu, "du");
    }
  }
  if (p.has_x_bounds) {
    if (p.dx_lb.size() != N + 1 || p.dx_ub.size() != N + 1) {
      throw std::invalid_argument(
          "LQOCProblem x bounds length does not match horizon + 1");
    }
    for (size_t k = 1; k <= N; ++k) {
      detail::CheckBounds(p.dx_lb[k], p.dx_ub[k], p.nx, "dx");
    }
  }
  if (p.has_general_constraints) {
    detail::CheckPositive(p.ng, "LQOCProblem.ng");
    if (p.C.size() != N + 1 || p.D.size() != N + 1 || p.d_lb.size() != N + 1 ||
        p.d_ub.size() != N + 1) {
      throw std::invalid_argument(
          "LQOCProblem general constraint lengths do not match horizon + 1");
    }
    for (size_t k = 0; k <= N; ++k) {
      detail::CheckShape(p.C[k], p.ng, p.nx, "C[k]");
      detail::CheckFinite(p.C[k], "C[k]");
      if (k < N) {
        detail::CheckShape(p.D[k], p.ng, p.nu, "D[k]");
        detail::CheckFinite(p.D[k], "D[k]");
      }
      detail::CheckBounds(p.d_lb[k], p.d_ub[k], p.ng, "d");
    }
  }
}

bool HasActiveConstraints(const LQOCProblem& p) {
  return p.has_u_bounds || p.has_x_bounds || p.has_general_constraints;
}

double ComputeSolutionCost(const LQOCProblem& p,
                           const LQOCProblem::Solution& sol, Vector& tmp_nx,
                           Vector& tmp_nu) {
  double cost = 0.0;
  for (int k = 0; k < p.horizon; ++k) {
    const Vector& dx = sol.dx[k];
    const Vector& du = sol.du[k];
    tmp_nx.noalias() = p.Q[k] * dx;
    cost += 0.5 * dx.dot(tmp_nx) + p.q[k].dot(dx);
    tmp_nu.noalias() = p.R[k] * du;
    cost += 0.5 * du.dot(tmp_nu) + p.r[k].dot(du);
    tmp_nu.noalias() = p.P[k] * dx;
    cost += du.dot(tmp_nu);
  }
  const Vector& dx_N = sol.dx[p.horizon];
  tmp_nx.noalias() = p.Q[p.horizon] * dx_N;
  cost += 0.5 * dx_N.dot(tmp_nx) + p.q[p.horizon].dot(dx_N);
  return cost;
}

#ifdef CT_USE_HPIPM
void FillBoundMasks(const Vector& lb_in, const Vector& ub_in, double cap,
                    Vector& lb_out, Vector& ub_out, Vector& lb_mask,
                    Vector& ub_mask) {
  for (Eigen::Index i = 0; i < lb_out.size(); ++i) {
    const double lo = lb_in(i);
    const double hi = ub_in(i);
    if (std::isfinite(lo) && std::abs(lo) < cap) {
      lb_out(i) = lo;
      lb_mask(i) = 1.0;
    } else {
      lb_out(i) = 0.0;
      lb_mask(i) = 0.0;
    }
    if (std::isfinite(hi) && std::abs(hi) < cap) {
      ub_out(i) = hi;
      ub_mask(i) = 1.0;
    } else {
      ub_out(i) = 0.0;
      ub_mask(i) = 0.0;
    }
  }
}
#endif

}  // namespace

void LQOCProblem::Solution::Resize(int nx_in, int nu_in, int horizon_in) {
  detail::CheckPositive(nx_in, "nx");
  detail::CheckPositive(nu_in, "nu");
  detail::CheckPositive(horizon_in, "horizon");

  dx.assign(horizon_in + 1, Vector::Zero(nx_in));
  du.assign(horizon_in, Vector::Zero(nu_in));
  L.assign(horizon_in, Matrix::Zero(nu_in, nx_in));
  lv.assign(horizon_in, Vector::Zero(nu_in));
  lam.assign(horizon_in + 1, Vector::Zero(nx_in));
  cost = 0.0;
}

void LQOCProblem::Resize(int nx_in, int nu_in, int horizon_in, int max_ng) {
  detail::CheckPositive(nx_in, "nx");
  detail::CheckPositive(nu_in, "nu");
  detail::CheckPositive(horizon_in, "horizon");
  detail::CheckNonNegative(max_ng, "max_ng");

  nx = nx_in;
  nu = nu_in;
  horizon = horizon_in;
  ng = max_ng;

  Q.assign(horizon + 1, Matrix::Zero(nx, nx));
  R.assign(horizon, Matrix::Zero(nu, nu));
  P.assign(horizon, Matrix::Zero(nu, nx));
  q.assign(horizon + 1, Vector::Zero(nx));
  r.assign(horizon, Vector::Zero(nu));

  A.assign(horizon, Matrix::Zero(nx, nx));
  B.assign(horizon, Matrix::Zero(nx, nu));
  b.assign(horizon, Vector::Zero(nx));

  du_lb.assign(horizon, Vector::Constant(nu, -kInf));
  du_ub.assign(horizon, Vector::Constant(nu, kInf));
  dx_lb.assign(horizon + 1, Vector::Constant(nx, -kInf));
  dx_ub.assign(horizon + 1, Vector::Constant(nx, kInf));

  C.assign(horizon + 1, Matrix::Zero(ng, nx));
  D.assign(horizon + 1, Matrix::Zero(ng, nu));
  d_lb.assign(horizon + 1, Vector::Constant(ng, -kInf));
  d_ub.assign(horizon + 1, Vector::Constant(ng, kInf));
}

void LQOCProblem::ClearConstraints() {
  has_u_bounds = false;
  has_x_bounds = false;
  has_general_constraints = false;
  for (auto& v : du_lb) v.setConstant(-kInf);
  for (auto& v : du_ub) v.setConstant(kInf);
  for (auto& v : dx_lb) v.setConstant(-kInf);
  for (auto& v : dx_ub) v.setConstant(kInf);
  for (auto& v : d_lb) v.setConstant(-kInf);
  for (auto& v : d_ub) v.setConstant(kInf);
}

struct LQOCSolver::HpipmWorkspace {
#ifdef CT_USE_HPIPM
  int nx = 0;
  int nu = 0;
  int N = 0;
  int ng = 0;
  bool active_u = false;
  bool active_x = false;
  bool active_g = false;
  bool allocated = false;

  void* dim_ptr = nullptr;
  void* qp_ptr = nullptr;
  void* sol_ptr = nullptr;
  void* arg_ptr = nullptr;
  void* ws_ptr = nullptr;
  size_t dim_cap = 0;
  size_t qp_cap = 0;
  size_t sol_cap = 0;
  size_t arg_cap = 0;
  size_t ws_cap = 0;

  std::vector<int> nx_arr;
  std::vector<int> nu_arr;
  std::vector<int> nbx_arr;
  std::vector<int> nbu_arr;
  std::vector<int> ng_arr;
  std::vector<std::vector<int>> idxbu;
  std::vector<std::vector<int>> idxbx;
  std::vector<Vector> lbu_buf;
  std::vector<Vector> ubu_buf;
  std::vector<Vector> lbu_mask;
  std::vector<Vector> ubu_mask;
  std::vector<Vector> lbx_buf;
  std::vector<Vector> ubx_buf;
  std::vector<Vector> lbx_mask;
  std::vector<Vector> ubx_mask;
  std::vector<Vector> lg_buf;
  std::vector<Vector> ug_buf;
  std::vector<Vector> lg_mask;
  std::vector<Vector> ug_mask;

  std::vector<int*> idxbu_ptrs;
  std::vector<int*> idxbx_ptrs;
  std::vector<double*> A_ptrs;
  std::vector<double*> B_ptrs;
  std::vector<double*> b_ptrs;
  std::vector<double*> Q_ptrs;
  std::vector<double*> R_ptrs;
  std::vector<double*> S_ptrs;
  std::vector<double*> q_ptrs;
  std::vector<double*> r_ptrs;
  std::vector<double*> lbu_ptrs;
  std::vector<double*> ubu_ptrs;
  std::vector<double*> lbx_ptrs;
  std::vector<double*> ubx_ptrs;
  std::vector<double*> C_ptrs;
  std::vector<double*> D_ptrs;
  std::vector<double*> lg_ptrs;
  std::vector<double*> ug_ptrs;

  std::vector<char> dim_mem;
  std::vector<char> qp_mem;
  std::vector<char> sol_mem;
  std::vector<char> arg_mem;
  std::vector<char> ws_mem;

  struct d_ocp_qp_dim dim{};
  struct d_ocp_qp qp{};
  struct d_ocp_qp_sol qp_sol{};
  struct d_ocp_qp_ipm_arg arg{};
  struct d_ocp_qp_ipm_ws ws{};

  Matrix ric_S1;
  Matrix ric_Lr0;
  Matrix ric_Lr0_inv;
  Matrix ric_Lr0_inv_T;
  Matrix I_nu;
  Matrix ric_G0;
  Matrix ric_tmp;

  void Resize(int nx_in, int nu_in, int horizon_in, int ng_in) {
    if (allocated && nx == nx_in && nu == nu_in && N == horizon_in &&
        ng == ng_in) {
      return;
    }
    nx = nx_in;
    nu = nu_in;
    N = horizon_in;
    ng = ng_in;

    // Match HPIPM convention: nx[0] = 0 (since dx_0 = 0 is fixed), nu[N] = 0.
    nx_arr.assign(N + 1, nx);
    nx_arr[0] = 0;
    nu_arr.assign(N + 1, nu);
    nu_arr[N] = 0;

    nbx_arr.assign(N + 1, nx);
    nbx_arr[0] = 0;
    nbu_arr.assign(N + 1, nu);
    nbu_arr[N] = 0;
    ng_arr.assign(N + 1, ng);

    idxbu.assign(N + 1, std::vector<int>(nu));
    idxbx.assign(N + 1, std::vector<int>(nx));
    for (int k = 0; k <= N; ++k) {
      for (int i = 0; i < nu; ++i) idxbu[k][i] = i;
      for (int i = 0; i < nx; ++i) idxbx[k][i] = i;
    }

    lbu_buf.assign(N + 1, Vector::Constant(nu, -1e9));
    ubu_buf.assign(N + 1, Vector::Constant(nu, 1e9));
    lbu_mask.assign(N + 1, Vector::Zero(nu));
    ubu_mask.assign(N + 1, Vector::Zero(nu));
    lbx_buf.assign(N + 1, Vector::Constant(nx, -1e9));
    ubx_buf.assign(N + 1, Vector::Constant(nx, 1e9));
    lbx_mask.assign(N + 1, Vector::Zero(nx));
    ubx_mask.assign(N + 1, Vector::Zero(nx));
    lg_buf.assign(N + 1, Vector::Constant(ng, -1e9));
    ug_buf.assign(N + 1, Vector::Constant(ng, 1e9));
    lg_mask.assign(N + 1, Vector::Zero(ng));
    ug_mask.assign(N + 1, Vector::Zero(ng));

    idxbu_ptrs.resize(N + 1, nullptr);
    idxbx_ptrs.resize(N + 1, nullptr);
    A_ptrs.resize(N, nullptr);
    B_ptrs.resize(N, nullptr);
    b_ptrs.resize(N, nullptr);
    Q_ptrs.resize(N + 1, nullptr);
    R_ptrs.resize(N + 1, nullptr);
    S_ptrs.resize(N + 1, nullptr);
    q_ptrs.resize(N + 1, nullptr);
    r_ptrs.resize(N + 1, nullptr);
    lbu_ptrs.resize(N + 1, nullptr);
    ubu_ptrs.resize(N + 1, nullptr);
    lbx_ptrs.resize(N + 1, nullptr);
    ubx_ptrs.resize(N + 1, nullptr);
    C_ptrs.resize(N + 1, nullptr);
    D_ptrs.resize(N + 1, nullptr);
    lg_ptrs.resize(N + 1, nullptr);
    ug_ptrs.resize(N + 1, nullptr);

    auto align64 = [](std::vector<char>& buf, size_t bytes) -> void* {
      size_t space = bytes + 64u;
      buf.assign(space, 0);
      void* ptr = buf.data();
      void* aligned = std::align(64, bytes, ptr, space);
      if (aligned == nullptr) {
        throw std::bad_alloc();
      }
      return aligned;
    };

    dim_cap = static_cast<size_t>(d_ocp_qp_dim_memsize(N));
    dim_ptr = align64(dim_mem, dim_cap);
    d_ocp_qp_dim_create(N, &dim, dim_ptr);
    for (int k = 0; k <= N; ++k) {
      d_ocp_qp_dim_set_nx(k, nx_arr[k], &dim);
      d_ocp_qp_dim_set_nu(k, nu_arr[k], &dim);
      d_ocp_qp_dim_set_nbx(k, nbx_arr[k], &dim);
      d_ocp_qp_dim_set_nbu(k, nbu_arr[k], &dim);
      d_ocp_qp_dim_set_ng(k, ng_arr[k], &dim);
    }

    qp_cap = static_cast<size_t>(d_ocp_qp_memsize(&dim));
    qp_ptr = align64(qp_mem, qp_cap);
    d_ocp_qp_create(&dim, &qp, qp_ptr);

    sol_cap = static_cast<size_t>(d_ocp_qp_sol_memsize(&dim));
    sol_ptr = align64(sol_mem, sol_cap);
    d_ocp_qp_sol_create(&dim, &qp_sol, sol_ptr);

    arg_cap = static_cast<size_t>(d_ocp_qp_ipm_arg_memsize(&dim));
    arg_ptr = align64(arg_mem, arg_cap);
    d_ocp_qp_ipm_arg_create(&dim, &arg, arg_ptr);
    d_ocp_qp_ipm_arg_set_default(SPEED, &arg);

    ws_cap = static_cast<size_t>(d_ocp_qp_ipm_ws_memsize(&dim, &arg));
    ws_ptr = align64(ws_mem, ws_cap);
    d_ocp_qp_ipm_ws_create(&dim, &arg, &ws, ws_ptr);

    active_u = true;
    active_x = true;
    active_g = (ng > 0);

    ric_S1.resize(nx, nx);
    ric_Lr0.resize(nu, nu);
    ric_Lr0_inv.resize(nu, nu);
    ric_Lr0_inv_T.resize(nu, nu);
    I_nu = Matrix::Identity(nu, nu);
    ric_G0.resize(nu, nx);
    ric_tmp.resize(nu, nx);
    allocated = true;
  }

  // Rebinds HPIPM stage constraint counts (nbu, nbx, ng) inside the already
  // pre-allocated aligned buffers so inactive bound dimensions cost zero in IPM
  // with zero heap allocations.
  void RebindActiveConstraintsInPlace(bool use_u, bool use_x, bool use_g) {
    if (active_u == use_u && active_x == use_x && active_g == use_g) {
      return;
    }
    active_u = use_u;
    active_x = use_x;
    active_g = use_g;

    const int nbu_val = use_u ? nu : 0;
    const int nbx_val = use_x ? nx : 0;
    const int ng_val = use_g ? ng : 0;
    for (int k = 0; k <= N; ++k) {
      nbu_arr[k] = (k < N) ? nbu_val : 0;
      nbx_arr[k] = (k > 0) ? nbx_val : 0;
      ng_arr[k] = ng_val;
    }

    d_ocp_qp_dim_create(N, &dim, dim_ptr);
    for (int k = 0; k <= N; ++k) {
      d_ocp_qp_dim_set_nx(k, nx_arr[k], &dim);
      d_ocp_qp_dim_set_nu(k, nu_arr[k], &dim);
      d_ocp_qp_dim_set_nbx(k, nbx_arr[k], &dim);
      d_ocp_qp_dim_set_nbu(k, nbu_arr[k], &dim);
      d_ocp_qp_dim_set_ng(k, ng_arr[k], &dim);
    }

    d_ocp_qp_create(&dim, &qp, qp_ptr);
    d_ocp_qp_sol_create(&dim, &qp_sol, sol_ptr);
    d_ocp_qp_ipm_arg_create(&dim, &arg, arg_ptr);
    d_ocp_qp_ipm_arg_set_default(SPEED, &arg);
    d_ocp_qp_ipm_ws_create(&dim, &arg, &ws, ws_ptr);
  }
#else
  void Resize(int, int, int, int) {}
#endif
};

LQOCSolver::LQOCSolver() : hpipm_ws_(std::make_unique<HpipmWorkspace>()) {}
LQOCSolver::~LQOCSolver() = default;
LQOCSolver::LQOCSolver(LQOCSolver&&) noexcept = default;
LQOCSolver& LQOCSolver::operator=(LQOCSolver&&) noexcept = default;

bool LQOCSolver::HasHpipmSupport() {
#ifdef CT_USE_HPIPM
  return true;
#else
  return false;
#endif
}

void LQOCSolver::EnsureRiccatiSize(int nx, int nu, int horizon) {
  if (nx_ == nx && nu_ == nu && horizon_ == horizon) {
    return;
  }
  nx_ = nx;
  nu_ = nu;
  horizon_ = horizon;
  has_riccati_factor_ = false;

  S_.assign(horizon + 1, Matrix::Zero(nx, nx));
  sv_.assign(horizon + 1, Vector::Zero(nx));
  G_k_.assign(horizon, Matrix::Zero(nu, nx));
  L_k_.assign(horizon, Matrix::Zero(nu, nx));
  h_llt_k_.clear();
  h_llt_k_.reserve(static_cast<std::size_t>(horizon));
  const Matrix id_nu = Matrix::Identity(nu, nu);
  for (int k = 0; k < horizon; ++k) {
    h_llt_k_.emplace_back(id_nu);
  }
  G_.resize(nu, nx);
  gv_.resize(nu);
  H_.resize(nu, nu);
  L_H_.resize(nu, nu);
  A_T_S_.resize(nx, nx);
  B_T_S_.resize(nu, nx);
  P_T_L_.resize(nx, nx);
  sv_Sb_.resize(nx);
  tmp_nx_.resize(nx);
  tmp_nu_.resize(nu);
  h_llt_.compute(Matrix::Identity(nu, nu));
}

void LQOCSolver::Resize(int nx, int nu, int horizon, int max_ng) {
  detail::CheckPositive(nx, "nx");
  detail::CheckPositive(nu, "nu");
  detail::CheckPositive(horizon, "horizon");
  detail::CheckNonNegative(max_ng, "max_ng");
  EnsureRiccatiSize(nx, nu, horizon);
  hpipm_ws_->Resize(nx, nu, horizon, max_ng);
}

LQOCSolver::Backend LQOCSolver::PrepareSolve(const LQOCProblem& problem,
                                             LQOCProblem::Solution& sol) {
  ValidateProblem(problem);
  if (static_cast<int>(sol.dx.size()) != problem.horizon + 1 ||
      static_cast<int>(sol.dx[0].size()) != problem.nx ||
      static_cast<int>(sol.du[0].size()) != problem.nu) {
    if (opts_.freeze_allocations) {
      throw std::runtime_error(
          "LQOCProblem::Solution resize blocked with freeze_allocations=true");
    }
    sol.Resize(problem.nx, problem.nu, problem.horizon);
  }
  if (opts_.freeze_allocations &&
      (nx_ != problem.nx || nu_ != problem.nu || horizon_ != problem.horizon)) {
    throw std::runtime_error(
        "LQOCSolver Riccati workspace resize blocked with "
        "freeze_allocations=true");
  }

  Backend backend = opts_.backend;
  if (backend == Backend::kAuto) {
    backend =
        HasActiveConstraints(problem) ? Backend::kHpipm : Backend::kRiccati;
  }
  if (backend == Backend::kHpipm && !HasHpipmSupport()) {
    throw std::runtime_error(
        "LQOCSolver::Backend::kHpipm requested, but built without HPIPM");
  }
  return backend;
}

bool LQOCSolver::Solve(const LQOCProblem& problem, LQOCProblem::Solution& sol) {
  if (PrepareSolve(problem, sol) == Backend::kHpipm) {
    has_riccati_factor_ = false;
    return SolveHpipm(problem, sol);
  }
  return SolveRiccati(problem, sol);
}

bool LQOCSolver::SolveWithFixedFactorization(const LQOCProblem& problem,
                                             LQOCProblem::Solution& sol) {
  if (PrepareSolve(problem, sol) == Backend::kHpipm) {
    return SolveHpipm(problem, sol);
  }
  if (has_riccati_factor_ && factor_nx_ == problem.nx &&
      factor_nu_ == problem.nu && factor_horizon_ == problem.horizon &&
      factor_reg_ == opts_.regularization) {
    return SolveRiccatiRHS(problem, sol);
  }
  return SolveRiccati(problem, sol);
}

void LQOCSolver::RunRiccatiForwardPass(const LQOCProblem& p,
                                       LQOCProblem::Solution& sol) {
  const int N = p.horizon;
  sol.dx[0].setZero();
  sol.lam[0] = sv_[0];
  for (int k = 0; k < N; ++k) {
    sol.du[k] = sol.lv[k];
    sol.du[k].noalias() += sol.L[k] * sol.dx[k];

    sol.dx[k + 1] = p.b[k];
    sol.dx[k + 1].noalias() += p.A[k] * sol.dx[k];
    sol.dx[k + 1].noalias() += p.B[k] * sol.du[k];

    sol.lam[k + 1] = sv_[k + 1];
    sol.lam[k + 1].noalias() += S_[k + 1] * sol.dx[k + 1];
  }
  sol.cost = ComputeSolutionCost(p, sol, tmp_nx_, tmp_nu_);
}

bool LQOCSolver::SolveRiccati(const LQOCProblem& p,
                              LQOCProblem::Solution& sol) {
  const int nx = p.nx;
  const int nu = p.nu;
  const int N = p.horizon;
  EnsureRiccatiSize(nx, nu, N);
  has_riccati_factor_ = false;

  S_[N] = 0.5 * (p.Q[N] + p.Q[N].transpose());
  sv_[N] = p.q[N];

  const double reg = opts_.regularization;
  for (int k = N - 1; k >= 0; --k) {
    B_T_S_.noalias() = p.B[k].transpose() * S_[k + 1];
    A_T_S_.noalias() = p.A[k].transpose() * S_[k + 1];

    H_ = p.R[k];
    H_.noalias() += B_T_S_ * p.B[k];
    H_ = 0.5 * (H_ + H_.transpose());
    if (reg > 0.0) {
      H_.diagonal().array() += reg;
    }

    auto& llt = h_llt_k_[k];
    llt.compute(H_);
    if (llt.info() != Eigen::Success) {
      double local_reg = std::max(reg, opts_.lm_regularization_step);
      for (int attempt = 0; attempt < 8; ++attempt) {
        L_H_ = H_;
        L_H_.diagonal().array() += local_reg;
        llt.compute(L_H_);
        if (llt.info() == Eigen::Success) {
          H_ = L_H_;
          break;
        }
        local_reg *= 10.0;
      }
      if (llt.info() != Eigen::Success) {
        return false;
      }
    }

    G_k_[k] = p.P[k];
    G_k_[k].noalias() += B_T_S_ * p.A[k];

    sv_Sb_ = sv_[k + 1];
    sv_Sb_.noalias() += S_[k + 1] * p.b[k];

    gv_ = p.r[k];
    gv_.noalias() += p.B[k].transpose() * sv_Sb_;

    L_k_[k] = -G_k_[k];
    llt.solveInPlace(L_k_[k]);
    sol.L[k] = L_k_[k];

    sol.lv[k] = -gv_;
    llt.solveInPlace(sol.lv[k]);

    S_[k] = p.Q[k];
    S_[k].noalias() += A_T_S_ * p.A[k];
    P_T_L_.noalias() = G_k_[k].transpose() * sol.L[k];
    S_[k] += P_T_L_;
    S_[k] = 0.5 * (S_[k] + S_[k].transpose());

    sv_[k] = p.q[k];
    sv_[k].noalias() += p.A[k].transpose() * sv_Sb_;
    sv_[k].noalias() += G_k_[k].transpose() * sol.lv[k];
  }

  RunRiccatiForwardPass(p, sol);
  has_riccati_factor_ = true;
  factor_nx_ = nx;
  factor_nu_ = nu;
  factor_horizon_ = N;
  factor_reg_ = reg;
  return true;
}

bool LQOCSolver::SolveRiccatiRHS(const LQOCProblem& p,
                                 LQOCProblem::Solution& sol) {
  const int N = p.horizon;
  sv_[N] = p.q[N];
  for (int k = N - 1; k >= 0; --k) {
    sol.L[k] = L_k_[k];
    sv_Sb_ = sv_[k + 1];
    sv_Sb_.noalias() += S_[k + 1] * p.b[k];

    gv_ = p.r[k];
    gv_.noalias() += p.B[k].transpose() * sv_Sb_;

    sol.lv[k] = -gv_;
    h_llt_k_[k].solveInPlace(sol.lv[k]);

    sv_[k] = p.q[k];
    sv_[k].noalias() += p.A[k].transpose() * sv_Sb_;
    sv_[k].noalias() += G_k_[k].transpose() * sol.lv[k];
  }
  RunRiccatiForwardPass(p, sol);
  return true;
}

// TODO(markusgft): Add fast bounded QP paths (see TODO.md): HPIPM
// primal-dual warm-starting across iLQR/MPC iterations and a native
// projected-Newton / Box-DDP solver when only input box bounds are active.
bool LQOCSolver::SolveHpipm(const LQOCProblem& p, LQOCProblem::Solution& sol) {
#ifdef CT_USE_HPIPM
  const int nx = p.nx;
  const int nu = p.nu;
  const int N = p.horizon;
  const int ng = p.has_general_constraints ? p.ng : 0;

  auto& w = *hpipm_ws_;
  if (opts_.freeze_allocations &&
      (!w.allocated || w.nx != nx || w.nu != nu || w.N != N || w.ng != ng)) {
    throw std::runtime_error(
        "LQOCSolver HPIPM workspace resize blocked with "
        "freeze_allocations=true");
  }
  w.Resize(nx, nu, N, ng);
  w.RebindActiveConstraintsInPlace(p.has_u_bounds, p.has_x_bounds,
                                   ng > 0 && p.has_general_constraints);
  const double cap = opts_.inf_bound_threshold;

  for (int k = 0; k < N; ++k) {
    w.A_ptrs[k] = const_cast<double*>(p.A[k].data());
    w.B_ptrs[k] = const_cast<double*>(p.B[k].data());
    w.b_ptrs[k] = const_cast<double*>(p.b[k].data());

    w.Q_ptrs[k] = const_cast<double*>(p.Q[k].data());
    w.R_ptrs[k] = const_cast<double*>(p.R[k].data());
    w.S_ptrs[k] = const_cast<double*>(p.P[k].data());
    w.q_ptrs[k] = const_cast<double*>(p.q[k].data());
    w.r_ptrs[k] = const_cast<double*>(p.r[k].data());

    if (p.has_u_bounds) {
      w.idxbu_ptrs[k] = w.idxbu[k].data();
      FillBoundMasks(p.du_lb[k], p.du_ub[k], cap, w.lbu_buf[k], w.ubu_buf[k],
                     w.lbu_mask[k], w.ubu_mask[k]);
      w.lbu_ptrs[k] = w.lbu_buf[k].data();
      w.ubu_ptrs[k] = w.ubu_buf[k].data();
    }
  }

  w.Q_ptrs[N] = const_cast<double*>(p.Q[N].data());
  w.q_ptrs[N] = const_cast<double*>(p.q[N].data());
  w.R_ptrs[N] = nullptr;
  w.S_ptrs[N] = nullptr;
  w.r_ptrs[N] = nullptr;

  if (p.has_x_bounds) {
    w.idxbx_ptrs[0] = nullptr;
    w.lbx_ptrs[0] = nullptr;
    w.ubx_ptrs[0] = nullptr;
    for (int k = 1; k <= N; ++k) {
      w.idxbx_ptrs[k] = w.idxbx[k].data();
      FillBoundMasks(p.dx_lb[k], p.dx_ub[k], cap, w.lbx_buf[k], w.ubx_buf[k],
                     w.lbx_mask[k], w.ubx_mask[k]);
      w.lbx_ptrs[k] = w.lbx_buf[k].data();
      w.ubx_ptrs[k] = w.ubx_buf[k].data();
    }
  }

  if (ng > 0 && p.has_general_constraints) {
    for (int k = 0; k <= N; ++k) {
      w.C_ptrs[k] = const_cast<double*>(p.C[k].data());
      w.D_ptrs[k] = (k < N) ? const_cast<double*>(p.D[k].data()) : nullptr;
      FillBoundMasks(p.d_lb[k], p.d_ub[k], cap, w.lg_buf[k], w.ug_buf[k],
                     w.lg_mask[k], w.ug_mask[k]);
      w.lg_ptrs[k] = w.lg_buf[k].data();
      w.ug_ptrs[k] = w.ug_buf[k].data();
    }
  }

  // Per-stage QP setters remain API-compatible across HPIPM 0.1.3 and 0.1.4+.
  for (int k = 0; k < N; ++k) {
    if (w.nx_arr[k] > 0) {
      d_ocp_qp_set_A(k, w.A_ptrs[k], &w.qp);
    }
    d_ocp_qp_set_B(k, w.B_ptrs[k], &w.qp);
    d_ocp_qp_set_b(k, w.b_ptrs[k], &w.qp);
  }
  for (int k = 0; k <= N; ++k) {
    if (w.nu_arr[k] > 0) {
      d_ocp_qp_set_R(k, w.R_ptrs[k], &w.qp);
      d_ocp_qp_set_r(k, w.r_ptrs[k], &w.qp);
    }
    if (w.nx_arr[k] > 0) {
      d_ocp_qp_set_Q(k, w.Q_ptrs[k], &w.qp);
      d_ocp_qp_set_q(k, w.q_ptrs[k], &w.qp);
    }
    if (w.nu_arr[k] > 0 && w.nx_arr[k] > 0) {
      d_ocp_qp_set_S(k, w.S_ptrs[k], &w.qp);
    }
    if (w.nbu_arr[k] > 0) {
      d_ocp_qp_set_idxbu(k, w.idxbu_ptrs[k], &w.qp);
      d_ocp_qp_set_lbu(k, w.lbu_ptrs[k], &w.qp);
      d_ocp_qp_set_ubu(k, w.ubu_ptrs[k], &w.qp);
      d_ocp_qp_set_lbu_mask(k, w.lbu_mask[k].data(), &w.qp);
      d_ocp_qp_set_ubu_mask(k, w.ubu_mask[k].data(), &w.qp);
    }
    if (w.nbx_arr[k] > 0) {
      d_ocp_qp_set_idxbx(k, w.idxbx_ptrs[k], &w.qp);
      d_ocp_qp_set_lbx(k, w.lbx_ptrs[k], &w.qp);
      d_ocp_qp_set_ubx(k, w.ubx_ptrs[k], &w.qp);
      d_ocp_qp_set_lbx_mask(k, w.lbx_mask[k].data(), &w.qp);
      d_ocp_qp_set_ubx_mask(k, w.ubx_mask[k].data(), &w.qp);
    }
    if (ng > 0 && p.has_general_constraints && w.ng_arr[k] > 0) {
      if (w.nx_arr[k] > 0) {
        d_ocp_qp_set_C(k, w.C_ptrs[k], &w.qp);
      }
      if (w.nu_arr[k] > 0) {
        d_ocp_qp_set_D(k, w.D_ptrs[k], &w.qp);
      }
      d_ocp_qp_set_lg(k, w.lg_ptrs[k], &w.qp);
      d_ocp_qp_set_ug(k, w.ug_ptrs[k], &w.qp);
      d_ocp_qp_set_lg_mask(k, w.lg_mask[k].data(), &w.qp);
      d_ocp_qp_set_ug_mask(k, w.ug_mask[k].data(), &w.qp);
    } else if (w.ng_arr[k] > 0) {
      d_ocp_qp_set_lg_mask(k, w.lg_mask[k].data(), &w.qp);
      d_ocp_qp_set_ug_mask(k, w.ug_mask[k].data(), &w.qp);
    }
  }

  int iter_max = opts_.hpipm_max_iter;
  double tol = opts_.hpipm_tol;
  double reg_prim = opts_.regularization;
  int ric_alg = 0;
  d_ocp_qp_ipm_arg_set_iter_max(&iter_max, &w.arg);
  d_ocp_qp_ipm_arg_set_tol_stat(&tol, &w.arg);
  d_ocp_qp_ipm_arg_set_tol_eq(&tol, &w.arg);
  d_ocp_qp_ipm_arg_set_tol_ineq(&tol, &w.arg);
  d_ocp_qp_ipm_arg_set_tol_comp(&tol, &w.arg);
  d_ocp_qp_ipm_arg_set_reg_prim(&reg_prim, &w.arg);
  d_ocp_qp_ipm_arg_set_ric_alg(&ric_alg, &w.arg);

  d_ocp_qp_ipm_solve(&w.qp, &w.qp_sol, &w.arg, &w.ws);
  int status = 0;
  d_ocp_qp_ipm_get_status(&w.ws, &status);

  sol.dx[0].setZero();
  for (int k = 0; k < N; ++k) {
    d_ocp_qp_sol_get_u(k, &w.qp_sol, sol.du[k].data());
    d_ocp_qp_sol_get_x(k + 1, &w.qp_sol, sol.dx[k + 1].data());
    d_ocp_qp_sol_get_pi(k, &w.qp_sol, sol.lam[k + 1].data());
    d_ocp_qp_ipm_get_ric_k(&w.qp, &w.arg, &w.ws, k, sol.lv[k].data());
  }
  for (int k = 1; k < N; ++k) {
    d_ocp_qp_ipm_get_ric_K(&w.qp, &w.arg, &w.ws, k, sol.L[k].data());
  }

  if (N >= 1) {
    d_ocp_qp_ipm_get_ric_Lr(&w.qp, &w.arg, &w.ws, 0, w.ric_Lr0.data());
    w.ric_Lr0_inv = w.I_nu;
    w.ric_Lr0.triangularView<Eigen::Lower>().solveInPlace(w.ric_Lr0_inv);
    w.ric_Lr0_inv_T = w.ric_Lr0_inv.transpose();

    if (N > 1) {
      d_ocp_qp_ipm_get_ric_P(&w.qp, &w.arg, &w.ws, 1, w.ric_S1.data());
    } else {
      w.ric_S1 = p.Q[1];
    }
    B_T_S_.noalias() = p.B[0].transpose() * w.ric_S1;
    w.ric_G0 = p.P[0];
    w.ric_G0.noalias() += B_T_S_ * p.A[0];

    w.ric_tmp.noalias() = w.ric_Lr0_inv * w.ric_G0;
    sol.L[0].noalias() = -w.ric_Lr0_inv_T * w.ric_tmp;
  }

  sol.lam[0] = p.q[0];
  sol.cost = ComputeSolutionCost(p, sol, tmp_nx_, tmp_nu_);
  return status == 0;
#else
  (void)p;
  (void)sol;
  return false;
#endif
}

}  // namespace ct
