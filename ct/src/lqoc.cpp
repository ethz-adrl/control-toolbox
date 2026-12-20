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
  const auto horizon_sz = static_cast<std::size_t>(p.horizon);
  for (std::size_t k = 0; k < horizon_sz; ++k) {
    const Vector& dx = sol.dx[k];
    const Vector& du = sol.du[k];
    tmp_nx.noalias() = p.Q[k] * dx;
    cost += 0.5 * dx.dot(tmp_nx) + p.q[k].dot(dx);
    tmp_nu.noalias() = p.R[k] * du;
    cost += 0.5 * du.dot(tmp_nu) + p.r[k].dot(du);
    tmp_nu.noalias() = p.P[k] * dx;
    cost += du.dot(tmp_nu);
  }
  const Vector& dx_N = sol.dx[horizon_sz];
  tmp_nx.noalias() = p.Q[horizon_sz] * dx_N;
  cost += 0.5 * dx_N.dot(tmp_nx) + p.q[horizon_sz].dot(dx_N);
  return cost;
}

#ifdef CT_USE_HPIPM
void FillBoundMasks(const Vector& lb_in, const Vector& ub_in, double cap,
                    Vector& lb_out, Vector& ub_out, Vector& lb_mask,
                    Vector& ub_mask) {
  for (Eigen::Index i = 0; i < lb_out.size(); ++i) {
    const double lo = lb_in(i);
    const double hi = ub_in(i);
    if (std::isfinite(lo) && lo > -cap) {
      lb_out(i) = lo;
      lb_mask(i) = 1.0;
    } else {
      lb_out(i) = 0.0;
      lb_mask(i) = 0.0;
    }
    if (std::isfinite(hi) && hi < cap) {
      ub_out(i) = hi;
      ub_mask(i) = 1.0;
    } else {
      ub_out(i) = 0.0;
      ub_mask(i) = 0.0;
    }
  }
}

// Packs only box-constrained components with at least one finite bound into
// dense active arrays so unconstrained coordinates incur zero QP/slack
// overhead. Zero heap allocations.
int PackSparseBoxBounds(const ConstVectorRef& lb_in,
                        const ConstVectorRef& ub_in, double cap,
                        std::vector<int>& idx_out, Vector& lb_out,
                        Vector& ub_out, Vector& lb_mask, Vector& ub_mask,
                        bool* has_one_sided = nullptr) {
  const int n = static_cast<int>(lb_in.size());
  int nb = 0;
  for (int i = 0; i < n; ++i) {
    const double lo = lb_in(i);
    const double hi = ub_in(i);
    const bool has_lo = std::isfinite(lo) && lo > -cap;
    const bool has_hi = std::isfinite(hi) && hi < cap;
    if (!has_lo && !has_hi) {
      continue;
    }
    idx_out[static_cast<std::size_t>(nb)] = i;
    lb_out(nb) = has_lo ? lo : 0.0;
    lb_mask(nb) = has_lo ? 1.0 : 0.0;
    ub_out(nb) = has_hi ? hi : 0.0;
    ub_mask(nb) = has_hi ? 1.0 : 0.0;
    if (has_lo != has_hi && has_one_sided != nullptr) {
      *has_one_sided = true;
    }
    ++nb;
  }
  return nb;
}
#endif

}  // namespace

void LQOCProblem::Solution::Resize(int nx_in, int nu_in, int horizon_in) {
  detail::CheckPositive(nx_in, "nx");
  detail::CheckPositive(nu_in, "nu");
  detail::CheckPositive(horizon_in, "horizon");

  const auto n_steps = static_cast<std::size_t>(horizon_in);
  dx.assign(n_steps + 1, Vector::Zero(nx_in));
  du.assign(n_steps, Vector::Zero(nu_in));
  L.assign(n_steps, Matrix::Zero(nu_in, nx_in));
  lv.assign(n_steps, Vector::Zero(nu_in));
  lam.assign(n_steps + 1, Vector::Zero(nx_in));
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

  const auto n_steps = static_cast<std::size_t>(horizon);
  Q.assign(n_steps + 1, Matrix::Zero(nx, nx));
  R.assign(n_steps, Matrix::Zero(nu, nu));
  P.assign(n_steps, Matrix::Zero(nu, nx));
  q.assign(n_steps + 1, Vector::Zero(nx));
  r.assign(n_steps, Vector::Zero(nu));

  A.assign(n_steps, Matrix::Zero(nx, nx));
  B.assign(n_steps, Matrix::Zero(nx, nu));
  b.assign(n_steps, Vector::Zero(nx));

  du_lb.assign(n_steps, Vector::Constant(nu, -kInf));
  du_ub.assign(n_steps, Vector::Constant(nu, kInf));
  dx_lb.assign(n_steps + 1, Vector::Constant(nx, -kInf));
  dx_ub.assign(n_steps + 1, Vector::Constant(nx, kInf));

  C.assign(n_steps + 1, Matrix::Zero(ng, nx));
  D.assign(n_steps + 1, Matrix::Zero(ng, nu));
  d_lb.assign(n_steps + 1, Vector::Constant(ng, -kInf));
  d_ub.assign(n_steps + 1, Vector::Constant(ng, kInf));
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
  int active_ng = 0;
  bool allocated = false;
  bool has_warm_start = false;
  bool qp_structure_dirty = true;
  bool slack_cached_valid = false;
  double cached_slack_l1 = -1.0;
  double cached_slack_l2 = -1.0;
  bool arg_fixed_set = false;
  int cached_iter_max = -1;
  double cached_tol = -1.0;
  int cached_warm_start = -1;
  int cached_var_init_scheme = -1;
  double cached_mu0 = -1.0;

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
  std::vector<int> ns_arr;
  std::vector<int> nbx_req;
  std::vector<int> nbu_req;
  std::vector<int> ns_req;
  std::vector<std::vector<int>> idxbu;
  std::vector<std::vector<int>> idxbx;
  std::vector<std::vector<int>> prev_idxbu;
  std::vector<std::vector<int>> prev_idxbx;
  std::vector<std::vector<int>> idxs_rev;
  std::vector<Vector> Zl_buf;
  std::vector<Vector> Zu_buf;
  std::vector<Vector> zl_buf;
  std::vector<Vector> zu_buf;
  std::vector<Vector> lls_buf;
  std::vector<Vector> lus_buf;
  std::vector<Vector> lls_mask;
  std::vector<Vector> lus_mask;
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

  struct d_ocp_qp_dim dim = {};
  struct d_ocp_qp qp = {};
  struct d_ocp_qp_sol qp_sol = {};
  struct d_ocp_qp_ipm_arg arg = {};
  struct d_ocp_qp_ipm_ws ws = {};

  Matrix ric_S1;
  Matrix ric_Lr0;
  Matrix ric_Lr0_inv;
  Matrix ric_Lr0_inv_T;
  Matrix I_nu;
  Matrix ric_G0;
  Matrix ric_tmp;
  std::vector<Matrix> R_reg;
  Vector g0_du;
  Vector g0_sigma;
  Matrix C0_scaled;

  std::vector<Vector> shift_u;
  std::vector<Vector> shift_x;
  std::vector<Vector> shift_pi;
  std::vector<Vector> shift_lbu;
  std::vector<Vector> shift_ubu;
  std::vector<Vector> shift_lbx;
  std::vector<Vector> shift_ubx;
  std::vector<Vector> shift_lg;
  std::vector<Vector> shift_ug;
  Vector shift_zero_ng;
  std::vector<Vector> shift_sl;
  std::vector<Vector> shift_su;
  std::vector<Vector> shift_lam_ls;
  std::vector<Vector> shift_lam_us;

  void Resize(int nx_in, int nu_in, int horizon_in, int ng_in) {
    if (allocated && nx == nx_in && nu == nu_in && N == horizon_in &&
        ng >= ng_in) {
      return;
    }
    nx = nx_in;
    nu = nu_in;
    N = horizon_in;
    ng = ng_in;
    active_ng = ng_in;

    const auto n_steps = static_cast<std::size_t>(N);
    // Match HPIPM convention: nx[0] = 0 (since dx_0 = 0 is fixed), nu[N] = 0.
    nx_arr.assign(n_steps + 1, nx);
    nx_arr[0] = 0;
    nu_arr.assign(n_steps + 1, nu);
    nu_arr[n_steps] = 0;

    nbx_arr.assign(n_steps + 1, nx);
    nbx_arr[0] = 0;
    nbu_arr.assign(n_steps + 1, nu);
    nbu_arr[n_steps] = 0;
    ng_arr.assign(n_steps + 1, ng);
    ns_arr.assign(n_steps + 1, nx);
    ns_arr[0] = 0;
    nbx_req = nbx_arr;
    nbu_req = nbu_arr;
    ns_req = ns_arr;

    idxbu.assign(n_steps + 1, std::vector<int>(static_cast<std::size_t>(nu)));
    idxbx.assign(n_steps + 1, std::vector<int>(static_cast<std::size_t>(nx)));
    prev_idxbu.assign(n_steps + 1,
                      std::vector<int>(static_cast<std::size_t>(nu)));
    prev_idxbx.assign(n_steps + 1,
                      std::vector<int>(static_cast<std::size_t>(nx)));
    idxs_rev.assign(
        n_steps + 1,
        std::vector<int>(static_cast<std::size_t>(nu + nx + ng), -1));
    for (std::size_t k = 0; k <= n_steps; ++k) {
      for (int i = 0; i < nu; ++i) {
        idxbu[k][static_cast<std::size_t>(i)] = i;
        prev_idxbu[k][static_cast<std::size_t>(i)] = i;
      }
      for (int i = 0; i < nx; ++i) {
        idxbx[k][static_cast<std::size_t>(i)] = i;
        prev_idxbx[k][static_cast<std::size_t>(i)] = i;
      }
    }

    Zl_buf.assign(n_steps + 1, Vector::Constant(nx, 1e3));
    Zu_buf.assign(n_steps + 1, Vector::Constant(nx, 1e3));
    zl_buf.assign(n_steps + 1, Vector::Constant(nx, 1e4));
    zu_buf.assign(n_steps + 1, Vector::Constant(nx, 1e4));
    lls_buf.assign(n_steps + 1, Vector::Zero(nx));
    lus_buf.assign(n_steps + 1, Vector::Zero(nx));
    lls_mask.assign(n_steps + 1, Vector::Ones(nx));
    lus_mask.assign(n_steps + 1, Vector::Ones(nx));

    lbu_buf.assign(n_steps + 1, Vector::Constant(nu, -1e9));
    ubu_buf.assign(n_steps + 1, Vector::Constant(nu, 1e9));
    lbu_mask.assign(n_steps + 1, Vector::Zero(nu));
    ubu_mask.assign(n_steps + 1, Vector::Zero(nu));
    lbx_buf.assign(n_steps + 1, Vector::Constant(nx, -1e9));
    ubx_buf.assign(n_steps + 1, Vector::Constant(nx, 1e9));
    lbx_mask.assign(n_steps + 1, Vector::Zero(nx));
    ubx_mask.assign(n_steps + 1, Vector::Zero(nx));
    lg_buf.assign(n_steps + 1, Vector::Constant(ng, -1e9));
    ug_buf.assign(n_steps + 1, Vector::Constant(ng, 1e9));
    lg_mask.assign(n_steps + 1, Vector::Zero(ng));
    ug_mask.assign(n_steps + 1, Vector::Zero(ng));

    idxbu_ptrs.resize(n_steps + 1, nullptr);
    idxbx_ptrs.resize(n_steps + 1, nullptr);
    A_ptrs.resize(n_steps, nullptr);
    B_ptrs.resize(n_steps, nullptr);
    b_ptrs.resize(n_steps, nullptr);
    Q_ptrs.resize(n_steps + 1, nullptr);
    R_ptrs.resize(n_steps + 1, nullptr);
    S_ptrs.resize(n_steps + 1, nullptr);
    q_ptrs.resize(n_steps + 1, nullptr);
    r_ptrs.resize(n_steps + 1, nullptr);
    lbu_ptrs.resize(n_steps + 1, nullptr);
    ubu_ptrs.resize(n_steps + 1, nullptr);
    lbx_ptrs.resize(n_steps + 1, nullptr);
    ubx_ptrs.resize(n_steps + 1, nullptr);
    C_ptrs.resize(n_steps + 1, nullptr);
    D_ptrs.resize(n_steps + 1, nullptr);
    lg_ptrs.resize(n_steps + 1, nullptr);
    ug_ptrs.resize(n_steps + 1, nullptr);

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
      const auto uk = static_cast<std::size_t>(k);
      d_ocp_qp_dim_set_nx(k, nx_arr[uk], &dim);
      d_ocp_qp_dim_set_nu(k, nu_arr[uk], &dim);
      d_ocp_qp_dim_set_nbx(k, nbx_arr[uk], &dim);
      d_ocp_qp_dim_set_nbu(k, nbu_arr[uk], &dim);
      d_ocp_qp_dim_set_ng(k, ng_arr[uk], &dim);
      d_ocp_qp_dim_set_ns(k, ns_arr[uk], &dim);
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

    ric_S1.resize(nx, nx);
    ric_Lr0.resize(nu, nu);
    ric_Lr0_inv.resize(nu, nu);
    ric_Lr0_inv_T.resize(nu, nu);
    I_nu = Matrix::Identity(nu, nu);
    ric_G0.resize(nu, nx);
    ric_tmp.resize(nu, nx);
    R_reg.assign(n_steps, Matrix::Zero(nu, nu));
    g0_du.resize(ng);
    g0_sigma.resize(ng);
    C0_scaled.resize(ng, nx);

    shift_u.assign(n_steps, Vector::Zero(nu));
    shift_x.assign(n_steps + 1, Vector::Zero(nx));
    shift_pi.assign(n_steps, Vector::Zero(nx));
    shift_lbu.assign(n_steps, Vector::Zero(nu));
    shift_ubu.assign(n_steps, Vector::Zero(nu));
    shift_lbx.assign(n_steps + 1, Vector::Zero(nx));
    shift_ubx.assign(n_steps + 1, Vector::Zero(nx));
    shift_lg.assign(n_steps + 1, Vector::Zero(ng));
    shift_ug.assign(n_steps + 1, Vector::Zero(ng));
    shift_zero_ng = Vector::Zero(ng);
    shift_sl.assign(n_steps + 1, Vector::Zero(nx));
    shift_su.assign(n_steps + 1, Vector::Zero(nx));
    shift_lam_ls.assign(n_steps + 1, Vector::Zero(nx));
    shift_lam_us.assign(n_steps + 1, Vector::Zero(nx));
    has_warm_start = false;
    qp_structure_dirty = true;
    slack_cached_valid = false;
    cached_slack_l1 = -1.0;
    cached_slack_l2 = -1.0;
    arg_fixed_set = false;
    cached_iter_max = -1;
    cached_tol = -1.0;
    cached_warm_start = -1;
    cached_var_init_scheme = -1;
    cached_mu0 = -1.0;
    allocated = true;
  }

  // Rebinds HPIPM per-stage constraint counts (nbu, nbx, ng, ns) inside already
  // pre-allocated aligned buffers so unconstrained or inactive bound dimensions
  // cost zero in IPM with zero heap allocations. Returns true if dimensions or
  // bound indices changed and HPIPM structural pointers must be refreshed.
  bool RebindActiveConstraintsInPlace(int use_g_ng) {
    bool dim_changed = (active_ng != use_g_ng);
    bool idx_changed = false;
    for (int k = 0; k <= N; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      if (nbu_arr[uk] != nbu_req[uk] || nbx_arr[uk] != nbx_req[uk] ||
          ns_arr[uk] != ns_req[uk]) {
        dim_changed = true;
        break;
      }
      for (int j = 0; j < nbu_req[uk]; ++j) {
        const auto uj = static_cast<std::size_t>(j);
        if (prev_idxbu[uk][uj] != idxbu[uk][uj]) {
          idx_changed = true;
          prev_idxbu[uk][uj] = idxbu[uk][uj];
        }
      }
      for (int j = 0; j < nbx_req[uk]; ++j) {
        const auto uj = static_cast<std::size_t>(j);
        if (prev_idxbx[uk][uj] != idxbx[uk][uj]) {
          idx_changed = true;
          prev_idxbx[uk][uj] = idxbx[uk][uj];
        }
      }
    }
    if (idx_changed) {
      has_warm_start = false;
      qp_structure_dirty = true;
      slack_cached_valid = false;
    }
    if (!dim_changed) {
      return idx_changed;
    }
    active_ng = use_g_ng;

    for (int k = 0; k <= N; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      nbu_arr[uk] = (k < N) ? nbu_req[uk] : 0;
      nbx_arr[uk] = (k > 0) ? nbx_req[uk] : 0;
      ng_arr[uk] = use_g_ng;
      ns_arr[uk] = (k > 0) ? ns_req[uk] : 0;
      for (int j = 0; j < nbu_arr[uk]; ++j) {
        prev_idxbu[uk][static_cast<std::size_t>(j)] =
            idxbu[uk][static_cast<std::size_t>(j)];
      }
      for (int j = 0; j < nbx_arr[uk]; ++j) {
        prev_idxbx[uk][static_cast<std::size_t>(j)] =
            idxbx[uk][static_cast<std::size_t>(j)];
      }
    }

    d_ocp_qp_dim_create(N, &dim, dim_ptr);
    for (int k = 0; k <= N; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      d_ocp_qp_dim_set_nx(k, nx_arr[uk], &dim);
      d_ocp_qp_dim_set_nu(k, nu_arr[uk], &dim);
      d_ocp_qp_dim_set_nbx(k, nbx_arr[uk], &dim);
      d_ocp_qp_dim_set_nbu(k, nbu_arr[uk], &dim);
      d_ocp_qp_dim_set_ng(k, ng_arr[uk], &dim);
      d_ocp_qp_dim_set_ns(k, ns_arr[uk], &dim);
    }

    d_ocp_qp_create(&dim, &qp, qp_ptr);
    d_ocp_qp_sol_create(&dim, &qp_sol, sol_ptr);
    d_ocp_qp_ipm_arg_create(&dim, &arg, arg_ptr);
    d_ocp_qp_ipm_arg_set_default(SPEED, &arg);
    d_ocp_qp_ipm_ws_create(&dim, &arg, &ws, ws_ptr);
    has_warm_start = false;
    qp_structure_dirty = true;
    slack_cached_valid = false;
    arg_fixed_set = false;
    cached_iter_max = -1;
    cached_tol = -1.0;
    cached_warm_start = -1;
    cached_var_init_scheme = -1;
    cached_mu0 = -1.0;
    return true;
  }
#else
  void Resize(int, int, int, int) {}
#endif
};

LQOCSolver::LQOCSolver() : hpipm_ws_(std::make_unique<HpipmWorkspace>()) {}
LQOCSolver::~LQOCSolver() = default;
LQOCSolver::LQOCSolver(LQOCSolver&&) noexcept = default;
LQOCSolver& LQOCSolver::operator=(LQOCSolver&&) noexcept = default;

void LQOCSolver::SetOptions(const Options& opts) {
  if (!(opts.x_slack_l1 >= 0.0) || !std::isfinite(opts.x_slack_l1) ||
      !(opts.x_slack_l2 >= 0.0) || !std::isfinite(opts.x_slack_l2) ||
      opts.max_iterations <= 0 || !(opts.tolerance > 0.0) ||
      !std::isfinite(opts.tolerance)) {
    throw std::invalid_argument("Invalid LQOCSolver options");
  }
  opts_ = opts;
}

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

  const auto n_steps = static_cast<std::size_t>(horizon);
  S_.assign(n_steps + 1, Matrix::Zero(nx, nx));
  sv_.assign(n_steps + 1, Vector::Zero(nx));
  G_k_.assign(n_steps, Matrix::Zero(nu, nx));
  L_k_.assign(n_steps, Matrix::Zero(nu, nx));
  h_llt_k_.clear();
  h_llt_k_.reserve(n_steps);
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

  box_act_.assign(n_steps,
                  std::vector<std::int8_t>(static_cast<std::size_t>(nu), 0));
  box_lb_.assign(n_steps, Vector::Zero(nu));
  box_ub_.assign(n_steps, Vector::Zero(nu));
  box_local_reg_.assign(n_steps, Vector::Zero(nu));
  box_delta_lb_.assign(n_steps, Vector::Zero(nu));
  box_delta_ub_.assign(n_steps, Vector::Zero(nu));
  box_delta_x_.resize(nx);
  box_du_cur_.assign(n_steps, Vector::Zero(nu));
  box_dx_cur_.assign(n_steps + 1, Vector::Zero(nx));
  box_du_trial_.assign(n_steps, Vector::Zero(nu));
  box_dx_trial_.assign(n_steps + 1, Vector::Zero(nx));
  box_lam_.assign(n_steps + 1, Vector::Zero(nx));
  box_gu_.assign(n_steps, Vector::Zero(nu));
  box_L_cand_.assign(n_steps, Matrix::Zero(nu, nx));
  box_lv_cand_.assign(n_steps, Vector::Zero(nu));
  box_hash_hist_.resize(32, 0);
  box_H_masked_.resize(nu, nu);
  box_u_fix_.resize(nu);
  box_Hu_.resize(nu);
  box_rhs_u_.resize(nu);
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
  const auto n_states = static_cast<std::size_t>(problem.horizon) + 1;
  const auto n_inputs = static_cast<std::size_t>(problem.horizon);
  bool sol_shape_ok = sol.dx.size() == n_states && sol.du.size() == n_inputs &&
                      sol.L.size() == n_inputs && sol.lv.size() == n_inputs &&
                      sol.lam.size() == n_states;
  if (sol_shape_ok) {
    for (int k = 0; k <= problem.horizon; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      if (sol.dx[uk].size() != problem.nx || sol.lam[uk].size() != problem.nx) {
        sol_shape_ok = false;
        break;
      }
    }
  }
  if (sol_shape_ok) {
    for (int k = 0; k < problem.horizon; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      if (sol.du[uk].size() != problem.nu || sol.lv[uk].size() != problem.nu ||
          sol.L[uk].rows() != problem.nu || sol.L[uk].cols() != problem.nx) {
        sol_shape_ok = false;
        break;
      }
    }
  }
  if (!sol_shape_ok) {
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
    if (!HasActiveConstraints(problem)) {
      backend = Backend::kRiccati;
    } else if (!HasHpipmSupport() && problem.has_u_bounds &&
               !problem.has_x_bounds && !problem.has_general_constraints) {
      backend = Backend::kBoxRiccati;
    } else {
      backend = Backend::kHpipm;
    }
  }
  if (backend == Backend::kBoxRiccati &&
      (problem.has_x_bounds || problem.has_general_constraints)) {
    throw std::invalid_argument(
        "LQOCSolver::Backend::kBoxRiccati does not support state bounds or "
        "general constraints");
  }
  if (backend == Backend::kHpipm && !HasHpipmSupport()) {
    throw std::runtime_error(
        "LQOCSolver::Backend::kHpipm requested, but built without HPIPM");
  }
  return backend;
}

void LQOCSolver::ResetWarmStart() {
#ifdef CT_USE_HPIPM
  if (hpipm_ws_) {
    hpipm_ws_->has_warm_start = false;
  }
#endif
}

void LQOCSolver::ShiftWarmStart(int shift_steps) {
#ifdef CT_USE_HPIPM
  if (!hpipm_ws_ || !hpipm_ws_->allocated || !hpipm_ws_->has_warm_start ||
      shift_steps <= 0) {
    return;
  }
  auto& w = *hpipm_ws_;
  const int N = w.N;
  if (shift_steps >= N) {
    w.has_warm_start = false;
    return;
  }
  const auto n_steps = static_cast<std::size_t>(N);
  const int s = shift_steps;
  for (int k = 0; k < N; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    d_ocp_qp_sol_get_u(k, &w.qp_sol, w.shift_u[uk].data());
    d_ocp_qp_sol_get_pi(k, &w.qp_sol, w.shift_pi[uk].data());
    if (w.nbu_arr[uk] > 0) {
      d_ocp_qp_sol_get_lam_lbu(k, &w.qp_sol, w.shift_lbu[uk].data());
      d_ocp_qp_sol_get_lam_ubu(k, &w.qp_sol, w.shift_ubu[uk].data());
    }
  }
  for (int k = 1; k <= N; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    d_ocp_qp_sol_get_x(k, &w.qp_sol, w.shift_x[uk].data());
    if (w.nbx_arr[uk] > 0) {
      d_ocp_qp_sol_get_lam_lbx(k, &w.qp_sol, w.shift_lbx[uk].data());
      d_ocp_qp_sol_get_lam_ubx(k, &w.qp_sol, w.shift_ubx[uk].data());
    }
    if (w.ns_arr[uk] > 0) {
      d_ocp_qp_sol_get_sl(k, &w.qp_sol, w.shift_sl[uk].data());
      d_ocp_qp_sol_get_su(k, &w.qp_sol, w.shift_su[uk].data());
      d_ocp_qp_sol_get_lam_ls(k, &w.qp_sol, w.shift_lam_ls[uk].data());
      d_ocp_qp_sol_get_lam_us(k, &w.qp_sol, w.shift_lam_us[uk].data());
    }
  }
  if (w.ng > 0 && w.active_ng > 0) {
    for (int k = 0; k <= N; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      d_ocp_qp_sol_get_lam_lg(k, &w.qp_sol, w.shift_lg[uk].data());
      d_ocp_qp_sol_get_lam_ug(k, &w.qp_sol, w.shift_ug[uk].data());
    }
  }

  tmp_nu_.setZero();
  tmp_nx_.setZero();
  for (int k = 0; k < N; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    const auto src_k = static_cast<std::size_t>(std::min(k + s, N - 1));
    if (k + s < N) {
      d_ocp_qp_sol_set_u(k, w.shift_u[src_k].data(), &w.qp_sol);
    } else {
      d_ocp_qp_sol_set_u(k, tmp_nu_.data(), &w.qp_sol);
    }
    d_ocp_qp_sol_set_pi(k, w.shift_pi[src_k].data(), &w.qp_sol);
    if (w.nbu_arr[uk] > 0) {
      if (w.nbu_arr[src_k] == w.nbu_arr[uk]) {
        d_ocp_qp_sol_set_lam_lbu(k, w.shift_lbu[src_k].data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_ubu(k, w.shift_ubu[src_k].data(), &w.qp_sol);
      } else {
        d_ocp_qp_sol_set_lam_lbu(k, tmp_nu_.data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_ubu(k, tmp_nu_.data(), &w.qp_sol);
      }
    }
  }
  for (int k = 1; k <= N; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    const auto src_k = static_cast<std::size_t>(std::min(k + s, N));
    if (k + s <= N) {
      d_ocp_qp_sol_set_x(k, w.shift_x[src_k].data(), &w.qp_sol);
    } else {
      d_ocp_qp_sol_set_x(k, tmp_nx_.data(), &w.qp_sol);
    }
    if (w.nbx_arr[uk] > 0) {
      if (w.nbx_arr[src_k] == w.nbx_arr[uk]) {
        d_ocp_qp_sol_set_lam_lbx(k, w.shift_lbx[src_k].data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_ubx(k, w.shift_ubx[src_k].data(), &w.qp_sol);
      } else {
        d_ocp_qp_sol_set_lam_lbx(k, tmp_nx_.data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_ubx(k, tmp_nx_.data(), &w.qp_sol);
      }
    }
    if (w.ns_arr[uk] > 0) {
      if (w.ns_arr[src_k] == w.ns_arr[uk]) {
        d_ocp_qp_sol_set_sl(k, w.shift_sl[src_k].data(), &w.qp_sol);
        d_ocp_qp_sol_set_su(k, w.shift_su[src_k].data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_ls(k, w.shift_lam_ls[src_k].data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_us(k, w.shift_lam_us[src_k].data(), &w.qp_sol);
      } else {
        d_ocp_qp_sol_set_sl(k, tmp_nx_.data(), &w.qp_sol);
        d_ocp_qp_sol_set_su(k, tmp_nx_.data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_ls(k, tmp_nx_.data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_us(k, tmp_nx_.data(), &w.qp_sol);
      }
    }
  }
  if (w.ng > 0 && w.active_ng > 0) {
    for (int k = 0; k < N; ++k) {
      const auto src_k = static_cast<std::size_t>(std::min(k + s, N - 1));
      if (k + s < N) {
        d_ocp_qp_sol_set_lam_lg(k, w.shift_lg[src_k].data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_ug(k, w.shift_ug[src_k].data(), &w.qp_sol);
      } else {
        d_ocp_qp_sol_set_lam_lg(k, w.shift_zero_ng.data(), &w.qp_sol);
        d_ocp_qp_sol_set_lam_ug(k, w.shift_zero_ng.data(), &w.qp_sol);
      }
    }
    d_ocp_qp_sol_set_lam_lg(N, w.shift_lg[n_steps].data(), &w.qp_sol);
    d_ocp_qp_sol_set_lam_ug(N, w.shift_ug[n_steps].data(), &w.qp_sol);
  }
#else
  (void)shift_steps;
#endif
}

bool LQOCSolver::Solve(const LQOCProblem& problem, LQOCProblem::Solution& sol) {
  return SolveDispatch(problem, sol, /*allow_factor_reuse=*/false);
}

bool LQOCSolver::SolveWithFixedFactorization(const LQOCProblem& problem,
                                             LQOCProblem::Solution& sol) {
  return SolveDispatch(problem, sol, /*allow_factor_reuse=*/true);
}

bool LQOCSolver::SolveDispatch(const LQOCProblem& problem,
                               LQOCProblem::Solution& sol,
                               bool allow_factor_reuse) {
  const Backend backend = PrepareSolve(problem, sol);
  if (backend == Backend::kHpipm) {
    if (!allow_factor_reuse) {
      has_riccati_factor_ = false;
    }
    return SolveHpipm(problem, sol);
  }
  if (backend == Backend::kBoxRiccati && problem.has_u_bounds) {
    if (!allow_factor_reuse) {
      has_riccati_factor_ = false;
    }
    if (SolveBoxRiccati(problem, sol)) {
      return true;
    }
    if (opts_.backend == Backend::kAuto && HasHpipmSupport()) {
      return SolveHpipm(problem, sol);
    }
    return false;
  }
  if (allow_factor_reuse && has_riccati_factor_ && factor_nx_ == problem.nx &&
      factor_nu_ == problem.nu && factor_horizon_ == problem.horizon &&
      factor_reg_ == opts_.regularization) {
    return SolveRiccatiRHS(problem, sol);
  }
  return SolveRiccati(problem, sol);
}

// Closed-loop Riccati forward sweep from dx_0 = 0:
//   du_k     = lv_k + L_k * dx_k
//   dx_{k+1} = b_k + A_k * dx_k + B_k * du_k
//   lam_k    = sv_k + S_k * dx_k   (Lagrange multipliers of dynamics)
void LQOCSolver::RunRiccatiForwardPass(const LQOCProblem& p,
                                       LQOCProblem::Solution& sol) {
  const auto n_steps = static_cast<std::size_t>(p.horizon);
  sol.dx[0].setZero();
  sol.lam[0] = sv_[0];
  for (std::size_t k = 0; k < n_steps; ++k) {
    sol.du[k] = sol.lv[k];
    sol.du[k].noalias() += sol.L[k] * sol.dx[k];

    sol.dx[k + 1] = p.b[k];
    sol.dx[k + 1].noalias() += p.A[k] * sol.dx[k];
    sol.dx[k + 1].noalias() += p.B[k] * sol.du[k];

    sol.lam[k + 1] = sv_[k + 1];
    sol.lam[k + 1].noalias() += S_[k + 1] * sol.dx[k + 1];
  }
  sol.cost = opts_.compute_solution_cost
                 ? ComputeSolutionCost(p, sol, tmp_nx_, tmp_nu_)
                 : 0.0;
}

// Unconstrained LQR / finite-horizon Riccati backward sweep followed by
// forward rollout. Recursively eliminates du_k by factoring
//   H_k = R_k + B_k^T S_{k+1} B_k + reg * I,
//   G_k = P_k + B_k^T S_{k+1} A_k,
//   gv_k = r_k + B_k^T (sv_{k+1} + S_{k+1} b_k),
// giving L_k = -H_k^{-1} G_k, lv_k = -H_k^{-1} gv_k, and quadratic value update
// S_k, sv_k. Caches LLT factorizations and gains for SolveRiccatiRHS().
bool LQOCSolver::SolveRiccati(const LQOCProblem& p,
                              LQOCProblem::Solution& sol) {
  const int nx = p.nx;
  const int nu = p.nu;
  const int N = p.horizon;
  EnsureRiccatiSize(nx, nu, N);
  has_riccati_factor_ = false;

  const auto n_steps = static_cast<std::size_t>(N);
  S_[n_steps] = p.Q[n_steps];
  detail::SymmetrizeInPlace(S_[n_steps]);
  sv_[n_steps] = p.q[n_steps];

  const double reg = opts_.regularization;
  for (int k = N - 1; k >= 0; --k) {
    const auto uk = static_cast<std::size_t>(k);
    B_T_S_.noalias() = p.B[uk].transpose() * S_[uk + 1];
    A_T_S_.noalias() = p.A[uk].transpose() * S_[uk + 1];

    H_ = p.R[uk];
    H_.noalias() += B_T_S_ * p.B[uk];
    detail::SymmetrizeInPlace(H_);
    if (reg > 0.0) {
      H_.diagonal().array() += reg;
    }

    auto& llt = h_llt_k_[uk];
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

    G_k_[uk] = p.P[uk];
    G_k_[uk].noalias() += B_T_S_ * p.A[uk];

    sv_Sb_ = sv_[uk + 1];
    sv_Sb_.noalias() += S_[uk + 1] * p.b[uk];

    gv_ = p.r[uk];
    gv_.noalias() += p.B[uk].transpose() * sv_Sb_;

    L_k_[uk] = -G_k_[uk];
    llt.solveInPlace(L_k_[uk]);
    sol.L[uk] = L_k_[uk];

    sol.lv[uk] = -gv_;
    llt.solveInPlace(sol.lv[uk]);

    S_[uk] = p.Q[uk];
    S_[uk].noalias() += A_T_S_ * p.A[uk];
    P_T_L_.noalias() = G_k_[uk].transpose() * sol.L[uk];
    S_[uk] += P_T_L_;
    detail::SymmetrizeInPlace(S_[uk]);

    sv_[uk] = p.q[uk];
    sv_[uk].noalias() += p.A[uk].transpose() * sv_Sb_;
    sv_[uk].noalias() += G_k_[uk].transpose() * sol.lv[uk];
  }

  RunRiccatiForwardPass(p, sol);
  has_riccati_factor_ = true;
  factor_nx_ = nx;
  factor_nu_ = nu;
  factor_horizon_ = N;
  factor_reg_ = reg;
  return true;
}

// Fast O(N) RHS-only Riccati back-substitution reusing cached Cholesky
// factors h_llt_k_ and gains L_k_ when only linear terms (b_k, q_k, r_k) change
// (e.g., GNMS Second-Order Correction steps).
bool LQOCSolver::SolveRiccatiRHS(const LQOCProblem& p,
                                 LQOCProblem::Solution& sol) {
  const int N = p.horizon;
  const auto n_steps = static_cast<std::size_t>(N);
  sv_[n_steps] = p.q[n_steps];
  for (int k = N - 1; k >= 0; --k) {
    const auto uk = static_cast<std::size_t>(k);
    sol.L[uk] = L_k_[uk];
    sv_Sb_ = sv_[uk + 1];
    sv_Sb_.noalias() += S_[uk + 1] * p.b[uk];

    gv_ = p.r[uk];
    gv_.noalias() += p.B[uk].transpose() * sv_Sb_;

    sol.lv[uk] = -gv_;
    h_llt_k_[uk].solveInPlace(sol.lv[uk]);

    sv_[uk] = p.q[uk];
    sv_[uk].noalias() += p.A[uk].transpose() * sv_Sb_;
    sv_[uk].noalias() += G_k_[uk].transpose() * sol.lv[uk];
  }
  RunRiccatiForwardPass(p, sol);
  return true;
}

// Factors only the free-control principal submatrix of H_ (indices where
// box_act_[k][i] == 0). Clamped indices are masked with zeros off-diagonal
// and 1.0 on the diagonal so fixed-size Cholesky solves leave clamped
// rows cleanly decoupled.
bool LQOCSolver::FactorBoxFreeSubspace(int k, double base_reg) {
  const int nu = nu_;
  const auto uk = static_cast<std::size_t>(k);
  auto& llt = h_llt_k_[uk];
  box_local_reg_[uk].setZero();
  bool any_clamped = false;
  for (int i = 0; i < nu; ++i) {
    if (box_act_[uk][static_cast<std::size_t>(i)] != 0) {
      any_clamped = true;
      break;
    }
  }
  if (!any_clamped) {
    llt.compute(H_);
    if (llt.info() == Eigen::Success) {
      return true;
    }
    double local_reg = std::max(base_reg, opts_.lm_regularization_step);
    for (int attempt = 0; attempt < 8; ++attempt) {
      L_H_ = H_;
      L_H_.diagonal().array() += local_reg;
      llt.compute(L_H_);
      if (llt.info() == Eigen::Success) {
        H_ = L_H_;
        box_local_reg_[uk].setConstant(local_reg);
        return true;
      }
      local_reg *= 10.0;
    }
    return false;
  }

  auto build_masked = [&](double extra_reg) {
    box_H_masked_.setZero();
    for (int j = 0; j < nu; ++j) {
      if (box_act_[uk][static_cast<std::size_t>(j)] == 0) {
        for (int i = 0; i < nu; ++i) {
          if (box_act_[uk][static_cast<std::size_t>(i)] == 0) {
            box_H_masked_(i, j) = H_(i, j);
          }
        }
        box_H_masked_(j, j) += extra_reg;
      } else {
        box_H_masked_(j, j) = 1.0;
      }
    }
  };

  build_masked(0.0);
  llt.compute(box_H_masked_);
  if (llt.info() == Eigen::Success) {
    return true;
  }
  double local_reg = std::max(base_reg, opts_.lm_regularization_step);
  for (int attempt = 0; attempt < 8; ++attempt) {
    build_masked(local_reg);
    llt.compute(box_H_masked_);
    if (llt.info() == Eigen::Success) {
      for (int j = 0; j < nu; ++j) {
        if (box_act_[uk][static_cast<std::size_t>(j)] == 0) {
          H_(j, j) += local_reg;
          box_local_reg_[uk](j) = local_reg;
        }
      }
      return true;
    }
    local_reg *= 10.0;
  }
  return false;
}

// Custom active-set solver for input-box-constrained LQOC problems
// (du_lb[k] <= du_k <= du_ub[k], no state/path constraints):
//   Phase 1: Primal-Dual Active Set (Semi-Smooth Newton) alternating Riccati
//            sweeps on the free subspace with KKT sign flips and anti-cycling.
//   Phase 2: Monotonic feasible active-set polish if PDAS detects an active-set
//   cycle.
bool LQOCSolver::SolveBoxRiccati(const LQOCProblem& p,
                                 LQOCProblem::Solution& sol) {
  const int nx = p.nx;
  const int nu = p.nu;
  const int N = p.horizon;
  EnsureRiccatiSize(nx, nu, N);
  has_riccati_factor_ = false;

  const auto n_steps = static_cast<std::size_t>(N);
  const double cap = opts_.inf_bound_threshold;
  const double inf = std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k < n_steps; ++k) {
    for (int i = 0; i < nu; ++i) {
      const auto ui = static_cast<std::size_t>(i);
      const double lo = p.du_lb[k](i);
      const double hi = p.du_ub[k](i);
      box_lb_[k](i) = (std::isfinite(lo) && lo > -cap) ? lo : -inf;
      box_ub_[k](i) = (std::isfinite(hi) && hi < cap) ? hi : inf;
      if (box_lb_[k](i) > box_ub_[k](i)) {
        return false;
      }
      box_act_[k][ui] = (box_lb_[k](i) >= box_ub_[k](i) - 1e-14)
                            ? static_cast<std::int8_t>(-1)
                            : static_cast<std::int8_t>(0);
    }
  }

  const double reg = opts_.regularization;
  const double kkt_tol = std::clamp(opts_.tolerance, 1e-10, 1e-5);

  auto equality_riccati_pass =
      [&](const std::vector<Vector>* fixed_u_src) -> bool {
    S_[n_steps] = p.Q[n_steps];
    detail::SymmetrizeInPlace(S_[n_steps]);
    sv_[n_steps] = p.q[n_steps];
    for (int k = N - 1; k >= 0; --k) {
      const auto uk = static_cast<std::size_t>(k);
      B_T_S_.noalias() = p.B[uk].transpose() * S_[uk + 1];
      A_T_S_.noalias() = p.A[uk].transpose() * S_[uk + 1];

      H_ = p.R[uk];
      H_.noalias() += B_T_S_ * p.B[uk];
      detail::SymmetrizeInPlace(H_);
      if (reg > 0.0) {
        H_.diagonal().array() += reg;
      }

      G_k_[uk] = p.P[uk];
      G_k_[uk].noalias() += B_T_S_ * p.A[uk];

      sv_Sb_ = sv_[uk + 1];
      sv_Sb_.noalias() += S_[uk + 1] * p.b[uk];

      gv_ = p.r[uk];
      gv_.noalias() += p.B[uk].transpose() * sv_Sb_;

      if (!FactorBoxFreeSubspace(k, reg)) {
        return false;
      }

      bool any_clamped = false;
      for (int i = 0; i < nu; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        if (box_act_[uk][ui] != 0) {
          any_clamped = true;
          if (fixed_u_src != nullptr) {
            box_u_fix_(i) = (*fixed_u_src)[uk](i);
          } else {
            box_u_fix_(i) =
                (box_act_[uk][ui] < 0) ? box_lb_[uk](i) : box_ub_[uk](i);
          }
        } else {
          box_u_fix_(i) = 0.0;
        }
      }

      if (!any_clamped) {
        L_k_[uk] = -G_k_[uk];
        h_llt_k_[uk].solveInPlace(L_k_[uk]);
        sol.L[uk] = L_k_[uk];

        sol.lv[uk] = -gv_;
        h_llt_k_[uk].solveInPlace(sol.lv[uk]);
      } else {
        box_Hu_.noalias() = H_ * box_u_fix_;
        for (int i = 0; i < nu; ++i) {
          box_rhs_u_(i) = (box_act_[uk][static_cast<std::size_t>(i)] == 0)
                              ? -(gv_(i) + box_Hu_(i))
                              : 0.0;
        }
        h_llt_k_[uk].solveInPlace(box_rhs_u_);
        for (int i = 0; i < nu; ++i) {
          if (box_act_[uk][static_cast<std::size_t>(i)] != 0) {
            box_rhs_u_(i) = box_u_fix_(i);
          }
        }
        sol.lv[uk] = box_rhs_u_;

        for (int i = 0; i < nu; ++i) {
          if (box_act_[uk][static_cast<std::size_t>(i)] == 0) {
            L_k_[uk].row(i) = -G_k_[uk].row(i);
          } else {
            L_k_[uk].row(i).setZero();
          }
        }
        h_llt_k_[uk].solveInPlace(L_k_[uk]);
        sol.L[uk] = L_k_[uk];
      }

      S_[uk] = p.Q[uk];
      S_[uk].noalias() += A_T_S_ * p.A[uk];
      P_T_L_.noalias() = G_k_[uk].transpose() * sol.L[uk];
      S_[uk] += P_T_L_;
      detail::SymmetrizeInPlace(S_[uk]);

      sv_[uk] = p.q[uk];
      sv_[uk].noalias() += p.A[uk].transpose() * sv_Sb_;
      sv_[uk].noalias() += G_k_[uk].transpose() * sol.lv[uk];
    }
    return true;
  };

  // Adjoint backward pass evaluating state costates box_lam_ and control
  // reduced gradients box_gu_ = dL / d(du_k) for KKT complementarity checks:
  //   free:  box_gu_k(i) == 0,  lower-active: box_gu >= 0,  upper-active:
  //   box_gu <= 0.
  auto eval_duals = [&](const std::vector<Vector>& dx_vec,
                        const std::vector<Vector>& du_vec) {
    box_lam_[n_steps].noalias() = 0.5 * (p.Q[n_steps] * dx_vec[n_steps]);
    box_lam_[n_steps].noalias() +=
        0.5 * (p.Q[n_steps].transpose() * dx_vec[n_steps]);
    box_lam_[n_steps] += p.q[n_steps];
    for (int k = N - 1; k >= 0; --k) {
      const auto uk = static_cast<std::size_t>(k);
      box_gu_[uk] = p.r[uk];
      box_gu_[uk].noalias() += 0.5 * (p.R[uk] * du_vec[uk]);
      box_gu_[uk].noalias() += 0.5 * (p.R[uk].transpose() * du_vec[uk]);
      if (reg > 0.0) {
        box_gu_[uk].noalias() += reg * du_vec[uk];
      }
      box_gu_[uk].noalias() += box_local_reg_[uk].cwiseProduct(du_vec[uk]);
      box_gu_[uk].noalias() += p.P[uk] * dx_vec[uk];
      box_gu_[uk].noalias() += p.B[uk].transpose() * box_lam_[uk + 1];

      box_lam_[uk] = p.q[uk];
      box_lam_[uk].noalias() += 0.5 * (p.Q[uk] * dx_vec[uk]);
      box_lam_[uk].noalias() += 0.5 * (p.Q[uk].transpose() * dx_vec[uk]);
      box_lam_[uk].noalias() += p.P[uk].transpose() * du_vec[uk];
      box_lam_[uk].noalias() += p.A[uk].transpose() * box_lam_[uk + 1];
    }
  };

  // Phase 1: Primal-Dual Active Set (Semi-Smooth Newton) via exact Riccati
  // sweeps, with single-flip anti-cycling mode if simultaneous flips repeat.
  constexpr int kMaxPdasIters = 40;
  std::size_t seen_count = 0;
  bool single_flip_mode = false;
  int single_flip_iters = 0;
  for (int it = 0; it < kMaxPdasIters; ++it) {
    if (!equality_riccati_pass(nullptr)) {
      return false;
    }

    sol.dx[0].setZero();
    for (std::size_t k = 0; k < n_steps; ++k) {
      sol.du[k] = sol.lv[k];
      sol.du[k].noalias() += sol.L[k] * sol.dx[k];
      for (int i = 0; i < nu; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        if (box_act_[k][ui] < 0) {
          sol.du[k](i) = box_lb_[k](i);
        } else if (box_act_[k][ui] > 0) {
          sol.du[k](i) = box_ub_[k](i);
        }
      }
      sol.dx[k + 1] = p.b[k];
      sol.dx[k + 1].noalias() += p.A[k] * sol.dx[k];
      sol.dx[k + 1].noalias() += p.B[k] * sol.du[k];
    }
    eval_duals(sol.dx, sol.du);

    int changes = 0;
    int best_k = -1;
    int best_i = -1;
    std::int8_t best_na = 0;
    double best_score = 0.0;
    bool best_is_primal = false;
    constexpr std::uint64_t kFnvPrime = UINT64_C(1099511628211);
    std::uint64_t h = UINT64_C(1469598103934665603);

    for (int k = 0; k < N; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      for (int i = 0; i < nu; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        const double lo = box_lb_[uk](i);
        const double hi = box_ub_[uk](i);
        const std::int8_t cur = box_act_[uk][ui];
        std::int8_t na = cur;
        double score = 0.0;
        bool is_primal = false;
        if (lo >= hi - 1e-14) {
          na = -1;
        } else if (cur == 0) {
          if (std::isfinite(lo) && sol.du[uk](i) < lo - kkt_tol) {
            na = -1;
            score = lo - sol.du[uk](i);
            is_primal = true;
          } else if (std::isfinite(hi) && sol.du[uk](i) > hi + kkt_tol) {
            na = 1;
            score = sol.du[uk](i) - hi;
            is_primal = true;
          }
        } else if (cur < 0) {
          if (box_gu_[uk](i) < -kkt_tol) {
            na = 0;
            score = -box_gu_[uk](i);
          }
        } else {
          if (box_gu_[uk](i) > kkt_tol) {
            na = 0;
            score = box_gu_[uk](i);
          }
        }
        if (na != cur) {
          ++changes;
          if ((is_primal && !best_is_primal) ||
              (is_primal == best_is_primal && score > best_score)) {
            best_score = score;
            best_k = k;
            best_i = i;
            best_na = na;
            best_is_primal = is_primal;
          }
        }
        h = (h ^ static_cast<std::uint64_t>(na + 2)) * kFnvPrime;
      }
    }

    if (changes == 0) {
      for (std::size_t k = 0; k < n_steps; ++k) {
        for (int i = 0; i < nu; ++i) {
          sol.du[k](i) = std::clamp(sol.du[k](i), box_lb_[k](i), box_ub_[k](i));
        }
      }
      sol.lam = box_lam_;
      sol.cost = opts_.compute_solution_cost
                     ? ComputeSolutionCost(p, sol, tmp_nx_, tmp_nu_)
                     : 0.0;
      return true;
    }

    if (single_flip_mode) {
      if (best_k >= 0) {
        box_act_[static_cast<std::size_t>(best_k)]
                [static_cast<std::size_t>(best_i)] = best_na;
      }
      ++single_flip_iters;
      if (single_flip_iters >= 24) {
        break;
      }
      continue;
    }

    bool repeated = false;
    for (std::size_t s = 0; s < seen_count; ++s) {
      if (box_hash_hist_[s] == h) {
        repeated = true;
        break;
      }
    }
    if (repeated) {
      single_flip_mode = true;
      if (best_k >= 0) {
        box_act_[static_cast<std::size_t>(best_k)]
                [static_cast<std::size_t>(best_i)] = best_na;
      }
      continue;
    }
    if (seen_count < box_hash_hist_.size()) {
      box_hash_hist_[seen_count++] = h;
    }

    for (std::size_t k = 0; k < n_steps; ++k) {
      for (int i = 0; i < nu; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        const double lo = box_lb_[k](i);
        const double hi = box_ub_[k](i);
        if (lo >= hi - 1e-14) {
          box_act_[k][ui] = -1;
        } else if (box_act_[k][ui] == 0) {
          if (std::isfinite(lo) && sol.du[k](i) < lo - kkt_tol) {
            box_act_[k][ui] = -1;
          } else if (std::isfinite(hi) && sol.du[k](i) > hi + kkt_tol) {
            box_act_[k][ui] = 1;
          }
        } else if ((box_act_[k][ui] < 0 && box_gu_[k](i) < -kkt_tol) ||
                   (box_act_[k][ui] > 0 && box_gu_[k](i) > kkt_tol)) {
          box_act_[k][ui] = 0;
        }
      }
    }
  }
  // Phase 2: Monotonic feasible active-set polish fallback if PDAS cycled or
  // hit max sweeps on a degenerate Hessian. Seed with clamped projection.
  box_dx_cur_[0].setZero();
  for (std::size_t k = 0; k < n_steps; ++k) {
    for (int i = 0; i < nu; ++i) {
      const auto ui = static_cast<std::size_t>(i);
      const double lo = box_lb_[k](i);
      const double hi = box_ub_[k](i);
      const double uval = std::clamp(sol.du[k](i), lo, hi);
      box_du_cur_[k](i) = uval;
      if (lo >= hi - 1e-14 || (std::isfinite(lo) && uval <= lo + 1e-12)) {
        box_act_[k][ui] = -1;
      } else if (std::isfinite(hi) && uval >= hi - 1e-12) {
        box_act_[k][ui] = 1;
      } else {
        box_act_[k][ui] = 0;
      }
    }
    box_dx_cur_[k + 1] = p.b[k];
    box_dx_cur_[k + 1].noalias() += p.A[k] * box_dx_cur_[k];
    box_dx_cur_[k + 1].noalias() += p.B[k] * box_du_cur_[k];
  }

  int zero_step_streak = 0;
  const int max_polish = std::max(48, N);
  for (int it = 0; it < max_polish; ++it) {
    if (!equality_riccati_pass(&box_du_cur_)) {
      return false;
    }
    box_dx_trial_[0].setZero();
    double alpha = 1.0;
    for (std::size_t k = 0; k < n_steps; ++k) {
      box_du_trial_[k] = sol.lv[k];
      box_du_trial_[k].noalias() += sol.L[k] * box_dx_trial_[k];
      for (int i = 0; i < nu; ++i) {
        if (box_act_[k][static_cast<std::size_t>(i)] != 0) {
          box_du_trial_[k](i) = box_du_cur_[k](i);
          continue;
        }
        const double step_i = box_du_trial_[k](i) - box_du_cur_[k](i);
        const double lo = box_lb_[k](i);
        const double hi = box_ub_[k](i);
        if (step_i < -1e-14 && std::isfinite(lo)) {
          alpha =
              std::min(alpha, std::max(0.0, (lo - box_du_cur_[k](i)) / step_i));
        } else if (step_i > 1e-14 && std::isfinite(hi)) {
          alpha =
              std::min(alpha, std::max(0.0, (hi - box_du_cur_[k](i)) / step_i));
        }
      }
      box_dx_trial_[k + 1] = p.b[k];
      box_dx_trial_[k + 1].noalias() += p.A[k] * box_dx_trial_[k];
      box_dx_trial_[k + 1].noalias() += p.B[k] * box_du_trial_[k];
    }

    if (alpha >= 1.0 - 1e-12) {
      box_du_cur_ = box_du_trial_;
      box_dx_cur_ = box_dx_trial_;
      zero_step_streak = 0;
      eval_duals(box_dx_cur_, box_du_cur_);

      double max_viol = 0.0;
      int worst_k = -1;
      int worst_i = -1;
      for (int k = 0; k < N; ++k) {
        const auto uk = static_cast<std::size_t>(k);
        for (int i = 0; i < nu; ++i) {
          const auto ui = static_cast<std::size_t>(i);
          if (box_lb_[uk](i) >= box_ub_[uk](i) - 1e-14 ||
              box_act_[uk][ui] == 0) {
            continue;
          }
          const double viol =
              (box_act_[uk][ui] < 0) ? -box_gu_[uk](i) : box_gu_[uk](i);
          if (viol > max_viol) {
            max_viol = viol;
            worst_k = k;
            worst_i = i;
          }
        }
      }
      if (max_viol <= kkt_tol || worst_k < 0) {
        sol.dx = box_dx_cur_;
        sol.du = box_du_cur_;
        sol.lam = box_lam_;
        sol.cost = opts_.compute_solution_cost
                       ? ComputeSolutionCost(p, sol, tmp_nx_, tmp_nu_)
                       : 0.0;
        return true;
      }
      box_act_[static_cast<std::size_t>(worst_k)]
              [static_cast<std::size_t>(worst_i)] = 0;
    } else {
      for (std::size_t k = 0; k < n_steps; ++k) {
        for (int i = 0; i < nu; ++i) {
          const auto ui = static_cast<std::size_t>(i);
          if (box_act_[k][ui] != 0) {
            continue;
          }
          const double step_i = box_du_trial_[k](i) - box_du_cur_[k](i);
          const double next_i = box_du_cur_[k](i) + alpha * step_i;
          const double lo = box_lb_[k](i);
          const double hi = box_ub_[k](i);
          if (step_i < -1e-14 && std::isfinite(lo) && next_i <= lo + 1e-11) {
            box_du_cur_[k](i) = lo;
            box_act_[k][ui] = -1;
          } else if (step_i > 1e-14 && std::isfinite(hi) &&
                     next_i >= hi - 1e-11) {
            box_du_cur_[k](i) = hi;
            box_act_[k][ui] = 1;
          } else {
            box_du_cur_[k](i) = std::clamp(next_i, lo, hi);
          }
        }
      }
      for (std::size_t k = 1; k <= n_steps; ++k) {
        box_dx_cur_[k] += alpha * (box_dx_trial_[k] - box_dx_cur_[k]);
      }
      if (alpha < 1e-11) {
        ++zero_step_streak;
        if (zero_step_streak >= 2) {
          eval_duals(box_dx_cur_, box_du_cur_);
          double max_viol = 0.0;
          int worst_k = -1;
          int worst_i = -1;
          for (int k = 0; k < N; ++k) {
            const auto uk = static_cast<std::size_t>(k);
            for (int i = 0; i < nu; ++i) {
              const auto ui = static_cast<std::size_t>(i);
              if (box_lb_[uk](i) >= box_ub_[uk](i) - 1e-14 ||
                  box_act_[uk][ui] == 0) {
                continue;
              }
              const double viol =
                  (box_act_[uk][ui] < 0) ? -box_gu_[uk](i) : box_gu_[uk](i);
              if (viol > max_viol) {
                max_viol = viol;
                worst_k = k;
                worst_i = i;
              }
            }
          }
          if (worst_k >= 0 && max_viol > kkt_tol) {
            box_act_[static_cast<std::size_t>(worst_k)]
                    [static_cast<std::size_t>(worst_i)] = 0;
          }
          zero_step_streak = 0;
        }
      } else {
        zero_step_streak = 0;
      }
    }
  }

  eval_duals(box_dx_cur_, box_du_cur_);
  sol.dx = box_dx_cur_;
  sol.du = box_du_cur_;
  sol.lam = box_lam_;
  sol.cost = opts_.compute_solution_cost
                 ? ComputeSolutionCost(p, sol, tmp_nx_, tmp_nu_)
                 : 0.0;
  return false;
}

bool LQOCSolver::SolveHpipm(const LQOCProblem& p, LQOCProblem::Solution& sol) {
#ifdef CT_USE_HPIPM
  const int nx = p.nx;
  const int nu = p.nu;
  const int N = p.horizon;
  const int ng = p.has_general_constraints ? p.ng : 0;

  auto& w = *hpipm_ws_;
  if (opts_.freeze_allocations &&
      (!w.allocated || w.nx != nx || w.nu != nu || w.N != N || ng > w.ng)) {
    throw std::runtime_error(
        "LQOCSolver HPIPM workspace resize blocked with "
        "freeze_allocations=true");
  }
  w.Resize(nx, nu, N, ng);
  const auto n_steps = static_cast<std::size_t>(N);
  const double cap = opts_.inf_bound_threshold;
  const bool use_reg = opts_.regularization > 0.0;

  // Pack only active finite box bounds (< inf_bound_threshold) into dense
  // per-stage index arrays so inactive dimensions create zero HPIPM slack or
  // inequality rows; RebindActiveConstraintsInPlace updates dims inside
  // pre-allocated scratch buffers with zero runtime heap allocations.
  bool has_any_soft_x = false;
  bool has_one_sided_soft_x = false;
  for (std::size_t k = 0; k <= n_steps; ++k) {
    if (k < n_steps && p.has_u_bounds) {
      w.nbu_req[k] = PackSparseBoxBounds(p.du_lb[k], p.du_ub[k], cap,
                                         w.idxbu[k], w.lbu_buf[k], w.ubu_buf[k],
                                         w.lbu_mask[k], w.ubu_mask[k]);
    } else {
      w.nbu_req[k] = 0;
    }
    if (k > 0 && p.has_x_bounds) {
      bool stage_one_sided = false;
      w.nbx_req[k] = PackSparseBoxBounds(
          p.dx_lb[k], p.dx_ub[k], cap, w.idxbx[k], w.lbx_buf[k], w.ubx_buf[k],
          w.lbx_mask[k], w.ubx_mask[k], &stage_one_sided);
      w.ns_req[k] = opts_.soft_x_bounds ? w.nbx_req[k] : 0;
      if (w.ns_req[k] > 0) {
        has_any_soft_x = true;
        has_one_sided_soft_x = has_one_sided_soft_x || stage_one_sided;
      }
    } else {
      w.nbx_req[k] = 0;
      w.ns_req[k] = 0;
    }
  }
  const bool rebound = w.RebindActiveConstraintsInPlace(ng);
  const bool push_structure = w.qp_structure_dirty || rebound;
  const bool push_slack = push_structure || !w.slack_cached_valid ||
                          w.cached_slack_l1 != opts_.x_slack_l1 ||
                          w.cached_slack_l2 != opts_.x_slack_l2;

  for (std::size_t k = 0; k < n_steps; ++k) {
    w.A_ptrs[k] = const_cast<double*>(p.A[k].data());
    w.B_ptrs[k] = const_cast<double*>(p.B[k].data());
    w.b_ptrs[k] = const_cast<double*>(p.b[k].data());

    w.Q_ptrs[k] = const_cast<double*>(p.Q[k].data());
    if (use_reg) {
      w.R_reg[k] = p.R[k];
      detail::SymmetrizeInPlace(w.R_reg[k]);
      w.R_reg[k].diagonal().array() += opts_.regularization;
      w.R_ptrs[k] = w.R_reg[k].data();
    } else {
      w.R_ptrs[k] = const_cast<double*>(p.R[k].data());
    }
    w.S_ptrs[k] = const_cast<double*>(p.P[k].data());
    w.q_ptrs[k] = const_cast<double*>(p.q[k].data());
    w.r_ptrs[k] = const_cast<double*>(p.r[k].data());

    if (w.nbu_arr[k] > 0) {
      w.idxbu_ptrs[k] = w.idxbu[k].data();
      w.lbu_ptrs[k] = w.lbu_buf[k].data();
      w.ubu_ptrs[k] = w.ubu_buf[k].data();
    }
  }

  w.Q_ptrs[n_steps] = const_cast<double*>(p.Q[n_steps].data());
  w.q_ptrs[n_steps] = const_cast<double*>(p.q[n_steps].data());
  w.R_ptrs[n_steps] = nullptr;
  w.S_ptrs[n_steps] = nullptr;
  w.r_ptrs[n_steps] = nullptr;

  w.idxbx_ptrs[0] = nullptr;
  w.lbx_ptrs[0] = nullptr;
  w.ubx_ptrs[0] = nullptr;
  for (std::size_t k = 1; k <= n_steps; ++k) {
    if (w.nbx_arr[k] > 0) {
      w.idxbx_ptrs[k] = w.idxbx[k].data();
      w.lbx_ptrs[k] = w.lbx_buf[k].data();
      w.ubx_ptrs[k] = w.ubx_buf[k].data();
    } else {
      w.idxbx_ptrs[k] = nullptr;
      w.lbx_ptrs[k] = nullptr;
      w.ubx_ptrs[k] = nullptr;
    }
  }

  if (ng > 0 && p.has_general_constraints) {
    for (int k = 0; k <= N; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      w.C_ptrs[uk] = const_cast<double*>(p.C[uk].data());
      w.D_ptrs[uk] = (k < N) ? const_cast<double*>(p.D[uk].data()) : nullptr;
      FillBoundMasks(p.d_lb[uk], p.d_ub[uk], cap, w.lg_buf[uk], w.ug_buf[uk],
                     w.lg_mask[uk], w.ug_mask[uk]);
      w.lg_ptrs[uk] = w.lg_buf[uk].data();
      w.ug_ptrs[uk] = w.ug_buf[uk].data();
    }
  }

  // Per-stage QP setters remain API-compatible across HPIPM 0.1.3 and 0.1.4+.
  for (int k = 0; k < N; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    if (w.nx_arr[uk] > 0) {
      d_ocp_qp_set_A(k, w.A_ptrs[uk], &w.qp);
    }
    d_ocp_qp_set_B(k, w.B_ptrs[uk], &w.qp);
    d_ocp_qp_set_b(k, w.b_ptrs[uk], &w.qp);
  }
  for (int k = 0; k <= N; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    if (w.nu_arr[uk] > 0) {
      d_ocp_qp_set_R(k, w.R_ptrs[uk], &w.qp);
      d_ocp_qp_set_r(k, w.r_ptrs[uk], &w.qp);
    }
    if (w.nx_arr[uk] > 0) {
      d_ocp_qp_set_Q(k, w.Q_ptrs[uk], &w.qp);
      d_ocp_qp_set_q(k, w.q_ptrs[uk], &w.qp);
    }
    if (w.nu_arr[uk] > 0 && w.nx_arr[uk] > 0) {
      d_ocp_qp_set_S(k, w.S_ptrs[uk], &w.qp);
    }
    if (w.nbu_arr[uk] > 0) {
      if (push_structure) {
        d_ocp_qp_set_idxbu(k, w.idxbu_ptrs[uk], &w.qp);
      }
      d_ocp_qp_set_lbu(k, w.lbu_ptrs[uk], &w.qp);
      d_ocp_qp_set_ubu(k, w.ubu_ptrs[uk], &w.qp);
      d_ocp_qp_set_lbu_mask(k, w.lbu_mask[uk].data(), &w.qp);
      d_ocp_qp_set_ubu_mask(k, w.ubu_mask[uk].data(), &w.qp);
    }
    if (w.nbx_arr[uk] > 0) {
      if (push_structure) {
        d_ocp_qp_set_idxbx(k, w.idxbx_ptrs[uk], &w.qp);
      }
      d_ocp_qp_set_lbx(k, w.lbx_ptrs[uk], &w.qp);
      d_ocp_qp_set_ubx(k, w.ubx_ptrs[uk], &w.qp);
      d_ocp_qp_set_lbx_mask(k, w.lbx_mask[uk].data(), &w.qp);
      d_ocp_qp_set_ubx_mask(k, w.ubx_mask[uk].data(), &w.qp);
    }
    if (w.ns_arr[uk] > 0 && push_slack) {
      const int nbu_k = w.nbu_arr[uk];
      const int nbx_k = w.nbx_arr[uk];
      const int total_c = nbu_k + nbx_k + w.ng_arr[uk];
      for (int c = 0; c < total_c; ++c) {
        w.idxs_rev[uk][static_cast<std::size_t>(c)] =
            (c >= nbu_k && c < nbu_k + nbx_k) ? (c - nbu_k) : -1;
      }
      w.Zl_buf[uk].setConstant(opts_.x_slack_l2);
      w.Zu_buf[uk].setConstant(opts_.x_slack_l2);
      w.zl_buf[uk].setConstant(opts_.x_slack_l1);
      w.zu_buf[uk].setConstant(opts_.x_slack_l1);
      d_ocp_qp_set_idxs_rev(k, w.idxs_rev[uk].data(), &w.qp);
      d_ocp_qp_set_Zl(k, w.Zl_buf[uk].data(), &w.qp);
      d_ocp_qp_set_Zu(k, w.Zu_buf[uk].data(), &w.qp);
      d_ocp_qp_set_zl(k, w.zl_buf[uk].data(), &w.qp);
      d_ocp_qp_set_zu(k, w.zu_buf[uk].data(), &w.qp);
      d_ocp_qp_set_lls(k, w.lls_buf[uk].data(), &w.qp);
      d_ocp_qp_set_lus(k, w.lus_buf[uk].data(), &w.qp);
      d_ocp_qp_set_lls_mask(k, w.lls_mask[uk].data(), &w.qp);
      d_ocp_qp_set_lus_mask(k, w.lus_mask[uk].data(), &w.qp);
    }
    if (ng > 0 && p.has_general_constraints && w.ng_arr[uk] > 0) {
      if (w.nx_arr[uk] > 0) {
        d_ocp_qp_set_C(k, w.C_ptrs[uk], &w.qp);
      }
      if (w.nu_arr[uk] > 0) {
        d_ocp_qp_set_D(k, w.D_ptrs[uk], &w.qp);
      }
      d_ocp_qp_set_lg(k, w.lg_ptrs[uk], &w.qp);
      d_ocp_qp_set_ug(k, w.ug_ptrs[uk], &w.qp);
      d_ocp_qp_set_lg_mask(k, w.lg_mask[uk].data(), &w.qp);
      d_ocp_qp_set_ug_mask(k, w.ug_mask[uk].data(), &w.qp);
    }
  }
  w.qp_structure_dirty = false;
  if (push_slack) {
    w.slack_cached_valid = true;
    w.cached_slack_l1 = opts_.x_slack_l1;
    w.cached_slack_l2 = opts_.x_slack_l2;
  }

  int iter_max = opts_.max_iterations;
  double tol = opts_.tolerance;
  int warm_start = (opts_.warm_start && w.has_warm_start) ? 1 : 0;
  // When all active soft-slacked state bounds are two-sided (zero masked box
  // rows), use HPIPM's slack-aware initialization scheme (`var_init_scheme=1`)
  // and unit initial barrier (`mu0=1.0`) to eliminate the ~15-iteration
  // soft-slack warmup transient; keep `var_init_scheme=0` whenever one-sided
  // masked bounds are present.
  int var_init_scheme = (has_any_soft_x && !has_one_sided_soft_x) ? 1 : 0;
  double mu0 = (var_init_scheme == 1) ? 1.0 : 10.0;
  if (!w.arg_fixed_set) {
    double reg_prim = 1e-12;
    int ric_alg = 0;
    d_ocp_qp_ipm_arg_set_reg_prim(&reg_prim, &w.arg);
    d_ocp_qp_ipm_arg_set_ric_alg(&ric_alg, &w.arg);
    w.arg_fixed_set = true;
  }
  if (w.cached_iter_max != iter_max) {
    d_ocp_qp_ipm_arg_set_iter_max(&iter_max, &w.arg);
    w.cached_iter_max = iter_max;
  }
  if (w.cached_tol != tol) {
    d_ocp_qp_ipm_arg_set_tol_stat(&tol, &w.arg);
    d_ocp_qp_ipm_arg_set_tol_eq(&tol, &w.arg);
    d_ocp_qp_ipm_arg_set_tol_ineq(&tol, &w.arg);
    d_ocp_qp_ipm_arg_set_tol_comp(&tol, &w.arg);
    w.cached_tol = tol;
  }
  if (w.cached_warm_start != warm_start) {
    d_ocp_qp_ipm_arg_set_warm_start(&warm_start, &w.arg);
    w.cached_warm_start = warm_start;
  }
  if (w.cached_var_init_scheme != var_init_scheme) {
    d_ocp_qp_ipm_arg_set_var_init_scheme(&var_init_scheme, &w.arg);
    w.cached_var_init_scheme = var_init_scheme;
  }
  if (w.cached_mu0 != mu0) {
    d_ocp_qp_ipm_arg_set_mu0(&mu0, &w.arg);
    w.cached_mu0 = mu0;
  }

  d_ocp_qp_ipm_solve(&w.qp, &w.qp_sol, &w.arg, &w.ws);
  int status = 0;
  d_ocp_qp_ipm_get_status(&w.ws, &status);
  if (!opts_.fixed_budget && warm_start > 0 && status != 0 && status != 4) {
    int cold = 0;
    d_ocp_qp_ipm_arg_set_warm_start(&cold, &w.arg);
    w.cached_warm_start = cold;
    d_ocp_qp_ipm_solve(&w.qp, &w.qp_sol, &w.arg, &w.ws);
    d_ocp_qp_ipm_get_status(&w.ws, &status);
  }
  int ipm_iters = 0;
  d_ocp_qp_ipm_get_iter(&w.ws, &ipm_iters);
  last_hpipm_iters_ = ipm_iters;
  last_hpipm_status_ = status;
  const bool accept_max_iter = opts_.fixed_budget && status == 1;
  w.has_warm_start = (status == 0);
  if (status != 0 && !accept_max_iter) {
    return false;
  }

  sol.dx[0].setZero();
  for (int k = 0; k < N; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    d_ocp_qp_sol_get_u(k, &w.qp_sol, sol.du[uk].data());
    d_ocp_qp_sol_get_x(k + 1, &w.qp_sol, sol.dx[uk + 1].data());
    d_ocp_qp_sol_get_pi(k, &w.qp_sol, sol.lam[uk + 1].data());
  }
  // Skip extracting k=0..N-1 lv and k=1..N-1 feedback gains when callers only
  // need the primal-dual QP step and stage-0 L[0] feedback (e.g. RTI MPC).
  if (opts_.extract_full_riccati_gains) {
    for (int k = 0; k < N; ++k) {
      d_ocp_qp_ipm_get_ric_k(&w.qp, &w.arg, &w.ws, k,
                             sol.lv[static_cast<std::size_t>(k)].data());
    }
    for (int k = 1; k < N; ++k) {
      d_ocp_qp_ipm_get_ric_K(&w.qp, &w.arg, &w.ws, k,
                             sol.L[static_cast<std::size_t>(k)].data());
    }
  }

  sol.lam[0] = p.q[0];
  if (N >= 1) {
    sol.lam[0].noalias() += p.P[0].transpose() * sol.du[0];
    sol.lam[0].noalias() += p.A[0].transpose() * sol.lam[1];
  }

  // HPIPM only exposes the feedback gain K_k for k >= 1 (x_0 is fixed in its
  // OCP QP convention), so recover stage-0 feedback gain from Cholesky factor
  // Lr_0: L_0 = -(Lr_0 * Lr_0^T)^{-1} * (P_0 + D_0^T Sigma_{g,0} C_0 + B_0^T
  // P_1 A_0).
  if (N >= 1) {
    d_ocp_qp_ipm_get_ric_Lr(&w.qp, &w.arg, &w.ws, 0, w.ric_Lr0.data());
    if (accept_max_iter &&
        !(w.ric_Lr0.diagonal().array().abs() > 1e-12).all()) {
      return false;
    }
    w.ric_Lr0_inv = w.I_nu;
    w.ric_Lr0.triangularView<Eigen::Lower>().solveInPlace(w.ric_Lr0_inv);
    w.ric_Lr0_inv_T = w.ric_Lr0_inv.transpose();

    d_ocp_qp_ipm_get_ric_P(&w.qp, &w.arg, &w.ws, 1, w.ric_S1.data());
    B_T_S_.noalias() = p.B[0].transpose() * w.ric_S1;
    w.ric_G0 = p.P[0];
    w.ric_G0.noalias() += B_T_S_ * p.A[0];

    if (ng > 0 && p.has_general_constraints && w.ng_arr[0] > 0) {
      d_ocp_qp_sol_get_lam_lg(0, &w.qp_sol, w.shift_lg[0].data());
      d_ocp_qp_sol_get_lam_ug(0, &w.qp_sol, w.shift_ug[0].data());
      auto& gdu = w.g0_du;
      gdu.head(ng).noalias() = p.D[0] * sol.du[0];
      for (int i = 0; i < ng; ++i) {
        const double lam_diff = w.shift_ug[0](i) - w.shift_lg[0](i);
        sol.lam[0].noalias() += lam_diff * p.C[0].row(i).transpose();
        double sig = 0.0;
        if (w.lg_mask[0](i) > 0.0) {
          const double t_lo = std::max(gdu(i) - w.lg_buf[0](i), 1e-16);
          sig += w.shift_lg[0](i) / t_lo;
        }
        if (w.ug_mask[0](i) > 0.0) {
          const double t_hi = std::max(w.ug_buf[0](i) - gdu(i), 1e-16);
          sig += w.shift_ug[0](i) / t_hi;
        }
        w.C0_scaled.row(i).noalias() = sig * p.C[0].row(i);
      }
      w.ric_G0.noalias() += p.D[0].transpose() * w.C0_scaled.topRows(ng);
    }

    w.ric_tmp.noalias() = w.ric_Lr0_inv * w.ric_G0;
    sol.L[0].noalias() = -w.ric_Lr0_inv_T * w.ric_tmp;
  }

  if (accept_max_iter) {
    for (int k = 0; k < N; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      if (!sol.du[uk].allFinite() || !sol.dx[uk + 1].allFinite() ||
          (k == 0 && !sol.L[0].allFinite()) ||
          (opts_.extract_full_riccati_gains &&
           (!sol.lv[uk].allFinite() || !sol.L[uk].allFinite()))) {
        return false;
      }
    }
  }

  sol.cost = opts_.compute_solution_cost
                 ? ComputeSolutionCost(p, sol, tmp_nx_, tmp_nu_)
                 : 0.0;
  return true;
#else
  (void)p;
  (void)sol;
  return false;
#endif
}

}  // namespace ct
