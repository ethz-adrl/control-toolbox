/// @file 06_mujoco_panda_push.cpp
/// @brief Zero-to-MPC 06: Contact-rich Franka Panda tabletop crate pushing
///        around physical obstacles in MuJoCo using mjd_transitionFD + GnmsMPC.
///
/// Physics:  Real Panda URDF (`ct::models::UrdfPath("panda")`) loaded via
///           MuJoCo `mj_parseXML` into an `mjSpec` scene with wrist/EE
///           collision geometry, 3 static obstacle pillars, and a 0.6 kg
///           sliding crate (`mjJNT_SLIDE` x/y joints + MuJoCo contact).
/// Solver:   `ct::GnmsMPC` (HPIPM box-QP backend, thread-local `mjData`
///           workspaces, native `mjd_transitionFD` contact sensitivities).
///
/// Key solver insights demonstrated here:
///   1. Zero-contact steps produce `||d(crate)/du|| == 0` in finite
///   differences,
///      so the cost must explicitly guide the end-effector onto the pushing
///      side of the crate rather than tracking only crate coordinates.
///   2. Contact stiffness `solref[0]` should stay >= 3 * dt (`0.045` for
///      `dt = 0.015`) with realistic wrist inertia so `mj_step` QACC remains
///      smooth across impact.
///   3. The redundant 7-DOF nullspace uses mild posture regularization around
///      `q0` and gravity bias `mj.GravityBias(q0)`.
///
/// Build & run:
///   cmake --preset ct && cmake --build --preset ct --target
///   ct_ex_06_mujoco_panda_push
///   ./build/ct/ct_ex_06_mujoco_panda_push [--csv mujoco_panda_push.csv]

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "ct/ct.hpp"
#include "ct/models/assets.hpp"
#include "ct/mujoco.hpp"

namespace {

struct Config {
  double dt = 0.015;
  int horizon = 22;     // 0.33 s MPC preview
  int sim_steps = 230;  // 2.925 s closed-loop rollout
  double table_top_z = 0.25;
  double crate_x0 = 0.36;
  double crate_y0 = -0.22;
  double crate_r = 0.045;
  double crate_hh = 0.050;
  double ee_r = 0.032;
  double goal_x = 0.45;
  double goal_y = 0.22;
  int mpc_max_iters = 3;
  int num_threads = 2;
};

struct Obstacle {
  const char* name;
  double x;
  double y;
  double r;
  double hh;
};

constexpr std::array<Obstacle, 3> kObstacles = {{
    {.name = "obstacle_1", .x = 0.40, .y = 0.01, .r = 0.048, .hh = 0.055},
    {.name = "obstacle_2", .x = 0.24, .y = 0.05, .r = 0.045, .hh = 0.090},
    {.name = "obstacle_3", .x = 0.66, .y = 0.02, .r = 0.048, .hh = 0.090},
}};

ct::MuJoCoDynamics BuildPandaPushScene(const Config& cfg) {
  const std::string urdf = ct::models::UrdfPath("panda");
  std::array<char, 1024> err{};
  mjSpec* spec = mj_parseXML(urdf.c_str(), nullptr, err.data(),
                             static_cast<int>(err.size()));
  if (!spec) {
    throw std::runtime_error(std::string("mj_parseXML failed: ") + err.data());
  }

  spec->compiler.fusestatic = 0;
  spec->option.timestep = cfg.dt;
  spec->option.integrator = mjINT_IMPLICITFAST;
  spec->option.cone = mjCONE_PYRAMIDAL;
  spec->option.iterations = 50;

  // Tune Panda joint damping and armature for smooth contact MPC steps.
  const std::array<double, 7> arm_armature = {0.20, 0.20, 0.18, 0.18,
                                              0.10, 0.08, 0.05};
  const std::array<double, 7> arm_damping = {1.2, 1.2, 1.0, 1.0, 0.5, 0.4, 0.3};
  for (int j = 0; j < 7; ++j) {
    const std::string jname = "joint" + std::to_string(j + 1);
    mjsElement* jel = mjs_findElement(spec, mjOBJ_JOINT, jname.c_str());
    if (!jel) {
      mj_deleteSpec(spec);
      throw std::runtime_error("Missing URDF joint: " + jname);
    }
    mjsJoint* mjnt = mjs_asJoint(jel);
    mjnt->armature = arm_armature[static_cast<std::size_t>(j)];
    mjnt->damping = arm_damping[static_cast<std::size_t>(j)];

    mjsActuator* act = mjs_addActuator(spec, nullptr);
    mjs_setName(act->element, ("tau_" + jname).c_str());
    mjs_setString(act->target, jname.c_str());
    act->trntype = mjTRN_JOINT;
    act->gear[0] = 1.0;
  }

  // Add collision capsules to lower Panda links so table/obstacles are real.
  auto add_link_capsule = [&](const char* link_name, double x0, double y0,
                              double z0, double x1, double y1, double z1,
                              double r) {
    mjsBody* b = mjs_findBody(spec, link_name);
    if (!b) return;
    mjsGeom* g = mjs_addGeom(b, nullptr);
    g->type = mjGEOM_CAPSULE;
    g->fromto[0] = x0;
    g->fromto[1] = y0;
    g->fromto[2] = z0;
    g->fromto[3] = x1;
    g->fromto[4] = y1;
    g->fromto[5] = z1;
    g->size[0] = r;
    g->mass = 0.0;
    g->contype = 1;
    g->conaffinity = 1;
    g->solref[0] = 3.0 * cfg.dt;
    g->solref[1] = 1.0;
  };
  add_link_capsule("link5", 0.0, 0.0, -0.22, 0.0, 0.0, 0.0, 0.045);
  add_link_capsule("link6", 0.0, 0.0, 0.0, 0.08, 0.0, 0.0, 0.040);
  add_link_capsule("link7", 0.0, 0.0, 0.0, 0.0, 0.0, 0.11, 0.036);

  // Add a dedicated pusher body and sphere on link7 at the flange offset.
  mjsBody* link7 = mjs_findBody(spec, "link7");
  if (!link7) {
    mj_deleteSpec(spec);
    throw std::runtime_error("Missing link7 body in Panda URDF");
  }
  mjsBody* ee_body = mjs_addBody(link7, nullptr);
  mjs_setName(ee_body->element, "ee_pusher");
  ee_body->pos[0] = 0.0;
  ee_body->pos[1] = 0.0;
  ee_body->pos[2] = 0.145;
  ee_body->mass = 0.25;
  ee_body->inertia[0] = 0.002;
  ee_body->inertia[1] = 0.002;
  ee_body->inertia[2] = 0.002;

  mjsGeom* ee_geom = mjs_addGeom(ee_body, nullptr);
  mjs_setName(ee_geom->element, "ee_geom");
  ee_geom->type = mjGEOM_SPHERE;
  ee_geom->size[0] = cfg.ee_r;
  ee_geom->mass = 0.0;
  ee_geom->friction[0] = 0.55;
  ee_geom->friction[1] = 0.005;
  ee_geom->friction[2] = 0.0001;
  ee_geom->contype = 1;
  ee_geom->conaffinity = 1;
  ee_geom->solref[0] = 3.0 * cfg.dt;
  ee_geom->solref[1] = 1.0;

  mjsBody* world = mjs_findBody(spec, "world");

  // Physical tabletop.
  mjsBody* table = mjs_addBody(world, nullptr);
  mjs_setName(table->element, "table");
  table->pos[0] = 0.48;
  table->pos[1] = 0.0;
  table->pos[2] = cfg.table_top_z - 0.02;
  mjsGeom* tgeom = mjs_addGeom(table, nullptr);
  mjs_setName(tgeom->element, "table_top");
  tgeom->type = mjGEOM_BOX;
  tgeom->size[0] = 0.36;
  tgeom->size[1] = 0.42;
  tgeom->size[2] = 0.02;
  tgeom->contype = 1;
  tgeom->conaffinity = 1;
  tgeom->solref[0] = 3.0 * cfg.dt;
  tgeom->solref[1] = 1.0;

  // Static cylindrical obstacle pillars on the table.
  for (const auto& ob : kObstacles) {
    mjsBody* obody = mjs_addBody(world, nullptr);
    mjs_setName(obody->element, ob.name);
    obody->pos[0] = ob.x;
    obody->pos[1] = ob.y;
    obody->pos[2] = cfg.table_top_z + ob.hh;
    mjsGeom* ogeom = mjs_addGeom(obody, nullptr);
    mjs_setName(ogeom->element, ob.name);
    ogeom->type = mjGEOM_CYLINDER;
    ogeom->size[0] = ob.r;
    ogeom->size[1] = ob.hh;
    ogeom->contype = 1;
    ogeom->conaffinity = 1;
    ogeom->solref[0] = 3.0 * cfg.dt;
    ogeom->solref[1] = 1.0;
  }

  // Sliding cylindrical crate (x/y planar slides on table friction).
  mjsBody* crate = mjs_addBody(world, nullptr);
  mjs_setName(crate->element, "crate");
  crate->pos[0] = cfg.crate_x0;
  crate->pos[1] = cfg.crate_y0;
  // 2 mm gap avoids redundant vertical table contact while staying flush.
  crate->pos[2] = cfg.table_top_z + cfg.crate_hh + 0.002;
  crate->mass = 0.60;
  crate->inertia[0] = 0.002;
  crate->inertia[1] = 0.002;
  crate->inertia[2] = 0.002;

  mjsJoint* jx = mjs_addJoint(crate, nullptr);
  mjs_setName(jx->element, "crate_x");
  jx->type = mjJNT_SLIDE;
  jx->axis[0] = 1.0;
  jx->axis[1] = 0.0;
  jx->axis[2] = 0.0;
  jx->damping = 3.2;

  mjsJoint* jy = mjs_addJoint(crate, nullptr);
  mjs_setName(jy->element, "crate_y");
  jy->type = mjJNT_SLIDE;
  jy->axis[0] = 0.0;
  jy->axis[1] = 1.0;
  jy->axis[2] = 0.0;
  jy->damping = 3.2;

  mjsGeom* cgeom = mjs_addGeom(crate, nullptr);
  mjs_setName(cgeom->element, "crate_geom");
  cgeom->type = mjGEOM_CYLINDER;
  cgeom->size[0] = cfg.crate_r;
  cgeom->size[1] = cfg.crate_hh;
  cgeom->mass = 0.0;
  cgeom->friction[0] = 0.55;
  cgeom->friction[1] = 0.005;
  cgeom->friction[2] = 0.0001;
  cgeom->contype = 1;
  cgeom->conaffinity = 1;
  cgeom->solref[0] = 3.0 * cfg.dt;
  cgeom->solref[1] = 1.0;

  try {
    ct::MuJoCoDynamics mj = ct::MuJoCoDynamics::FromSpec(spec);
    mj_deleteSpec(spec);
    return mj;
  } catch (...) {
    mj_deleteSpec(spec);
    throw;
  }
}

/// Desired crate displacement (x_rel, y_rel) forming a smooth slalom around
/// obstacle_1 (0.40, 0.01) to (goal_x, goal_y).
ct::Vector CrateReferenceAt(double t, const Config& cfg) {
  const double total_t = cfg.sim_steps * cfg.dt;
  const double s = std::clamp((t - 0.15) / (total_t - 0.65), 0.0, 1.0);
  const double sm = s * s * (3.0 - 2.0 * s);  // cubic smoothstep

  // Detour +0.110 m around obstacle_1 at midpoint s = 0.5.
  const double bump = std::sin(M_PI * sm);
  const double x_abs =
      cfg.crate_x0 + (cfg.goal_x - cfg.crate_x0) * sm + 0.110 * bump;
  const double y_abs = cfg.crate_y0 + (cfg.goal_y - cfg.crate_y0) * sm;

  ct::Vector r(2);
  r << (x_abs - cfg.crate_x0), (y_abs - cfg.crate_y0);
  return r;
}

void WriteCsvHeader(std::ofstream& csv) {
  csv << "t,crate_x,crate_y,ref_x,ref_y,ee_x,ee_y,ee_z,pushing,ob_hit,"
         "grad_norm,solve_ms";
  for (int l = 0; l <= 7; ++l) {
    csv << ",l" << l << "_x,l" << l << "_y,l" << l << "_z";
  }
  csv << "\n";
}

void WriteCsvRow(std::ofstream& csv, const ct::MuJoCoDynamics& mj,
                 const Config& cfg, const std::array<int, 8>& link_ids,
                 double t, const ct::Vector& x, const ct::Vector& ref,
                 const ct::Vector& p_ee, bool pushing, bool ob_hit,
                 double grad_norm, double solve_ms) {
  const ct::Vector q = x.head(mj.nq());
  csv << std::setprecision(7) << t << "," << (cfg.crate_x0 + q(7)) << ","
      << (cfg.crate_y0 + q(8)) << "," << ref(0) << "," << ref(1) << ","
      << p_ee(0) << "," << p_ee(1) << "," << p_ee(2) << "," << (pushing ? 1 : 0)
      << "," << (ob_hit ? 1 : 0) << "," << grad_norm << "," << solve_ms;
  for (int l = 0; l <= 7; ++l) {
    const ct::Vector pl =
        mj.BodyPosition(q, link_ids[static_cast<std::size_t>(l)]);
    csv << "," << pl(0) << "," << pl(1) << "," << pl(2);
  }
  csv << "\n";
}

}  // namespace

int main(int argc, char** argv) {
  Config cfg;
  std::string csv_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--csv" && i + 1 < argc) {
      csv_path = argv[++i];
    } else if (arg == "--help") {
      std::cout << "Usage: " << argv[0] << " [--csv path]\n";
      return 0;
    }
  }

  // 1. Build real Panda + tabletop obstacle scene directly into MuJoCo.
  ct::MuJoCoDynamics mj = BuildPandaPushScene(cfg);
  auto dyn = mj.AsDiscreteDynamics();
  const int nx = mj.nx();  // 18 (7 Panda + 2 crate pos, 7 + 2 vel)
  const int nu = mj.nu();  // 7 Panda joint torques

  const int ee_id = mj.BodyId("ee_pusher");
  std::array<int, 8> link_ids{};
  for (int l = 0; l <= 7; ++l) {
    link_ids[static_cast<std::size_t>(l)] =
        mj.BodyId("link" + std::to_string(l));
  }

  // Compute collision-free initial posture via MuJoCo Jacobian IK behind crate.
  ct::Vector q0 = ct::Vector::Zero(mj.nq());
  q0 << -0.52, -0.15, 0.0, -2.15, 0.0, 2.00, 0.785, 0.0, 0.0;
  const double z_push = cfg.table_top_z + cfg.crate_hh;
  ct::Vector p_start(3);
  p_start << cfg.crate_x0, cfg.crate_y0 - 0.088, z_push;
  ct::Vector x = ct::Vector::Zero(nx);
  ct::Vector p_cur(3);
  ct::Matrix J_cur(3, nx);
  for (int it = 0; it < 40; ++it) {
    x.head(mj.nq()) = q0;
    mj.BodyPositionAndJacobian(x, ee_id, ct::VectorRef(p_cur),
                               ct::MatrixRef(J_cur));
    const ct::Vector e = p_start - p_cur;
    if (e.norm() < 1e-4) break;
    const ct::Matrix J7 = J_cur.leftCols(7);
    const ct::Matrix A_ik =
        J7 * J7.transpose() + 1e-3 * ct::Matrix::Identity(3, 3);
    const ct::Vector dq = J7.transpose() * A_ik.ldlt().solve(e);
    q0.head(7) += 0.5 * dq;
    q0(3) = std::clamp(q0(3), -2.9, -0.2);
    q0(5) = std::clamp(q0(5), 0.2, 3.6);
  }
  x.head(mj.nq()) = q0;
  const ct::Vector u_grav = mj.GravityBias(q0).head(nu);

  // 2. Define composite cost with exact analytical MuJoCo task Jacobians:
  //    - Crate tracking relative to slalom reference trajectory
  //    - EE behind-crate push alignment (couples pre-contact approaching)
  //    - Smooth repulsive barrier on obstacle pillars for EE and crate
  //    - Nullspace posture & torque regularization around gravity bias
  ct::CostModel cost = ct::CostModel::Composite(nx, nu);

  ct::Matrix Q_crate = ct::Matrix::Zero(nx, nx);
  Q_crate(7, 7) = 260.0;
  Q_crate(8, 8) = 260.0;
  ct::Matrix Qf_crate = ct::Matrix::Zero(nx, nx);
  Qf_crate(7, 7) = 1100.0;
  Qf_crate(8, 8) = 1100.0;
  const ct::CostTerm crate_track = ct::CostTerm::QuadraticTimeVarying(
      Q_crate, ct::Matrix::Zero(nu, nu),
      [&cfg, nx, nu](double t, ct::VectorRef x_ref, ct::VectorRef u_ref) {
        x_ref = ct::Vector::Zero(nx);
        u_ref = ct::Vector::Zero(nu);
        const ct::Vector cr = CrateReferenceAt(t, cfg);
        x_ref(7) = cr(0);
        x_ref(8) = cr(1);
      },
      Qf_crate);
  cost.AddStageTerm(crate_track);
  cost.AddTerminalTerm(crate_track);

  const double push_offset = cfg.crate_r + cfg.ee_r - 0.008;
  const double w_push_xy = 340.0;
  const double w_push_z = 600.0;
  const double w_obs = 1200.0;

  auto push_dir_from_state = [&cfg](double t, double cx_rel, double cy_rel,
                                    double* dn_out) {
    const ct::Vector ref_la = CrateReferenceAt(t + 0.18, cfg);
    const double dx = ref_la(0) - cx_rel;
    const double dy = ref_la(1) - cy_rel;
    const double dn = std::sqrt(dx * dx + dy * dy + 0.025 * 0.025);
    *dn_out = dn;
    return std::array<double, 2>{dx / dn, dy / dn};
  };

  auto ee_and_obstacle_stage = [&](double t, const ct::ConstVectorRef& xx,
                                   const ct::ConstVectorRef& /*uu*/) -> double {
    const ct::Vector p_ee = mj.BodyPosition(xx.head(mj.nq()), ee_id);
    const double cx = cfg.crate_x0 + xx(7);
    const double cy = cfg.crate_y0 + xx(8);
    double dn = 0.0;
    const auto dir = push_dir_from_state(t, xx(7), xx(8), &dn);
    const double ex = p_ee(0) - (cx - push_offset * dir[0]);
    const double ey = p_ee(1) - (cy - push_offset * dir[1]);
    const double ez = p_ee(2) - z_push;
    double c = 0.5 * w_push_xy * (ex * ex + ey * ey) + 0.5 * w_push_z * ez * ez;

    for (const auto& ob : kObstacles) {
      const double dex = p_ee(0) - ob.x;
      const double dey = p_ee(1) - ob.y;
      const double d_ee = std::hypot(dex, dey);
      const double clear_ee = ob.r + cfg.ee_r + 0.025;
      if (d_ee < clear_ee) {
        const double v = clear_ee - d_ee;
        c += 0.5 * w_obs * v * v;
      }
      const double dcx = cx - ob.x;
      const double dcy = cy - ob.y;
      const double d_cr = std::hypot(dcx, dcy);
      const double clear_cr = ob.r + cfg.crate_r + 0.025;
      if (d_cr < clear_cr) {
        const double v = clear_cr - d_cr;
        c += 0.5 * w_obs * v * v;
      }
    }
    return c;
  };

  auto ee_and_obstacle_quad =
      [&](double t, const ct::ConstVectorRef& xx,
          const ct::ConstVectorRef& /*uu*/, ct::MatrixRef Q, ct::MatrixRef R,
          ct::MatrixRef P, ct::VectorRef q, ct::VectorRef r) {
        Q.setZero();
        R.setZero();
        P.setZero();
        q.setZero();
        r.setZero();

        ct::Vector p_ee(3);
        ct::Matrix J_ee(3, nx);
        mj.BodyPositionAndJacobian(xx, ee_id, ct::VectorRef(p_ee),
                                   ct::MatrixRef(J_ee));

        const double cx = cfg.crate_x0 + xx(7);
        const double cy = cfg.crate_y0 + xx(8);
        double dn = 0.0;
        const auto dir = push_dir_from_state(t, xx(7), xx(8), &dn);
        ct::Vector e_push(3);
        e_push << p_ee(0) - (cx - push_offset * dir[0]),
            p_ee(1) - (cy - push_offset * dir[1]), p_ee(2) - z_push;

        ct::Matrix J_push = J_ee;
        const double scale = push_offset / dn;
        const double j77 = 1.0 + scale * (1.0 - dir[0] * dir[0]);
        const double j78 = scale * (-dir[0] * dir[1]);
        const double j88 = 1.0 + scale * (1.0 - dir[1] * dir[1]);
        J_push(0, 7) -= j77;
        J_push(0, 8) -= j78;
        J_push(1, 7) -= j78;
        J_push(1, 8) -= j88;
        ct::Vector w_vec(3);
        w_vec << w_push_xy, w_push_xy, w_push_z;
        Q.noalias() += J_push.transpose() * w_vec.asDiagonal() * J_push;
        q.noalias() += J_push.transpose() * (w_vec.asDiagonal() * e_push);

        ct::Vector J_d(nx);
        for (const auto& ob : kObstacles) {
          const double dex = p_ee(0) - ob.x;
          const double dey = p_ee(1) - ob.y;
          const double d_ee = std::hypot(dex, dey);
          const double clear_ee = ob.r + cfg.ee_r + 0.025;
          if (d_ee < clear_ee && d_ee > 1e-6) {
            const double v = clear_ee - d_ee;
            J_d.noalias() = -(dex / d_ee) * J_ee.row(0).transpose() -
                            (dey / d_ee) * J_ee.row(1).transpose();
            Q.noalias() += w_obs * (J_d * J_d.transpose());
            q.noalias() += w_obs * v * J_d;
          }

          const double dcx = cx - ob.x;
          const double dcy = cy - ob.y;
          const double d_cr = std::hypot(dcx, dcy);
          const double clear_cr = ob.r + cfg.crate_r + 0.025;
          if (d_cr < clear_cr && d_cr > 1e-6) {
            const double v = clear_cr - d_cr;
            const double gx = -(dcx / d_cr);
            const double gy = -(dcy / d_cr);
            Q(7, 7) += w_obs * gx * gx;
            Q(7, 8) += w_obs * gx * gy;
            Q(8, 7) += w_obs * gx * gy;
            Q(8, 8) += w_obs * gy * gy;
            q(7) += w_obs * v * gx;
            q(8) += w_obs * v * gy;
          }
        }
      };

  cost.AddStageTerm(ct::CostTerm::Custom(nx, nu, ee_and_obstacle_stage, nullptr,
                                         ee_and_obstacle_quad, nullptr));

  ct::Matrix Q_reg = ct::Matrix::Zero(nx, nx);
  Q_reg.diagonal().head(7) << 0.05, 0.08, 0.08, 0.08, 0.15, 0.15, 0.15;
  Q_reg.diagonal().segment(mj.nq(), 7) << 0.30, 0.30, 0.30, 0.30, 0.15, 0.15,
      0.15;
  Q_reg(mj.nq() + 7, mj.nq() + 7) = 1.5;
  Q_reg(mj.nq() + 8, mj.nq() + 8) = 1.5;
  ct::Matrix R_reg = ct::Matrix::Identity(nu, nu) * 0.015;
  ct::Vector x_nom = ct::Vector::Zero(nx);
  x_nom.head(mj.nq()) = q0;
  cost.AddStageTerm(ct::CostTerm::Quadratic(Q_reg, R_reg, x_nom, u_grav));

  // 3. Configure GnmsMPC with Panda torque bounds, Funnel globalization, and
  // parallel mjd_transitionFD.
  ct::GNMS::Options opts = ct::GNMS::Options::Mpc();
  opts.max_iterations = cfg.mpc_max_iters;
  opts.num_threads = cfg.num_threads;
  opts.qp_backend = ct::LQOCSolver::HasHpipmSupport()
                        ? ct::LQOCSolver::Backend::kHpipm
                        : ct::LQOCSolver::Backend::kAuto;
  opts.lm_init = 1e-2;

  ct::GnmsMPC mpc(dyn, cost, cfg.horizon, cfg.dt, opts);
  ct::Vector u_lb(nu), u_ub(nu);
  u_lb << -87.0, -87.0, -87.0, -87.0, -12.0, -12.0, -12.0;
  u_ub << 87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0;
  mpc.solver().SetInputBounds(u_lb, u_ub);
  mpc.Reset(
      x, std::vector<ct::Vector>(static_cast<std::size_t>(cfg.horizon), u_grav),
      0.0);

  std::ofstream csv;
  if (!csv_path.empty()) {
    csv.open(csv_path);
    if (!csv.is_open()) {
      std::cerr << "Failed to open CSV output: " << csv_path << "\n";
      return 1;
    }
    WriteCsvHeader(csv);
  }

  // 4. Closed-loop MuJoCo pushing simulation.
  ct::Vector u = u_grav;
  ct::Vector x_next(nx);
  ct::Matrix A_step(nx, nx), B_step(nx, nu);
  double sum_ms = 0.0;
  double max_crate_grad = 0.0;
  int push_steps = 0;
  int obstacle_hits = 0;
  double min_clearance = std::numeric_limits<double>::infinity();

  for (int k = 0; k < cfg.sim_steps; ++k) {
    const double t = k * cfg.dt;
    const auto t0 = std::chrono::steady_clock::now();
    (void)mpc.Step(t, x, ct::VectorRef(u));
    const double step_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t0)
                               .count();
    sum_ms += step_ms;

    // Sample contact sensitivity ||d(crate_vel)/du|| from mjd_transitionFD.
    mj.Linearize(t, x, u, A_step, B_step, 1e-6, true, 1);
    const double grad_norm = B_step.bottomRows(2).norm();
    max_crate_grad = std::max(max_crate_grad, grad_norm);

    mj.Step(t, x, u, x_next);
    const bool pushing = mj.HasGeomContact("ee_geom", "crate_geom");
    if (pushing) ++push_steps;

    bool ob_hit = false;
    for (const auto& ob : kObstacles) {
      if (mj.HasGeomContact(ob.name, "crate_geom") ||
          mj.HasGeomContact(ob.name, "ee_geom")) {
        ob_hit = true;
      }
      const double cx = cfg.crate_x0 + x_next(7);
      const double cy = cfg.crate_y0 + x_next(8);
      const double d_cr =
          std::hypot(cx - ob.x, cy - ob.y) - (ob.r + cfg.crate_r);
      const ct::Vector p_ee = mj.BodyPosition(x_next.head(mj.nq()), ee_id);
      const double d_ee =
          std::hypot(p_ee(0) - ob.x, p_ee(1) - ob.y) - (ob.r + cfg.ee_r);
      min_clearance = std::min({min_clearance, d_cr, d_ee});
    }
    if (ob_hit) ++obstacle_hits;

    if (csv.is_open()) {
      ct::Vector ref_abs = CrateReferenceAt(t, cfg);
      ref_abs(0) += cfg.crate_x0;
      ref_abs(1) += cfg.crate_y0;
      const ct::Vector p_ee = mj.BodyPosition(x.head(mj.nq()), ee_id);
      WriteCsvRow(csv, mj, cfg, link_ids, t, x, ref_abs, p_ee, pushing, ob_hit,
                  grad_norm, step_ms);
    }

    x = x_next;
  }

  const double final_cx = cfg.crate_x0 + x(7);
  const double final_cy = cfg.crate_y0 + x(8);
  const double goal_err =
      std::hypot(final_cx - cfg.goal_x, final_cy - cfg.goal_y);
  const double avg_ms = sum_ms / static_cast<double>(cfg.sim_steps);

  std::cout << std::fixed << std::setprecision(4)
            << "06_mujoco_panda_push: final_crate=(" << final_cx << ", "
            << final_cy << ") goal=(" << cfg.goal_x << ", " << cfg.goal_y
            << ") err=" << goal_err << " m\n"
            << "  contact_push_steps=" << push_steps << "/" << cfg.sim_steps
            << " max_d(crate_vel)/du=" << max_crate_grad
            << " obstacle_hits=" << obstacle_hits
            << " min_clearance=" << min_clearance << " m\n"
            << "  avg_mpc_step=" << std::setprecision(2) << avg_ms << " ms\n";

  // Allow 1 crate diameter (0.09 m) across AVX2/NEON FP trajectories.
  if (goal_err > 0.09 || push_steps == 0 || max_crate_grad <= 1e-4 ||
      obstacle_hits > 0) {
    return 1;
  }
  return 0;
}
