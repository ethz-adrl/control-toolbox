import threading

import numpy as np
import pytest

import ct


def test_lqr_and_dlqr():
    A = np.array([[0.0, 1.0], [-2.0, -0.3]])
    B = np.array([[0.0], [1.0]])
    Q = np.diag([10.0, 1.0])
    R = np.array([[0.5]])
    res = ct.lqr(A, B, Q, R)
    assert res.converged
    ric = A.T @ res.P + res.P @ A - res.P @ B @ np.linalg.solve(R, B.T @ res.P) + Q
    assert np.max(np.abs(ric)) < 1e-9

    Ad = np.eye(2) + 0.05 * A
    Bd = 0.05 * B
    dres = ct.dlqr(Ad, Bd, Q, R)
    assert dres.converged
    eig_cl = np.linalg.eigvals(Ad - Bd @ dres.K)
    assert np.all(np.abs(eig_cl) < 1.0)


def test_ilqr_and_mpc_pendulum():
    dt = 0.04

    def ode(t, x, u):
        return np.array([x[1], -9.81 * np.sin(x[0]) - 0.1 * x[1] + u[0]])

    rk4 = ct.RK4Integrator.from_continuous(2, 1, ode)
    dyn = rk4.as_discrete_dynamics(dt, substeps=2)
    Q = np.diag([10.0, 1.0])
    R = np.array([[0.05]])
    cost = ct.CostModel.quadratic(Q, R, Q * 100.0)

    ilqr = ct.ILQR(dyn, cost, 50, dt)
    res, policy = ilqr.solve(np.array([1.0, 0.0]))
    assert res.converged
    assert np.linalg.norm(ilqr.x_trajectory[-1]) < 0.05
    u_eval = policy.evaluate(0.0, np.array([1.0, 0.0]))
    assert u_eval.shape == (1,)

    mpc = ct.MPC(dyn, cost, 25, dt)
    x = np.array([0.8, 0.0])
    for k in range(90):
        u0, _ = mpc.step(k * dt, x)
        x = dyn.evaluate(k * dt, x, u0)
    assert np.linalg.norm(x) < 0.05


def test_pid_and_filters():
    p = ct.PIDParameters()
    p.kp = 4.0
    p.ki = 1.0
    p.kd = 1.5
    p.dt = 0.02
    pid = ct.PID(p)
    pid.set_setpoint(1.0)
    x = v = 0.0
    for _ in range(800):
        u = pid.compute(x, v)
        v += (u - 0.2 * v) * p.dt
        x += v * p.dt
    assert abs(x - 1.0) < 1e-2

    A = np.array([[1.0, 0.05], [-0.1, 0.98]])
    B = np.array([[0.0], [0.05]])
    C = np.array([[1.0, 0.0]])
    sskf = ct.SteadyStateKalmanFilter(
        A, B, C, np.eye(2) * 1e-3, np.eye(1) * 1e-2, np.array([0.5, 0.0])
    )
    sskf.predict(np.array([0.0]))
    est = sskf.update(np.array([0.2]))
    assert np.isfinite(est).all()


@pytest.mark.skipif(not ct.HAS_MUJOCO, reason="MuJoCo support not built")
def test_mujoco_cartpole_mpc():
    xml = """
    <mujoco>
      <option timestep="0.02"/>
      <worldbody>
        <body name="cart" pos="0 0 0">
          <joint name="slider" type="slide" axis="1 0 0"/>
          <geom type="box" size="0.15 0.1 0.05" mass="1.0"/>
          <body name="pole" pos="0 0 0">
            <joint name="hinge" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 0.5" size="0.03" mass="0.2"/>
          </body>
        </body>
      </worldbody>
      <actuator>
        <motor joint="slider" gear="10"/>
      </actuator>
    </mujoco>
    """
    mj = ct.MuJoCoDynamics.from_xml_string(xml)
    assert mj.nx == 4 and mj.nu == 1
    dyn = mj.as_discrete_dynamics()
    Q = np.diag([1.0, 15.0, 0.2, 1.0])
    R = np.array([[0.05]])
    cost = ct.CostModel.quadratic(Q, R, Q * 50.0)
    mpc = ct.MPC(dyn, cost, 30, mj.timestep)
    x = np.array([0.0, 0.25, 0.0, 0.0])
    for k in range(90):
        u0, _ = mpc.step(k * mj.timestep, x)
        x = dyn.evaluate(k * mj.timestep, x, u0)
    assert abs(x[1]) < 0.05


@pytest.mark.skipif(not ct.HAS_MUJOCO, reason="MuJoCo support not built")
def test_mujoco_freejoint_task_space_and_step_safety():
    xml = """
    <mujoco>
      <option timestep="0.02"/>
      <worldbody>
        <body name="base" pos="0 0 0.6">
          <freejoint name="root"/>
          <geom type="box" size="0.1 0.1 0.05" mass="1.2"/>
          <site name="ee" pos="0.1 0 -0.2" size="0.02"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="fz" joint="root" gear="0 0 1 0 0 0"/>
        <motor name="tx" joint="root" gear="0 0 0 1 0 0"/>
        <motor name="ty" joint="root" gear="0 0 0 0 1 0"/>
      </actuator>
    </mujoco>
    """
    mj = ct.MuJoCoDynamics.from_xml_string(xml)
    assert mj.nq == 7 and mj.nv == 6 and mj.nx == 13 and mj.nu == 3
    assert np.isclose(mj.total_mass, 1.2)
    sid = mj.site_id("ee")
    x = np.array([0.1, -0.1, 0.7, 0.9, 0.2, -0.1, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    p_s, J_s = mj.site_position_and_jacobian(x, sid)
    assert J_s.shape == (3, mj.nx)
    eps = 1e-6
    for i in range(mj.nq):
        xp = x.copy(); xp[i] += eps
        xm = x.copy(); xm[i] -= eps
        fd = (mj.site_position(xp[: mj.nq], sid) - mj.site_position(xm[: mj.nq], sid)) / (2 * eps)
        assert np.max(np.abs(J_s[:, i] - fd)) < 1e-6

    xn_bad = mj.step(0.0, np.full(mj.nx, np.nan), np.zeros(mj.nu))
    assert not np.all(np.isfinite(xn_bad))

    dyn = mj.as_discrete_dynamics()
    cost = ct.CostModel.composite(mj.nx, mj.nu)
    goal = np.array([0.1, 0.0, 0.4])
    cost.add_stage_term(mj.create_body_pose_cost(
        "base", np.zeros((3, 3)), np.eye(3) * 15.0,
        np.array([0.0, 0.0, 0.6]), np.eye(3), np.zeros((3, 3)), np.eye(3) * 40.0
    ))
    cost.add_stage_term(mj.create_site_position_cost("ee", np.eye(3) * 30.0, goal, np.eye(3) * 150.0))
    Q_v = np.zeros((mj.nx, mj.nx))
    Q_v[mj.nq :, mj.nq :] = np.eye(mj.nv) * 0.2
    u_hover = np.array([mj.total_mass * 9.81, 0.0, 0.0])
    cost.add_stage_term(ct.CostTerm.quadratic(Q_v, np.eye(mj.nu) * 0.01, np.zeros(mj.nx), u_hover))

    gnms = ct.GNMS(dyn, cost, 25, mj.timestep)
    x0 = np.array([0.0, 0.0, 0.75, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    gnms.set_initial_guess([x0.copy() for _ in range(26)], [u_hover.copy() for _ in range(25)])
    res, _ = gnms.solve(x0)
    assert res.converged

    # Verify introspection & ContactDetails bindings on a floor-contact model.
    rng = mj.actuator_ctrl_ranges()
    assert rng.shape == (mj.nu, 2) and np.all(np.isinf(rng))
    M_act = mj.actuator_moment_matrix(mj.qpos0())
    assert M_act.shape == (mj.nu, mj.nv)
    assert len(mj.body_names()) == 2 and mj.site_names() == ["ee"]
    A_nan, _ = mj.linearize(0.0, np.full(mj.nx, np.nan), np.zeros(mj.nu))
    assert not np.all(np.isfinite(A_nan))


def test_python_callback_validation_and_stubs():
    import pathlib
    import subprocess
    import sys

    pkg_dir = pathlib.Path(ct.__file__).parent
    ext_dir = pathlib.Path(ct._ct.__file__).parent
    assert (ext_dir / "_ct.pyi").exists()
    assert (pkg_dir / "py.typed").exists()
    assert ct.ILQR.__doc__
    assert ct.MPC.__doc__

    bad_dyn = ct.DiscreteDynamics.from_callable(
        2, 1, lambda t, x, u: np.array([1.0])  # wrong size: expected 2
    )
    with pytest.raises(ValueError):
        bad_dyn.evaluate(0.0, np.zeros(2), np.zeros(1))

    # Module-scope Python callbacks must be broken cleanly by GC without nanobind leaks.
    leak_script = (
        "import numpy as np, ct\n"
        "rk4 = ct.RK4Integrator.from_continuous(2, 1, lambda t, x, u: np.array([x[1], -x[0] + u[0]]))\n"
        "dyn = rk4.as_discrete_dynamics(0.05)\n"
        "cost = ct.CostModel.custom(2, 1, lambda t, x, u: float(np.sum(x*x)), lambda t, x: float(np.sum(x*x)))\n"
        "mpc = ct.MPC(dyn, cost, 10, 0.05)\n"
        "ekf = ct.ExtendedKalmanFilter(dyn, 1, lambda t, x: np.array([x[0]]), "
        "np.eye(2)*1e-3, np.eye(1)*1e-2, np.zeros(2), np.eye(2))\n"
    )
    proc = subprocess.run(
        [sys.executable, "-c", leak_script],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "leaked" not in proc.stderr


def test_trajectory_reference_analytic_cost_and_compile_ode():
    dt = 0.01
    rk4 = ct.compile_ode(
        2,
        1,
        body="dx[0] = x[1]; dx[1] = -9.81 * std::sin(x[0]) - 0.1 * x[1] + u[0];",
    )
    dyn = rk4.as_discrete_dynamics(dt, substeps=1)

    horizon = 25
    Q = np.diag([200.0, 20.0])
    R = np.diag([1e-3])
    Qf = Q * 5.0
    cost = ct.CostModel.quadratic(Q, R, Qf)
    x_refs = [np.array([0.4 * np.sin(0.2 * k * dt), 0.0]) for k in range(horizon + 1)]
    u_refs = [np.zeros(1) for _ in range(horizon)]
    cost.set_trajectory_reference(x_ref=x_refs, u_ref=u_refs)

    opts = ct.ILQROptions()
    opts.max_iterations = 20
    opts.cost_tolerance = 1e-6
    ilqr = ct.ILQR(dyn, cost, horizon, dt, opts)
    res, _ = ilqr.solve(x0=np.array([0.0, 0.0]), t0=0.0)
    assert res.converged
    assert len(ilqr.feedback_gains) == horizon

    # Updating references in-place on mpc.solver.cost_model works across MPC steps.
    mpc = ct.MPC(dyn, ct.CostModel.quadratic(Q, R, Qf), 15, dt, ct.MPC.default_options())
    x = np.array([0.0, 0.0])
    for k in range(10):
        xr = [np.array([0.3, 0.0]) for _ in range(16)]
        ur = [np.zeros(1) for _ in range(15)]
        mpc.solver.cost_model.set_trajectory_reference(x_ref=xr, u_ref=ur)
        u0, mres = mpc.step(t_now=k * dt, x_now=x)
        assert np.isfinite(u0).all()
        assert mres.iterations <= 15
        x = dyn.evaluate(k * dt, x, u0)

    # Analytic stage_quad_fn / terminal_quad_fn override on CostModel.custom.
    disc = ct.compile_discrete_dynamics(
        2,
        1,
        step_body="const double dt=0.05; x_next[0]=x[0]+dt*x[1]; x_next[1]=x[1]+dt*u[0];",
        lin_body=(
            "const double dt=0.05; "
            "A[0]=1.0; A[1]=0.0; A[2]=dt; A[3]=1.0; "
            "B[0]=0.0; B[1]=dt;"
        ),
    )
    assert disc.has_analytic_jacobian
    Qa = np.diag([50.0, 5.0])
    Ra = np.diag([0.1])
    Pa = np.zeros((1, 2))
    custom_analytic = ct.CostModel.custom(
        2,
        1,
        stage_fn=lambda t, x, u: float(0.5 * (x @ Qa @ x + u @ Ra @ u)),
        terminal_fn=lambda t, x: float(0.5 * (x @ (10.0 * Qa) @ x)),
        stage_quad_fn=lambda t, x, u: (Qa, Ra, Pa, Qa @ x, Ra @ u),
        terminal_quad_fn=lambda t, x: (10.0 * Qa, (10.0 * Qa) @ x),
    )
    ilqr_a = ct.ILQR(disc, custom_analytic, 20, 0.05)
    ares, _ = ilqr_a.solve(np.array([0.5, 0.0]))
    assert ares.converged
    assert np.linalg.norm(ilqr_a.x_trajectory[-1]) < 0.05

    # Continuous ODE + continuous Jacobian compiled together -> exact RK4 variational sensitivities.
    rk4_var = ct.compile_ode(
        2,
        1,
        body="dx[0] = x[1]; dx[1] = -9.81 * std::sin(x[0]) - 0.1 * x[1] + u[0];",
        lin_body=(
            "A[0] = 0.0; A[1] = -9.81 * std::cos(x[0]); "
            "A[2] = 1.0; A[3] = -0.1; "
            "B[0] = 0.0; B[1] = 1.0;"
        ),
    )
    assert rk4_var.has_analytic_jacobian
    dyn_var = rk4_var.as_discrete_dynamics(dt, substeps=2)
    assert dyn_var.has_analytic_jacobian
    A_var, B_var = dyn_var.linearize(0.0, np.array([0.4, -0.2]), np.array([0.5]))
    A_cen, B_cen = rk4.as_discrete_dynamics(dt, substeps=2, fd_scheme=ct.FiniteDiffScheme.Central).linearize(
        0.0, np.array([0.4, -0.2]), np.array([0.5])
    )
    assert np.max(np.abs(A_var - A_cen)) < 1e-9
    assert np.max(np.abs(B_var - B_cen)) < 1e-9


def test_semi_implicit_and_implicit_integrators():
    body = "dx[0] = x[1]; dx[1] = -200.0 * std::sin(x[0]) - 5.0 * x[1] + u[0];"
    lin_body = (
        "A[0] = 0.0; A[1] = -200.0 * std::cos(x[0]); A[2] = 1.0; A[3] = -5.0; "
        "B[0] = 0.0; B[1] = 1.0;"
    )

    sym_jit = ct.compile_ode(
        2, 1, body=body, lin_body=lin_body, integrator="semi_implicit", velocity_is_qdot=True
    )
    assert sym_jit.has_analytic_jacobian
    dyn_sym = sym_jit.as_discrete_dynamics(0.02, substeps=2)
    A_s, B_s = dyn_sym.linearize(0.0, np.array([0.3, -0.2]), np.array([1.0]))

    sym_py = ct.SemiImplicitEulerIntegrator.from_continuous(
        1, 1, 1,
        lambda t, x, u: np.array([x[1], -200.0 * np.sin(x[0]) - 5.0 * x[1] + u[0]]),
        velocity_is_qdot=True,
    )
    dyn_sym_fd = sym_py.as_discrete_dynamics(0.02, substeps=2, fd_scheme=ct.FiniteDiffScheme.Central)
    A_sf, B_sf = dyn_sym_fd.linearize(0.0, np.array([0.3, -0.2]), np.array([1.0]))
    assert np.max(np.abs(A_s - A_sf)) < 1e-8
    assert np.max(np.abs(B_s - B_sf)) < 1e-8

    imp_jit = ct.compile_ode(2, 1, body=body, lin_body=lin_body, integrator="implicit")
    assert imp_jit.has_analytic_jacobian
    dyn_imp = imp_jit.as_discrete_dynamics(0.05, substeps=1)
    cost = ct.CostModel.quadratic(np.diag([20.0, 2.0]), np.array([[0.05]]), np.diag([200.0, 20.0]))
    ilqr = ct.ILQR(dyn_imp, cost, 30, 0.05)
    res, _ = ilqr.solve(np.array([0.4, 0.0]))
    assert res.converged
    assert np.linalg.norm(ilqr.x_trajectory[-1]) < 0.05


def test_phase1_lti_switched_ode45_and_auto_jacobian():
    Ac = np.array([[0.0, 1.0], [0.0, 0.0]])
    Bc = np.array([[0.0], [1.0]])
    disc = ct.exact_discretize(Ac, Bc, 0.2)
    assert np.allclose(disc.A_d, [[1.0, 0.2], [0.0, 1.0]], atol=1e-12)
    assert np.allclose(disc.B_d, [[0.02], [0.2]], atol=1e-12)

    m0 = ct.DiscreteDynamics.from_continuous_lti(Ac, Bc, 0.1)
    m1 = ct.DiscreteDynamics.from_second_order(1, wn=2.0, zeta=0.2, dt=0.1)
    seq = ct.PhaseSequence(0)
    seq.add_switch(0.3, 1)
    sw = ct.DiscreteDynamics.from_switched(2, 1, [m0, m1], seq)
    A0, _ = sw.linearize(0.1, np.zeros(2), np.zeros(1))
    A1, _ = sw.linearize(0.3, np.zeros(2), np.zeros(1))
    assert not np.allclose(A0, A1)

    ode = ct.compile_ode(
        2,
        1,
        body="dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) + u[0];",
        auto_jacobian=True,
        integrator="rk4",
    )
    assert ode.has_analytic_jacobian
    rk_dyn = ode.as_discrete_dynamics(0.02)
    A_ad, B_ad = rk_dyn.linearize(0.0, np.array([0.4, -0.3]), np.array([1.2]))

    ode_fd = ct.compile_ode(
        2,
        1,
        body="dx[0] = x[1]; dx[1] = -9.81 * sin(x[0]) + u[0];",
        auto_jacobian=False,
        integrator="rk4",
    )
    A_fd, B_fd = ode_fd.as_discrete_dynamics(
        0.02, fd_scheme=ct.FiniteDiffScheme.Central
    ).linearize(0.0, np.array([0.4, -0.3]), np.array([1.2]))
    assert np.max(np.abs(A_ad - A_fd)) < 1e-8
    assert np.max(np.abs(B_ad - B_fd)) < 1e-8

    dd_ad = ct.compile_discrete_dynamics(
        2,
        1,
        step_body="x_next[0] = x[0] + 0.05 * x[1]; x_next[1] = x[1] + 0.05 * (u[0] * cos(x[0]) - x[0]);",
        auto_jacobian=True,
    )
    A_d, B_d = dd_ad.linearize(0.0, np.array([0.5, 0.2]), np.array([1.5]))
    assert np.isclose(B_d[1, 0], 0.05 * np.cos(0.5), atol=1e-12)

    ode45 = ct.ODE45Integrator.from_continuous(
        1, 1, lambda t, x, u: np.array([-2.0 * x[0] + u[0]])
    )
    opts = ct.ODE45Options()
    opts.abs_tol = 1e-10
    opts.rel_tol = 1e-9
    ode45.set_options(opts)
    x_end, ok = ode45.integrate(0.0, 1.5, np.array([2.0]), np.array([0.0]))
    assert ok
    assert np.isclose(x_end[0], 2.0 * np.exp(-3.0), atol=1e-7)

    _, stopped = ode45.integrate(
        0.0, 1.5, np.array([2.0]), np.array([0.0]), observer=lambda t, x: x[0] >= 1.0
    )
    assert not stopped


def test_phase2_time_varying_costs_dob_and_io(tmp_path):
    import json

    dyn = ct.DiscreteDynamics.from_second_order(1, wn=1.5, zeta=0.2, dt=0.05)
    Q = np.diag([15.0, 1.0])
    R = np.array([[0.05]])
    cost = ct.CostModel.composite(2, 1)
    cost.add_stage_term(
        ct.CostTerm.quadratic_time_varying(
            Q, R, lambda t: (np.array([np.sin(2.0 * np.pi * t), 0.0]), np.zeros(1))
        ),
        ct.TimeActivation.linear(0.0, 2.0, 0.5, 2.0),
    )
    cost.add_stage_term(
        ct.CostTerm.state_barrier(np.array([-1.5, -5.0]), np.array([1.5, 5.0]), weight=5.0),
        ct.TimeActivation.constant(),
    )
    cost.add_terminal_term(ct.CostTerm.quadratic(Q, R), ct.TimeActivation.constant())

    ilqr = ct.ILQR(dyn, cost, 30, 0.05)
    res, _ = ilqr.solve(np.zeros(2))
    assert res.converged

    dob = ct.DisturbanceObserver()
    dob.configure_linear(
        np.array([[0.9]]),
        np.array([[0.5]]),
        np.array([[1.0]]),
        np.array([[1e-4]]),
        np.array([[1e-2]]),
        np.array([[1e-4]]),
        np.zeros(1),
        np.zeros(1),
        np.eye(2),
    )
    x_true = 0.0
    for k in range(30):
        dob.predict(0.05 * k, np.array([0.2]))
        x_true = 0.9 * x_true + 0.5 * (0.2 + 0.5)
        dob.update(0.05 * (k + 1), np.array([x_true]))
    assert abs(dob.disturbance[0] - 0.5) < 0.03

    rec = ct.TrajectoryRecord()
    rec.time = [0.05 * k for k in range(31)]
    rec.x = ilqr.x_trajectory
    rec.u = ilqr.u_trajectory
    diag = ct.DiagnosticsRecord()
    diag.solver = "ILQR"
    diag.converged = res.converged
    diag.iterations = res.iterations
    diag.final_cost = res.final_cost

    csv_file = tmp_path / "traj.csv"
    json_file = tmp_path / "traj.json"
    ct.write_trajectory_csv(str(csv_file), rec)
    ct.write_trajectory_json(str(json_file), rec, diag)
    loaded = json.loads(json_file.read_text())
    assert loaded["diagnostics"]["solver"] == "ILQR"
    assert len(loaded["x"]) == 31
    assert "t,x0,x1,u0" in csv_file.read_text()


def test_phase3_fhdtlqr_constraints_and_gnms():
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    Q = np.eye(2)
    R = np.array([[0.25]])
    Qf = 2.0 * np.eye(2)

    fh = ct.FHDTLQR(2, 1)
    res_fh = fh.solve(A, B, Q, R, Qf, 0.0, 10.0, 200)
    assert res_fh.converged
    care_res = ct.lqr(A, B, Q, R)
    assert np.max(np.abs(res_fh.K[0] - care_res.K)) < 1e-5

    res_tv = fh.solve_tv(
        2, 1, lambda t: (A, B, Q * (1.0 + 0.1 * t), R, np.zeros((2, 1))), Qf, 0.0, 1.0, 40
    )
    assert res_tv.converged
    assert np.allclose(res_tv.P[-1], Qf, atol=1e-12)

    dyn = ct.DiscreteDynamics.from_second_order(1, wn=1.5, zeta=0.2, dt=0.05)
    cost = ct.CostModel.quadratic(Q, R * 0.2, Qf * 2.0)

    ilqr = ct.ILQR(dyn, cost, 30, 0.05)
    goal = np.array([0.4, 0.0])
    ilqr.add_terminal_constraint(2, lambda t, x: x, goal, goal)
    opts = ct.ILQROptions()
    opts.max_iterations = 60
    opts.constraint_tolerance = 1e-3
    ilqr.set_options(opts)
    r_con, _ = ilqr.solve(np.array([1.0, 0.0]))
    assert r_con.converged
    assert np.linalg.norm(ilqr.x_trajectory[-1] - goal) < 1e-2

    gnms = ct.GNMS(dyn, cost, 25, 0.05)
    gnms.set_initial_guess([np.array([2.5, -1.5])] * 26, [np.array([1.0])] * 25)
    r_gnms, pol_gnms = gnms.solve(np.array([1.0, 0.0]))
    assert r_gnms.converged
    assert r_gnms.initial_defect_l1 > 1.0
    assert r_gnms.final_defect_l1 < 1e-9
    assert r_gnms.iterations == 1
    assert np.all(np.isfinite(pol_gnms.evaluate(0.0, np.array([1.0, 0.0]))))


def test_phase4_sparse_dms_solver():
    assert ct.DmsSolver.has_ipopt_support() == ct.HAS_IPOPT
    if not ct.HAS_IPOPT:
        return

    dyn = ct.DiscreteDynamics.from_second_order(1, wn=2.0, zeta=0.2, dt=0.05)
    Q = np.eye(2) * 10.0
    R = np.array([[0.1]])
    Qf = np.eye(2) * 20.0
    cost = ct.CostModel.quadratic(Q, R, Qf)

    dms = ct.DmsSolver(dyn, cost, 25, 0.05)
    res, _ = dms.solve(np.array([1.0, -0.4]))
    assert res.converged
    assert res.max_defect_norm < 1e-9

    ilqr = ct.ILQR(dyn, cost, 25, 0.05)
    r_ilqr, _ = ilqr.solve(np.array([1.0, -0.4]))
    assert np.isclose(res.final_cost, r_ilqr.final_cost, atol=1e-7)

    # Terminal constraint with sparse DMS
    goal = np.array([0.4, 0.0])
    dms.add_terminal_constraint(2, lambda t, x: x, goal, goal)
    res_c, _ = dms.solve(np.array([0.0, 0.0]))
    assert res_c.converged
    assert np.linalg.norm(dms.x_trajectory[-1] - goal) < 1e-6


def test_gnms_multithreaded_python_callback_gil_and_composite_ref_guard():
    import pytest

    dyn = ct.DiscreteDynamics.from_second_order(1, wn=1.5, zeta=0.2, dt=0.05)
    cost = ct.CostModel.composite(2, 1)
    Q = np.eye(2) * 10.0
    R = np.array([[0.1]])
    cost.add_stage_term(
        ct.CostTerm.quadratic_time_varying(
            Q, R, lambda t: (np.array([np.sin(t), np.cos(t)]), np.zeros(1))
        ),
        ct.TimeActivation.constant(),
    )
    cost.add_terminal_term(ct.CostTerm.quadratic(Q * 2.0, R), ct.TimeActivation.constant())

    with pytest.raises(RuntimeError):
        cost.set_reference(np.zeros(2), np.zeros(1))

    opts = ct.GNMSOptions()
    opts.num_threads = 4
    gnms = ct.GNMS(dyn, cost, 20, 0.05, opts)
    res, _ = gnms.solve(np.zeros(2))
    assert res.converged
    assert res.final_defect_l1 < 1e-9


def test_gnms_funnel_control_barrier_and_gnms_mpc():
    dt = 0.04
    rk4 = ct.RK4Integrator.from_continuous(
        2, 1, lambda t, x, u: np.array([x[1], -9.81 * np.sin(x[0]) - 0.1 * x[1] + u[0]])
    )
    dyn = rk4.as_discrete_dynamics(dt, 2)
    cost = ct.CostModel.composite(2, 1)
    Q = np.diag([15.0, 1.5])
    R = np.array([[0.05]])
    Qf = np.diag([30.0, 3.0])
    cost.add_stage_term(ct.CostTerm.quadratic(Q, R, Qf=Qf))
    cost.add_terminal_term(ct.CostTerm.quadratic(Q, R, Qf=Qf))
    cost.add_stage_term(
        ct.CostTerm.control_barrier(np.array([-7.0]), np.array([7.0]), weight=5.0, margin=0.5, softness=0.25)
    )

    for use_globalization in (False, True):
        opts = ct.GNMSOptions.mpc()
        if use_globalization:
            opts.globalization = ct.GNMSGlobalizationMode.FUNNEL
            opts.max_iterations = 4
            opts.max_soc_steps = 1
            opts.line_search_max_evals = 4
        opts.dx_trust_radius = 0.8
        opts.qp_backend = (
            ct.LQOCBackend.HPIPM
            if ct.LQOCSolver.has_hpipm_support()
            else ct.LQOCBackend.BoxRiccati
        )
        mpc = ct.GnmsMPC(dyn, cost, 25, dt, opts)
        mpc.set_input_bounds(np.array([-12.0]), np.array([12.0]))
        x = np.array([1.1, 0.0])
        is_rti = opts.globalization == ct.GNMSGlobalizationMode.NONE
        for k in range(60):
            t_now = k * dt
            if is_rti:
                mpc.prepare(t_now)
                u0 = mpc.feedback(x)
            else:
                u0, _ = mpc.step(t_now, x)
            assert abs(u0[0]) <= 12.0 + 1e-8
            x = dyn.evaluate(t_now, x, u0)
        assert np.linalg.norm(x) < 0.1


def test_box_riccati_and_hpipm_warm_start_ilqr_and_gnms():
    dt = 0.04
    rk4 = ct.RK4Integrator.from_continuous(
        2, 1, lambda t, x, u: np.array([x[1], -9.81 * np.sin(x[0]) - 0.1 * x[1] + u[0]])
    )
    dyn = rk4.as_discrete_dynamics(dt, 2)
    Q = np.diag([15.0, 1.5])
    R = np.array([[0.05]])
    Qf = np.diag([30.0, 3.0])
    cost = ct.CostModel.quadratic(Q, R, Qf)
    x0 = np.array([1.1, 0.0])
    u_lb = np.array([-7.0])
    u_ub = np.array([7.0])

    backends = [ct.LQOCBackend.BoxRiccati]
    if ct.LQOCSolver.has_hpipm_support():
        backends.append(ct.LQOCBackend.HPIPM)
    ref_cost = None
    for backend in backends:
        i_opts = ct.SolverOptions.offline()
        i_opts.qp_backend = backend
        i_opts.qp_warm_start = True
        ilqr = ct.ILQR(dyn, cost, 30, dt, i_opts)
        ilqr.set_input_bounds(u_lb, u_ub)
        ri, _ = ilqr.solve(x0)
        assert ri.converged

        g_opts = ct.SolverOptions.offline()
        g_opts.qp_backend = backend
        g_opts.qp_warm_start = True
        gnms = ct.GNMS(dyn, cost, 30, dt, g_opts)
        gnms.set_input_bounds(u_lb, u_ub)
        rg, _ = gnms.solve(x0)
        assert rg.converged
        assert rg.final_defect_l1 < 1e-6

        if ref_cost is None:
            ref_cost = ri.final_cost
        assert abs(ri.final_cost - ref_cost) < 1e-4
        assert abs(rg.final_cost - ref_cost) < 1e-4


def test_task_space_pose_cost():
    def pose_fn(x):
        c, s = np.cos(x[0]), np.sin(x[0])
        p = np.array([c, s, x[1]])
        R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        J_pos = np.array([[-s, 0.0], [c, 0.0], [0.0, 1.0]])
        J_rot = np.array([[0.0, 0.0], [0.0, 0.0], [1.0, 0.0]])
        return p, R, J_pos, J_rot

    term = ct.CostTerm.task_space_pose(
        2, 1, pose_fn, np.eye(3) * 10.0, np.eye(3) * 5.0,
        np.array([0.0, 1.0, 0.2]), np.eye(3),
    )
    x = np.array([0.4, -0.1])
    u = np.array([0.0])
    c0 = term.evaluate_stage(0.0, x, u)
    assert c0 > 0.0
    tv = ct.CostTerm.task_space_pose_time_varying(
        2, 1, pose_fn, np.eye(3), np.eye(3),
        lambda t: (np.array([np.cos(t), np.sin(t), 0.0]), np.array([[np.cos(t), -np.sin(t), 0.0], [np.sin(t), np.cos(t), 0.0], [0.0, 0.0, 1.0]])),
    )
    assert tv.evaluate_stage(0.4, np.array([0.4, 0.0]), u) < 1e-12


def test_pinocchio_arm_ilqr():
    if not ct.HAS_PINOCCHIO:
        pytest.skip("Pinocchio support not compiled in")
    urdf = '''<robot name="arm2">
      <link name="base"><inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
      <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/><origin xyz="0 0 0.5"/><axis xyz="0 1 0"/><limit lower="-3.14" upper="3.14" effort="50" velocity="10"/></joint>
      <link name="l1"><inertial><origin xyz="0 0 0.25"/><mass value="1"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.01"/></inertial></link>
      <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/><origin xyz="0 0 0.5"/><axis xyz="0 1 0"/><limit lower="-3.14" upper="3.14" effort="50" velocity="10"/></joint>
      <link name="l2"><inertial><origin xyz="0 0 0.25"/><mass value="1"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.01"/></inertial></link>
      <joint name="ee_j" type="fixed"><parent link="l2"/><child link="ee"/><origin xyz="0 0 0.5"/></joint>
      <link name="ee"/>
    </robot>'''
    pin = ct.PinocchioDynamics.from_urdf_string(urdf)
    assert pin.nx == 4 and pin.nu == 2
    dyn = pin.as_discrete_dynamics(0.02, 1)
    p_ref = np.array([0.55, 0.0, 1.1])
    cost = ct.CostModel.composite(4, 2)
    cost.add_stage_term(pin.create_task_space_position_cost("ee", np.eye(3) * 15.0, p_ref, np.eye(3) * 80.0))
    cost.add_terminal_term(pin.create_task_space_position_cost("ee", np.eye(3) * 15.0, p_ref, np.eye(3) * 80.0))
    reg = ct.CostTerm.quadratic(np.eye(4) * 1e-2, np.eye(2) * 1e-3, Qf=np.eye(4) * 0.2)
    cost.add_stage_term(reg)
    cost.add_terminal_term(reg)
    gnms = ct.GNMS(dyn, cost, 40, 0.02, ct.GNMSOptions.offline())
    res, _ = gnms.solve(np.array([0.2, -0.3, 0.0, 0.0]))
    assert res.converged
    assert res.final_defect_l1 < 1e-6
    for name in ("pendulum", "double_pendulum", "quadrotor", "quadrotor_with_load", "panda", "anymal_c", "humanoid_dual_arm"):
        assert name in ct.models.list_models()
        assert ct.models.urdf_path(name).endswith(".urdf")
        assert ct.models.mjcf_path(name).endswith(".xml")


def test_geometry_and_quantization():
    qn = ct.QuantizationNoise(0.25, 0.0, ct.QuantizationMethod.Floor, 2)
    assert np.isclose(qn.apply(0.30, 0), 0.25)
    assert np.isclose(qn.apply(0.20, 0), 0.25)
    v = qn.apply_vector(np.array([0.1, 0.6]))
    assert np.allclose(v, [0.0, 0.5])

    pts = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 1.0], [0.0, 1.0, 2.0], [1.0, 1.0, 3.0]])
    plane, rms = ct.PlaneEstimator.estimate(pts)
    assert rms < 1e-12
    assert np.isclose(plane.distance(np.array([2.0, -1.0, 0.0])), 0.0, atol=1e-12)
    assert np.isclose(plane.solve_z(0.5, 0.5), 1.5, atol=1e-12)

    ell = ct.Ellipsoid.from_radii(np.array([1.0, 0.0, 0.0]), np.array([0.5, 0.25, 0.5]))
    assert ell.is_inside(np.array([1.0, 0.0, 0.0]))
    assert not ell.is_inside(np.array([1.6, 0.0, 0.0]))
    g = ell.gradient(np.array([1.2, 0.1, 0.0]))
    assert np.allclose(g, [1.6, 3.2, 0.0])


def test_bundled_ct_solve_cli():
    import json
    import subprocess
    from ct._cli import bundled_binary

    binary = bundled_binary()
    assert binary.is_file(), f"missing bundled ct-solve binary at {binary}"
    proc = subprocess.run(
        [str(binary), "--mode", "dlqr"],
        input=json.dumps({
            "A": [[1.0, 0.1], [0.0, 1.0]],
            "B": [[0.005], [0.1]],
            "Q": [[1.0, 0.0], [0.0, 1.0]],
            "R": [[0.1]],
        }),
        text=True,
        capture_output=True,
        check=True,
    )
    out = json.loads(proc.stdout)
    assert out["converged"] is True
    assert len(out["K"]) == 1 and len(out["K"][0]) == 2


def test_issue226_critical_python_keepalive_options_and_mt_exceptions():
    import gc

    dyn = ct.DiscreteDynamics.from_second_order(1, wn=1.0, zeta=0.1, dt=0.05)
    cost = ct.CostModel.quadratic(np.eye(2), np.array([[0.1]]), np.eye(2))
    mpc = ct.GnmsMPC(dyn, cost, 10, 0.05)

    # 8: Callbacks registered through reference_internal solver/cost_model must
    # stay alive after temporary wrapper GC.
    mpc.solver.add_path_constraint(
        1, lambda t, x, u: np.array([x[0]]), np.array([-5.0]), np.array([5.0])
    )
    mpc.solver.cost_model.add_stage_term(
        ct.CostTerm.quadratic_time_varying(
            np.eye(2) * 0.1,
            np.array([[0.01]]),
            lambda t: (np.zeros(2), np.zeros(1)),
        )
    )
    gc.collect()
    u0, res = mpc.step(0.0, np.array([0.5, 0.0]))
    assert np.all(np.isfinite(u0))

    # 91: clear_constraints / clear_terms drop tagged keepalive entries.
    assert len(mpc._ct_keepalive) >= 2
    mpc.solver.clear_constraints()
    mpc.solver.cost_model.clear_terms()
    gc.collect()
    assert len(mpc._ct_keepalive) == 0

    # 10: solver.options returns a copy so mutating it cannot bypass set_options.
    gnms = ct.GNMS(dyn, cost, 10, 0.05)
    gnms.options.num_threads = 4
    assert gnms.options.num_threads == 1
    gnms.solve(np.array([0.5, 0.0]))

    # 9: Exception inside multi-threaded GNMS worker propagates cleanly (no SIGABRT).
    def failing_step(t, x, u):
        if x[0] > 100.0:
            raise ValueError("worker_boom")
        return x

    bad_dyn = ct.DiscreteDynamics.from_callable(
        2, 1, failing_step,
        linearize_fn=lambda t, x, u: (np.eye(2), np.zeros((2, 1))),
    )
    opts = ct.GNMSOptions()
    opts.num_threads = 3
    gnms_mt = ct.GNMS(bad_dyn, cost, 8, 0.05, opts)
    x_init = [np.array([200.0 if k == 6 else 0.0, 0.0]) for k in range(9)]
    gnms_mt.set_initial_guess(x_init, [np.zeros(1) for _ in range(8)])
    with pytest.raises(ValueError, match="worker_boom"):
        gnms_mt.solve(np.zeros(2))


def test_issue226_python_bindings_jit_filters_and_lqoc():
    # #42: Filter getters return detached copies (cannot mutate internal buffers or alias after reconfigure).
    dyn = ct.DiscreteDynamics.from_lti(np.eye(2), np.array([[0.1], [0.05]]))
    ekf = ct.ExtendedKalmanFilter(
        dyn, 1, lambda t, x: x[:1], np.eye(2) * 0.01, np.array([[0.05]]),
        np.array([1.0, 2.0]), np.eye(2)
    )
    s0 = ekf.state
    s0[0] = -999.0
    assert ekf.state[0] == pytest.approx(1.0)
    ekf.predict(0.0, np.array([0.0]))
    assert ekf.state[0] == pytest.approx(1.0)

    dob = ct.DisturbanceObserver()
    dob.configure_linear(
        np.eye(2), np.array([[0.1], [0.0]]), np.eye(2),
        np.eye(2) * 0.01, np.array([[0.05]]), np.eye(2) * 0.01,
        np.array([1.0, 2.0]), np.array([0.5]), np.eye(3)
    )
    s_dob = dob.state
    d_dob = dob.disturbance
    aug_dob = dob.augmented_state
    cov_dob = dob.covariance
    s_dob[:] = 123.0
    assert dob.state[0] == pytest.approx(1.0)
    # Reconfigure to larger dims -> old views stay independent and valid.
    dob.configure_linear(
        np.eye(3), np.array([[0.1], [0.0], [0.0]]), np.eye(3),
        np.eye(3) * 0.01, np.array([[0.05]]), np.eye(3) * 0.01,
        np.zeros(3), np.zeros(1), np.eye(4)
    )
    assert s_dob.shape == (2,)
    assert d_dob.shape == (1,)
    assert aug_dob.shape == (3,)
    assert cov_dob.shape == (3, 3)

    # #43: Observer truthiness ValueError (e.g. numpy array bool) propagates instead of SystemError.
    rk4 = ct.RK4Integrator.from_continuous(2, 1, lambda t, x, u: np.array([x[1], u[0]]))
    with pytest.raises(ValueError, match="truth value"):
        rk4.step_with_observer(0.0, 0.1, np.array([0.5, 0.0]), np.zeros(1), 2, lambda t, x: x >= 0.0)

    ode45 = ct.ODE45Integrator.from_continuous(2, 1, lambda t, x, u: np.array([x[1], u[0]]))
    with pytest.raises(ValueError, match="truth value"):
        ode45.integrate(0.0, 0.1, np.array([0.5, 0.0]), np.zeros(1), lambda t, x: x >= 0.0)

    # #44 / #45: jit.compile_ode auto_jacobian handles mixed comparisons, pow, atan2, zero-grad without NaN.
    from ct.jit import compile_ode
    import os
    import stat

    jit_int = compile_ode(
        2, 1,
        """
        auto s = (x[0] > 0.0) ? x[0] : 0.5 * x[0];
        auto a = atan2(s, 1.0) + atan2(1.0, s + 2.0);
        auto p = pow(2.0, x[1]) + pow(x[0], 0.0);
        dx[0] = a + p;
        dx[1] = x[0] / 1e200 + u[0];
        """,
        auto_jacobian=True,
    )
    jit_dyn = jit_int.as_discrete_dynamics(0.05)
    A, B = jit_dyn.linearize(0.0, np.array([1.0, 0.2]), np.array([0.3]))
    assert np.all(np.isfinite(A))
    assert np.all(np.isfinite(B))
    # Verify JIT cache dir uses private 0700 permissions (#45).
    cache_env = os.environ.get("CT_JIT_CACHE_DIR")
    cache_dir = cache_env if cache_env else os.path.join(
        os.environ.get("XDG_CACHE_HOME", os.path.join(os.path.expanduser("~"), ".cache")),
        "control_toolbox", "jit",
    )
    st = os.lstat(cache_dir)
    assert not stat.S_ISLNK(st.st_mode)
    assert (st.st_mode & 0o077) == 0

    # #79: LQOCProblem exposes C/D/d_lb/d_ub/dims/setters and LQOCSolution.lam.
    prob = ct.LQOCProblem()
    prob.resize(2, 1, 2, 1)
    assert prob.nx == 2 and prob.nu == 1 and prob.horizon == 2 and prob.ng == 1
    for k in range(2):
        prob.set_Q(k, np.eye(2))
        prob.set_R(k, np.array([[1.0]]))
        prob.set_A(k, np.eye(2))
        prob.set_B(k, np.array([[0.1], [0.2]]))
    prob.set_Q(2, np.eye(2))
    prob.set_general_constraint(0, np.array([[1.0, 0.0]]), np.zeros((1, 1)), np.array([-1.0]), np.array([1.0]))
    assert len(prob.C) == 3 and len(prob.D) == 3
    solver = ct.LQOCSolver()
    if ct.LQOCSolver.has_hpipm_support():
        o = ct.LQOCOptions()
        o.backend = ct.LQOCBackend.HPIPM
        solver.set_options(o)
        prob.q = [np.array([1.0, 0.0])] * 3
        ok, sol = solver.solve(prob)
        assert ok and len(sol.lam) == 3

    # #80: ContactParams.custom_terrain works from Python and survives Pinocchio copy.
    if ct.HAS_PINOCCHIO:
        cp = ct.ContactParams()
        cp.terrain = ct.TerrainKind.Custom
        cp.custom_terrain = lambda x, y: (0.25 + 0.1 * x, 0.1, 0.0)
        samp = cp.sample_terrain(2.0, 0.0)
        assert samp.height == pytest.approx(0.45)
        assert samp.slope_x == pytest.approx(0.1)

    # #78: DmsSolver.solve propagates Python callback exceptions cleanly if IPOPT present.
    if ct.DmsSolver.has_ipopt_support():
        def bad_stage(t, x, u):
            raise RuntimeError("py_dms_boom")
        dms_dyn = ct.DiscreteDynamics.from_lti(np.eye(1), np.array([[0.1]]))
        dms_cost = ct.CostModel.custom(1, 1, bad_stage, lambda t, x: float(x[0] ** 2))
        dms = ct.DmsSolver(dms_dyn, dms_cost, 3, 0.1)
        with pytest.raises(RuntimeError, match="py_dms_boom"):
            dms.solve(np.array([1.0]))


def test_feedforward_and_generic_gravity_comp():
    # Generic state-dependent feedforward term without any rigid-body engine
    ff = ct.CostTerm.feedforward_control(
        2, 1, np.array([[2.0]]),
        lambda t, x: (np.array([np.sin(x[0])]), np.array([[np.cos(x[0]), 0.0]])),
        use_state_jacobian=True,
    )
    assert ff.evaluate_stage(0.0, np.array([0.5, 0.0]), np.array([np.sin(0.5)])) < 1e-12

    # Multi-robot gravity comp verification: double_pendulum (fixed) and anymal_c (floating)
    if ct.HAS_PINOCCHIO:
        dp = ct.PinocchioDynamics.from_urdf(ct.models.urdf_path("double_pendulum"))
        q_dp = np.array([0.6, -0.4])
        g_dp = dp.gravity_torque(q_dp)
        assert np.max(np.abs(dp.evaluate(0.0, np.concatenate([q_dp, [0.0, 0.0]]), g_dp))) < 1e-10
        dp_cost = dp.create_gravity_comp_cost(np.eye(dp.nu) * 0.5, include_jacobian=True)
        assert dp_cost.evaluate_stage(0.0, np.concatenate([q_dp, [0.0, 0.0]]), g_dp) < 1e-12

        any_pin = ct.PinocchioDynamics.from_urdf(ct.models.urdf_path("anymal_c"), floating_base=True)
        q_any = any_pin.neutral_configuration()
        g_any = any_pin.gravity_torque(q_any)
        assert g_any.shape == (any_pin.nu,)
        any_cost = any_pin.create_gravity_comp_cost(np.eye(any_pin.nu), include_jacobian=True)
        assert any_cost.evaluate_stage(0.0, any_pin.neutral_state(), g_any) < 1e-12


def test_ilqr_multithreaded_and_closed_loop_warmstart():
    dt = 0.04
    horizon = 60

    # Upright inverted pendulum (open-loop unstable: exp(sqrt(9.81) * 2.4) > 1800)
    ode = ct.compile_ode(
        2,
        1,
        body="dx[0] = x[1]; dx[1] = 9.81 * sin(x[0]) - 0.05 * x[1] + u[0];",
        auto_jacobian=True,
    )
    dyn = ode.as_discrete_dynamics(dt, substeps=2)
    Q = np.diag([15.0, 1.5])
    R = np.array([[0.05]])
    Qf = np.diag([40.0, 4.0])
    cost = ct.CostModel.quadratic(Q, R, Qf)

    opts_bad = ct.ILQROptions()
    opts_bad.num_threads = 0
    with pytest.raises(ValueError):
        ct.ILQR(dyn, cost, horizon, dt, opts_bad)

    opts1 = ct.ILQROptions()
    opts1.num_threads = 1
    opts4 = ct.ILQROptions()
    opts4.num_threads = 4
    assert opts4.num_threads == 4

    s1 = ct.ILQR(dyn, cost, horizon, dt, opts1)
    s4 = ct.ILQR(dyn, cost, horizon, dt, opts4)
    x0 = np.array([0.12, 0.0])
    r1, _ = s1.solve(x0)
    r4, _ = s4.solve(x0)
    assert r1.converged and r4.converged
    assert r1.iterations == r4.iterations
    assert np.isclose(r1.final_cost, r4.final_cost, atol=1e-11)
    assert np.max(np.abs(np.array(s1.x_trajectory) - np.array(s4.x_trajectory))) < 1e-10
    assert np.max(np.abs(np.array(s1.u_trajectory) - np.array(s4.u_trajectory))) < 1e-10

    # Shifted closed-loop warm start vs open-loop initial guess under state perturbation
    x_shift_ref = np.array(s4.x_trajectory[1])
    s4.shift_warm_start(1)
    u_shifted_only = [u.copy() for u in s4.u_trajectory]
    x_pert = x_shift_ref + np.array([0.25, -0.30])

    opts_one = ct.ILQROptions()
    opts_one.max_iterations = 1
    opts_one.num_threads = 4
    s4.set_options(opts_one)
    res_cl, _ = s4.solve(x_pert, t0=dt)
    assert res_cl.initial_cost < 15.0
    assert np.linalg.norm(s4.x_trajectory[-1]) < 0.05

    s_ol = ct.ILQR(dyn, cost, horizon, dt, opts_one)
    s_ol.set_initial_guess(u_shifted_only)
    res_ol, _ = s_ol.solve(x_pert, t0=dt)
    assert res_ol.initial_cost > 100.0 * res_cl.initial_cost

    # Multi-threaded MPC stabilizes perturbed unstable inverted pendulum
    mpc_opts = ct.ILQROptions()
    mpc_opts.max_iterations = 3
    mpc_opts.num_threads = 4
    mpc = ct.MPC(dyn, cost, horizon, dt, mpc_opts)
    mpc.set_input_bounds(np.array([-15.0]), np.array([15.0]))
    x = x0.copy()
    for step in range(60):
        if step in (10, 22):
            x = x + np.array([0.22, -0.25])
        u0, res_m = mpc.step(step * dt, x)
        assert np.isfinite(res_m.final_cost)
        x = dyn.evaluate(step * dt, x, u0)
    assert np.linalg.norm(x) < 0.05

    # Multi-threaded ILQR with Python callback cost verifies GIL safety & exception propagation
    seen_tids = set()
    tid_lock = threading.Lock()

    def ref_cb(_t):
        with tid_lock:
            seen_tids.add(threading.get_ident())
        return np.zeros(2), np.zeros(1)

    py_cost = ct.CostModel.composite(2, 1)
    py_cost.add_stage_term(ct.CostTerm.quadratic_time_varying(Q, R, ref_cb))
    py_cost.add_terminal_term(ct.CostTerm.quadratic(Q, R, Qf=Qf))
    s_py = ct.ILQR(dyn, py_cost, 16, dt, opts4)
    r_py, _ = s_py.solve(np.array([0.1, 0.0]))
    assert r_py.converged
    assert len(seen_tids) > 1

    def failing_step(t, x, u):
        if t > 0.25:
            raise ValueError("ilqr_py_worker_boom")
        return x

    bad_dyn = ct.DiscreteDynamics.from_callable(
        2, 1, failing_step,
        linearize_fn=lambda t, x, u: (_ for _ in ()).throw(ValueError("ilqr_py_worker_boom")) if t > 0.2 else (np.eye(2), np.zeros((2, 1))),
    )
    s_err = ct.ILQR(bad_dyn, cost, 10, 0.05, opts4)
    with pytest.raises(ValueError, match="ilqr_py_worker_boom"):
        s_err.solve(np.zeros(2))


def test_soft_x_bounds_and_infeasible_qp_recovery():
    solver = ct.LQOCSolver()
    if not solver.has_hpipm_support():
        pytest.skip("HPIPM not compiled")
    # Construct an infeasible hard state-box QP (A=I, B=[0;0.1], u in [-1,1], dx[1] >= 5.0)
    prob = ct.LQOCProblem()
    prob.resize(2, 1, 4)
    prob.A = [np.eye(2) for _ in range(4)]
    prob.B = [np.array([[0.0], [0.1]]) for _ in range(4)]
    prob.Q = [np.eye(2) for _ in range(5)]
    prob.R = [np.array([[0.1]]) for _ in range(4)]
    prob.du_lb = [np.array([-1.0]) for _ in range(4)]
    prob.du_ub = [np.array([1.0]) for _ in range(4)]
    prob.dx_lb = [np.array([-10.0, 5.0]) for _ in range(5)]
    prob.dx_ub = [np.array([10.0, 10.0]) for _ in range(5)]
    prob.has_u_bounds = True
    prob.has_x_bounds = True

    opts_hard = ct.LQOCOptions()
    opts_hard.backend = ct.LQOCBackend.HPIPM
    opts_hard.soft_x_bounds = False
    solver.set_options(opts_hard)
    ok_hard, _ = solver.solve(prob)
    assert ok_hard is False

    opts_soft = ct.LQOCOptions()
    opts_soft.backend = ct.LQOCBackend.HPIPM
    opts_soft.soft_x_bounds = True
    solver.set_options(opts_soft)
    ok_soft, sol_soft = solver.solve(prob)
    assert ok_soft is True
    assert abs(float(sol_soft.du[0][0]) - 1.0) < 1e-3

    # Verify unified SolverOptions presets, aliases, derived scenarios & fluent modifiers
    assert ct.ILQROptions is ct.SolverOptions
    assert ct.GNMSOptions is ct.SolverOptions
    assert ct.SolverOptions().qp_fixed_budget is False
    assert ct.SolverOptions.offline().qp_fixed_budget is False
    assert ct.SolverOptions.mpc().soft_x_bounds is True
    assert ct.SolverOptions.mpc().qp_fixed_budget is True
    assert ct.MPC.default_options().soft_x_bounds is True
    assert ct.MPC.default_options().qp_fixed_budget is True
    assert ct.GnmsMPC.default_options().qp_fixed_budget is True
    assert ct.GnmsMPC.default_options().max_iterations == ct.MPC.default_options().max_iterations

    glob_opts = ct.SolverOptions.mpc_globalized()
    assert glob_opts.max_iterations == 5
    assert glob_opts.globalization == ct.GlobalizationMode.FUNNEL
    assert glob_opts.qp_fixed_budget is True

    box_opts = ct.SolverOptions.mpc_box()
    assert box_opts.qp_backend == ct.LQOCBackend.BoxRiccati
    assert box_opts.soft_x_bounds is False
    assert box_opts.qp_fixed_budget is True

    mod_opts = (
        ct.SolverOptions.mpc()
        .with_max_iterations(4)
        .with_num_threads(2)
        .with_qp_budget(False, 40, 1e-6)
    )
    assert mod_opts.max_iterations == 4
    assert mod_opts.num_threads == 2
    assert mod_opts.qp_fixed_budget is False
    assert mod_opts.qp_max_iterations == 40

    lqoc_opts = ct.LQOCOptions()
    assert lqoc_opts.fixed_budget is False
    lqoc_opts.fixed_budget = True
    assert lqoc_opts.fixed_budget is True


def test_sparse_state_bounds_mpc():
    if not ct.LQOCSolver.has_hpipm_support():
        pytest.skip("HPIPM not compiled")
    nx, nu, horizon, dt = 6, 2, 12, 0.04

    def step_fn(t, x, u):
        xn = x.copy()
        xn[0] += dt * x[1] + 0.02 * dt * u[0]
        xn[1] += dt * (-0.3 * np.sin(x[0]) - 0.1 * x[1] + u[0])
        xn[2] += dt * x[3]
        xn[3] += dt * (-0.2 * x[2] - 0.1 * x[3] + u[1])
        xn[4] += dt * (0.2 * x[5] - 0.1 * x[4])
        xn[5] += dt * (-0.1 * x[5] + 0.5 * u[1])
        return xn

    dyn = ct.DiscreteDynamics.from_callable(nx, nu, step_fn)
    cost = ct.CostModel.quadratic(
        Q=np.eye(nx) * 2.0,
        R=np.eye(nu) * 0.1,
        Qf=np.eye(nx) * 5.0,
    )
    mpc = ct.GnmsMPC(dyn, cost, horizon, dt, ct.SolverOptions.mpc())
    mpc.solver.set_input_bounds(np.array([-1.5, -1.5]), np.array([1.5, 1.5]))
    # Only constrain 2 of 6 state coordinates; leave remaining 4 infinite.
    mpc.solver.set_state_bounds(
        np.array([-0.4, -np.inf, -np.inf, -np.inf, -np.inf, -0.5]),
        np.array([0.4, np.inf, np.inf, np.inf, np.inf, 0.5]),
    )

    x = np.array([0.5, 0.0, -0.2, 0.0, 0.1, 0.0])
    mpc.reset_trajectory(x, [np.zeros(nu)] * horizon, 0.0)
    for k in range(8):
        u, res = mpc.step(k * dt, x)
        assert np.isfinite(res.final_cost)
        assert np.all(np.abs(u) <= 1.5 + 1e-9)
        x = step_fn(k * dt, x, u)


def test_mpc_and_gnms_split_rti_parity():
    dt, horizon = 0.04, 12
    rk4 = ct.RK4Integrator.from_continuous(
        2, 1, lambda t, x, u: np.array([x[1], -9.81 * np.sin(x[0]) - 0.1 * x[1] + u[0]])
    )
    dyn = rk4.as_discrete_dynamics(dt, 2)
    cost = ct.CostModel.quadratic(
        Q=np.diag([10.0, 1.0]), R=np.array([[0.1]]), Qf=np.diag([20.0, 2.0])
    )
    for cls in (ct.MPC, ct.GnmsMPC):
        mpc = cls(dyn, cost, horizon, dt, ct.SolverOptions.mpc_box())
        mpc.set_input_bounds(np.array([-8.0]), np.array([8.0]))
        x = np.array([0.8, 0.0])
        mpc.reset_trajectory(x, [np.zeros(1)] * horizon, 0.0)
        mpc.prepare(0.0)
        for k in range(25):
            u = mpc.feedback(x)
            assert abs(u[0]) <= 8.0 + 1e-9
            x = dyn.evaluate(k * dt, x, u)
            mpc.prepare((k + 1) * dt)
        assert np.linalg.norm(x) < 0.4
