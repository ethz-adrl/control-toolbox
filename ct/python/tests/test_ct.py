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
