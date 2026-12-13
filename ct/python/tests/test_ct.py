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

    pkg_dir = pathlib.Path(ct.__file__).parent
    assert (pkg_dir / "_ct.pyi").exists()
    assert (pkg_dir / "py.typed").exists()

    bad_dyn = ct.DiscreteDynamics.from_callable(
        2, 1, lambda t, x, u: np.array([1.0])  # wrong size: expected 2
    )
    with pytest.raises(ValueError):
        bad_dyn.evaluate(0.0, np.zeros(2), np.zeros(1))
