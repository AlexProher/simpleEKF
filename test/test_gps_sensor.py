import numpy as np
from simpleekf.base_code.sensor_model import GPSSensor

def test_gps_lever_arm_rotation():
    r = np.array([1.0, 0.0])
    gps = GPSSensor(R=np.eye(2), lever_arm=r)

    x = np.array([0.0, 0.0, np.pi/2, 0, 0, 0])

    z_hat = gps.h(x, None)

    # 90° rotation → x-axis points to y
    assert np.allclose(z_hat, np.array([0.0, 1.0]), atol=1e-6)

def test_gps_jacobian_yaw():
    gps = GPSSensor(R=np.eye(2), lever_arm=np.array([1.0, 0.5]))
    x = np.array([5, 3, 0.2, 0, 0, 0])

    eps = 1e-6
    z1 = gps.h(x, None)

    x_eps = x.copy()
    x_eps[2] += eps
    z2 = gps.h(x_eps, None)

    numerical = (z2 - z1) / eps
    analytic = gps.H(x, None)[:, 2]

    assert np.allclose(numerical, analytic, atol=1e-4)
