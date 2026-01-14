import numpy as np
from simpleekf.base_code.predict_model import PredictModel
from simpleekf.base_code.sensor_model import WheelSpeedSensor


def test_ekf_update_reduces_covariance():

    ekf = PredictModel(dt=0.1, wheel_base=2.5)
    ekf.P *= 10.0

    wheel = WheelSpeedSensor(R=np.array([[0.1**2]]))

    z = np.array([5.0])
    u = np.array([0, 0])

    ekf.set_sigma_acc_bias(0.01)
    ekf.set_sigma_gyro_bias(0.01)
    ekf.set_sigma_v(0.01)
    ekf.set_sigma_yaw(0.01)

    ekf.predict(*u)
    P_before = ekf.P.copy()
    wheel.update(ekf, z)

    assert np.trace(ekf.P) < np.trace(P_before)
