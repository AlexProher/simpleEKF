import numpy as np
from simpleekf.base_code.sensor_model import GyroSensor, AccelerometerSensor

# Gyro tests

def test_gyro_bias_effect():
    gyro = GyroSensor(R=np.eye(1), wheelbase=2.5)

    x = np.array([0, 0, 0, 10.0, 0.05, 0])
    u = np.array([0, 0.1])

    z = gyro.h(x, u)

    assert z[0] > 0.05  # bias must add

def test_gyro_jacobian_velocity():
    gyro = GyroSensor(R=np.eye(1), wheelbase=2.5)

    x = np.array([0, 0, 0, 8.0, 0, 0])
    u = np.array([0, 0.1])

    H = gyro.H(x, u)
    assert H[0, 3] != 0
    assert H[0, 5] == 1
    
# Acc test

def test_accel_bias_subtraction():
    accel = AccelerometerSensor(R=np.eye(1), wheelbase=2.5)

    x = np.array([0, 0, 0, 5.0, 0.2, 0.0])
    u = np.array([1.0, 0])

    z = accel.h(x, u)

    assert np.isclose(z[0], 0.8)

