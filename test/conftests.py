import numpy as np
import pytest

@pytest.fixture
def nominal_state():
    return np.array([
        10.0,    # x
        5.0,     # y
        0.3,     # yaw
        8.0,     # v
        0.01,    # gyro bias
        0.1      # accel bias
    ])

@pytest.fixture
def control_input():
    return np.array([
        0.5,     # accel
        0.1      # steering
    ])
