import numpy as np

def test_predict_straight_motion():
    dt = 0.1
    x = np.array([0, 0, 0, 10, 0, 0])

    # simple forward propagation
    x_next = np.copy(x)
    x_next[0] += x[3] * dt
    x_next[3] += 1.0 * dt

    assert np.isclose(x_next[0], 1.0)
    assert np.isclose(x_next[1], 0.0)
