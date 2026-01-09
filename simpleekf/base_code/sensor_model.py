import numpy as np

class SensorModel:
    def __init__(self, R: np.ndarray):
        """
        Parameters
        ----------
        R : ndarray
            Measurement noise covariance
        """
        self.R = R

    def h(self, x: np.ndarray, u: np.ndarray = None) -> np.ndarray:
        """
        Measurement prediction h(x)
        """
        pass

    def H(self, x: np.ndarray, u: np.ndarray = None) -> np.ndarray:
        """
        Measurement Jacobian dh/dx
        """
        pass

    def residual(self, z: np.ndarray, z_pred: np.ndarray) -> np.ndarray:
        """
        Measurement residual y = z - h(x)
        Can be overridden (e.g. angle wrapping).
        """
        return z - z_pred
    
    def update(self, ekf, z: np.ndarray):
        """
        Perform EKF measurement update.

        Parameters
        ----------
        ekf : EKFVehicle
            EKF instance
        z : ndarray
            Measurement
        """
        x = ekf.states
        P = ekf.P
        u = ekf.u_last

        z_pred = self.h(x, u)
        y = self.residual(z, z_pred)
        H = self.H(x, u)

        S = H @ P @ H.T + self.R
        K = P @ H.T @ np.linalg.inv(S)

        ekf.x = x + K @ y
        I = np.eye(len(x))
        ekf.P = (I - K @ H) @ P @ (I - K @ H).T + K @ self.R @ K.T


class GPSSensor(SensorModel):

    IDX_X = 0
    IDX_Y = 1

    def __init__(self, R):
        super().__init__(R)

    def h(self, x, u=None):
        return x[[self.IDX_X, self.IDX_Y]]

    def H(self, x, u=None):
        H = np.zeros((2, len(x)))
        H[0, self.IDX_X] = 1.0
        H[1, self.IDX_Y] = 1.0
        return H

class WheelSpeedSensor(SensorModel):

    IDX_V = 3

    def __init__(self, R):
        super().__init__(R)

    def h(self, x, u=None):
        return np.array([x[self.IDX_V]])

    def H(self, x, u=None):
        H = np.zeros((1, len(x)))
        H[0, self.IDX_V] = 1.0
        return H

class GyroSensor(SensorModel):

    IDX_V = 3
    IDX_B_GYR = 4

    def __init__(self, R, wheelbase):
        super().__init__(R)
        self.L = wheelbase

    def h(self, x, u):
        v = x[self.IDX_V]
        b_g = x[self.IDX_B_GYR]

        _, delta = u

        yaw_rate = (v / self.L) * np.tan(delta)
        return np.array([yaw_rate + b_g])

    def H(self, x, u):
        _, delta = u

        H = np.zeros((1, len(x)))
        H[0, self.IDX_V] = (1.0 / self.L) * np.tan(delta)
        H[0, self.IDX_B_GYR] = 1.0
        return H

class AccelerometerSensor(SensorModel):

    IDX_B_ACC = 5

    def __init__(self, R):
        super().__init__(R)

    def h(self, x, u=None):
        b_a = x[self.IDX_B_ACC]
        return np.array([b_a])

    def H(self, x, u=None):
        H = np.zeros((1, len(x)))
        H[0, self.IDX_B_ACC] = 1.0
        return H
