import numpy as np
from abc import ABC, abstractmethod

class SensorModel(ABC):
    
    IDX_X = 0
    IDX_Y = 1
    IDX_YAW = 2
    IDX_V = 3
    IDX_B_ACC = 4
    IDX_B_GYR = 5

    def __init__(self, R: np.ndarray, lever_arm: np.ndarray=np.zeros(2)):
        """
        Parameters
        ----------
        R : ndarray
            Measurement noise covariance
        lever_arm : ndarray
            Sensor position [x,y] in vehicle frame
        """
        self.R = R
        self.r = lever_arm
    @abstractmethod
    def h(self, x: np.ndarray, u: np.ndarray = None) -> np.ndarray:
        """
        Measurement prediction h(x)
        """
        pass

    @abstractmethod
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
    
    @staticmethod
    def wrap_angle(a):
        return (a + np.pi) % (2 * np.pi) - np.pi
    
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

        S = H @ P @ H.T + self.R        # Meas Pred covarinace
        K = P @ H.T @ np.linalg.inv(S)

        ekf.states = x + K @ y
        I = np.eye(len(x))
        ekf.P = (I - K @ H) @ P @ (I - K @ H).T + K @ self.R @ K.T


class GPSSensor(SensorModel):

    def h(self, x, u=None):
        px, py, yaw = x[self.IDX_X], x[self.IDX_Y], x[self.IDX_YAW]
        c, s = np.cos(yaw), np.sin(yaw)

        R = np.array([
            [c, -s],
            [s, c]
        ])
        return np.array([px, py]) + R @ self.r

    def H(self, x, u=None):
        H = np.zeros((2, len(x)))
        yaw = x[self.IDX_YAW]
        d_c, d_s = -np.sin(yaw), np.cos(yaw)

        d_R = np.array([
            [d_c, -d_s],
            [d_s, d_c]
        ])

        H[0, self.IDX_X] = 1.0
        H[1, self.IDX_Y] = 1.0

        lever_term = d_R @ self.r
        H[0, self.IDX_YAW] = lever_term[0]
        H[1, self.IDX_YAW] = lever_term[1]
        return H

class WheelSpeedSensor(SensorModel):

    def __init__(self, R):
        super().__init__(R)

    def h(self, x, u=None):
        return np.array([x[self.IDX_V]])

    def H(self, x, u=None):
        H = np.zeros((1, len(x)))
        H[0, self.IDX_V] = 1.0
        return H

class GyroSensor(SensorModel):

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

    def __init__(self, R, wheelbase, lever_arm=np.zeros(2)):
        super().__init__(R, lever_arm)
        self.L = wheelbase

    def h(self, x, u=None):
        v = x[self.IDX_V]
        b_a = x[self.IDX_B_ACC]
        acc, delta = u
        r_y = self.r[1]

        omega = (v / self.L) * np.tan(delta)
        centripetal = omega**2 * r_y

        return np.array([acc - b_a - centripetal])

    def H(self, x, u=None):
        H = np.zeros((1, len(x)))
        H[0, self.IDX_B_ACC] = 1.0

        v = x[self.IDX_V]
        _, delta = u
        r_y = self.r[1]

        tan_d = np.tan(delta)
        omega = (v / self.L) * tan_d

        H = np.zeros((1, len(x)))
        H[0, self.IDX_V] = -2 * omega * (tan_d / self.L) * r_y
        H[0, self.IDX_B_ACC] = -1.0
        return H
    
class GNSSHeadingSensor(SensorModel):
    """
    Multi-antenna GNSS heading sensor
    """

    def __init__(self, R: np.ndarray, baseline: np.ndarray):
        """
        Parameters
        ----------
        R : ndarray (1x1)
            Heading measurement covariance [rad^2]
        baseline : ndarray (2,)
            Baseline vector from antenna A to B in vehicle frame
        """
        super().__init__(R)
        self.b = baseline

    def h(self, x, u):
        yaw = x[self.IDX_YAW]
        bx, by = self.b

        c, s = np.cos(yaw), np.sin(yaw)
        bx_e = c * bx - s * by
        by_e = s * bx + c * by

        return np.array([np.arctan2(by_e, bx_e)])

    def H(self, x, u):

        H = np.zeros((1, len(x)))
        H[0, self.IDX_YAW] = 1.0
        return H

    def update(self, ekf, z, u):

        z_hat = self.h(ekf.x, u)
        y = self.wrap_angle(z[0] - z_hat[0])

        H = self.H(ekf.x, u)
        P = ekf.P

        S = H @ P @ H.T + self.R
        K = P @ H.T @ np.linalg.inv(S)

        ekf.x = ekf.x + K.flatten() * y
        ekf.x[self.IDX_YAW] = self.wrap_angle(ekf.x[self.IDX_YAW])

        I = np.eye(len(ekf.x))
        ekf.P = (I - K @ H) @ P @ (I - K @ H).T + K @ self.R @ K.T

