## Discrette time bycicle model
import numpy as np


class PredictModel:

    '''
    Docstring for PredictModel
    state vector is [x , y, yaw, v, b_acc_x, b_gyr_yaw]
    x,y - coordinates ENU, meters
    yaw - heading, rad
    v - longitudinal velocity m/s
    b_acc_x - bias accelerometer x ditection
    b_gyr_yaw - bias gyro yaw

    input vector [acc, delta] 
    acc - imu acceleration x direction
    delta - steering angle (ackermann approx of angle of wheels)
    '''

    IDX_X = 0
    IDX_Y = 1
    IDX_YAW = 2
    IDX_V = 3
    IDX_B_ACC = 4
    IDX_B_GYR = 5


    def __init__(self, dt: float, wheel_base: float):
        self.n = 6  # num of states

        self.dt = dt
        self.wheel_base = wheel_base
        
        self.states = np.zeros(self.n)
        self.sigma_v = None         # m/s^2
        self.sigma_yaw = None       # rad/s
        self.sigma_acc_bias = None  # m/s^2/sqrt(s)
        self.sigma_gyro_bias = None # rad/sqrt(s)
        self.P = np.eye(self.n) * 1e-3
    
    def set_sigma_acc_bias(self, val):
        self.sigma_acc_bias = val

    def set_sigma_gyro_bias(self, val):
        self.sigma_gyro_bias = val

    def set_sigma_yaw(self, val):
        self.sigma_yaw = val

    def set_sigma_v(self, val):
        self.sigma_v = val

    def predict(self, acceleration: float, steer_angle: float):
        # position update
        self.u_last = np.array([acceleration, steer_angle])
        self.states[self.IDX_X] += self.states[self.IDX_V] * np.cos(self.states[self.IDX_YAW]) * self.dt
        self.states[self.IDX_Y] += self.states[self.IDX_V] * np.sin(self.states[self.IDX_YAW]) * self.dt
        
        # yaw update
        yaw_rate = self.states[self.IDX_V]/self.wheel_base * np.tan(steer_angle)
        self.states[self.IDX_YAW] += (yaw_rate - self.states[self.IDX_B_GYR]) * self.dt
        # self.states[self.IDX_YAW] = self._wrapped_angle(self.states[self.IDX_YAW])

        # velocity update
        self.states[self.IDX_V] += (acceleration - self.states[self.IDX_B_ACC]) * self.dt
        
        # covariance update
        self.cov_propagation(acceleration, steer_angle)
    @staticmethod
    def _wrapped_angle(angle):
        return(angle + np.pi) % (2.0 * np.pi) - np.pi

    def cov_propagation(self, acceleration: float, steer_angle: float):
        
        F = self.jacobian_F(acceleration, steer_angle)
        
        Q = self.process_noize_cov()

        self.P = F @ self.P @ F.T + Q

    def jacobian_F(self, acceleration: float, steer_angle: float) -> np.ndarray:
        F = np.eye(self.n)
        F[self.IDX_X, self.IDX_YAW] = - self.states[self.IDX_V] * np.sin(self.states[self.IDX_YAW]) * self.dt
        F[self.IDX_X, self.IDX_V] = np.cos(self.states[self.IDX_YAW]) * self.dt
        F[self.IDX_Y, self.IDX_YAW] = self.states[self.IDX_V] * np.cos(self.states[self.IDX_YAW]) * self.dt
        F[self.IDX_Y, self.IDX_V] = np.sin(self.states[self.IDX_YAW]) * self.dt
        F[self.IDX_YAW, self.IDX_V] = (1.0 / self.wheel_base) * np.tan(steer_angle) * self.dt
        F[self.IDX_YAW, self.IDX_B_GYR] = -self.dt
        F[self.IDX_V, self.IDX_B_ACC] = -self.dt
        return F

    def process_noize_cov(self):

        if self.sigma_acc_bias is None:
            raise ValueError('sigma_acc_bias did not set, use set_sigma_acc_bias function before')
        if self.sigma_gyro_bias is None:
            raise ValueError('sigma_gyro_bias did not set, use set_sigma_acc_bias function before')
        if self.sigma_yaw is None:
            raise ValueError('sigma_yaw did not set, use set_sigma_yaw function before')
        if self.sigma_v is None:
            raise ValueError('sigma_v did not set, use set_sigma_v function before')

        Q = np.zeros((self.n, self.n))
        Q[self.IDX_YAW, self.IDX_YAW] = (self.sigma_yaw * self.dt) ** 2
        Q[self.IDX_V, self.IDX_V] = (self.sigma_v * self.dt) ** 2
        Q[self.IDX_B_GYR, self.IDX_B_GYR] = (self.sigma_gyro_bias * self.dt) ** 2
        Q[self.IDX_B_ACC, self.IDX_B_ACC] = (self.sigma_acc_bias * self.dt) ** 2
        return Q
