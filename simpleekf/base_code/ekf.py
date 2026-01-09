import numpy as np
from simpleekf.base_code.predict_model import PredictModel
from simpleekf.base_code.sensor_model import GPSSensor, GyroSensor, AccelerometerSensor, WheelSpeedSensor

class EKF:
    def __init__(self, params):
        prediction = PredictModel(params['dt'], params['wheelbase'])

        prediction.set_sigma_acc_bias(params['sigma_acc_bias'])
        prediction.set_sigma_gyro_bias(params['sigma_gyro_bias'])
        prediction.set_sigma_v(0.2)
        prediction.set_sigma_yaw(0.01)

        self.gps_sensor = GPSSensor(R=np.diag([1.5, 1.5])**2)
        self.wheel_sensor = WheelSpeedSensor(R=np.array([[0.2**2]]))
        self.gyro_sensor = GyroSensor(R=np.array([[0.01**2]]), wheelbase=params['wheelbase'])
        self.accel_sensor = AccelerometerSensor(R=np.array([[0.1**2]]))