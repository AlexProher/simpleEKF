import numpy as np
from simpleekf.base_code.predict_model import PredictModel
from simpleekf.base_code.sensor_model import (
    GPSSensor,
    GyroSensor,
    AccelerometerSensor,
    WheelSpeedSensor,
)


class EKF:
    def __init__(self, params):
        self.prediction = PredictModel(params["dt"], params["wheelbase"])

        self.prediction.set_sigma_acc_bias(params["sigma_acc_bias"])
        self.prediction.set_sigma_gyro_bias(params["sigma_gyro_bias"])
        self.prediction.set_sigma_v(0.2)
        self.prediction.set_sigma_yaw(0.01)

        self.gps_sensor_front = GPSSensor(
            R=np.diag([params["sigma_gps"], params["sigma_gps"]]) ** 2,
            lever_arm=params["gps_front_arm"],
        )
        if params["use_second_gps"]:
            self.gps_sensor_rear = GPSSensor(
                R=np.diag([params["sigma_gps"], params["sigma_gps"]]) ** 2,
                lever_arm=params["gps_rear_arm"],
            )
        self.wheel_sensor = WheelSpeedSensor(R=np.array([[params["sigma_odom"] ** 2]]))
        self.gyro_sensor = GyroSensor(
            R=np.array([[params["sigma_gyro_yaw"] ** 2]]), wheelbase=params["wheelbase"]
        )
        self.accel_sensor = AccelerometerSensor(
            R=np.array([[params["sigma_acc_x"] ** 2]]), wheelbase=params["wheelbase"]
        )
