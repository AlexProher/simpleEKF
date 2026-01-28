#! /usr/bin/env python
import rclpy

from rclpy.node import Node

# from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu
from uha_zoe_can_msgs.msg import Options1
from simpleekf.parameters_handler import ParametersHandler
from simpleekf.base_code.ekf import EKF

import numpy as np

default_params = {
    "true_bg": 0.001,  # rad/s
    "true_ba": 0.001,  # m/s^2
    "wheelbase": 2.7,  # m
    "dt": 0.01,  # s
    "gps_front_arm": [0.0, 0.0],  # [rx, ry]
    "use_second_gps": False,
    "gps_rear_arm": [0.0, 0.0],  # [rx, ry]
    "sigma_gyro_yaw": 0.005,
    "sigma_acc_x": 0.1,
    "sigma_odom": 0.2,
    "sigma_gps": 0.75,
    "sigma_gyro_bias": 1e3,
    "sigma_acc_bias": 1e3,
    "imu_topic": "imu",
    "odom_topic": "odom",
    "gps_enu_front_topic": "gps_enu_front",
    "gps_enu_rear_topic": "gps_enu_rear",
    "car_data": "car_data",
}


class EkfNode(Node):

    def __init__(self):
        super().__init__(
            "ekf_node",
            allow_undeclared_parameters=True,
            automatically_declare_parameters_from_overrides=True,
        )
        parameters_handler = ParametersHandler(self, default_params)
        parameters_handler.review_parameters()
        self.first_prediction = False

        # subscribers
        self._imu_sub = self.create_subscription(
            Imu, self.imu_topic, self.imu_callback, 10
        )
        self._gps_sub_front = self.create_subscription(
            PoseStamped, self.gps_enu_front_topic, self.gps_callback_front, 10
        )

        self._steer_sub = self.create_subscription(
            Options1, self.car_data, self.options_callback, 10
        )
        if self.use_second_gps:
            self._gps_sub_rear = self.create_subscription(
                PoseStamped, self.gps_enu_rear_topic, self.gps_callback_rear, 10
            )

        # publisher
        self._filtered_pose_pub = self.create_publisher(
            PoseStamped, "pose_filtered", 10
        )

        # timer
        self._pub_timer = self.create_timer(self.dt, self.pub_timer_callback)

        # ekf filter instance definition
        filter_parameters = {
            "dt": self.dt,
            "acc_bas": self.true_ba,
            "gyro_bas": self.true_bg,
            "wheelbase": self.wheelbase,
            "gyro_bias": self.true_bg,  # check that this is the value
            "acc_bias": self.true_ba,
            "use_second_gps": self.use_second_gps,
            "gps_front_arm": self.gps_front_arm,
            "sigma_gyro_yaw": self.sigma_gyro_yaw,
            "sigma_acc_x": self.sigma_acc_x,
            "sigma_odom": self.sigma_odom,
            "sigma_gps": self.sigma_gps,
            "sigma_gyro_bias": self.sigma_gyro_bias,
            "sigma_acc_bias": self.sigma_acc_bias
        }
        if self.use_second_gps:
            filter_parameters["gps_rear_arm"] = self.gps_rear_arm

        self.ekf = EKF(filter_parameters)

    def gps_callback_front(self, enu_msg: PoseStamped):
        if not self.first_prediction:
            return
        x_pose = enu_msg.pose.position.x
        y_pose = enu_msg.pose.position.y 
        self.ekf.gps_sensor_front.update(self.ekf.prediction, np.array([x_pose, y_pose], dtype=float))

    def gps_callback_rear(self, enu_msg: PoseStamped):
        if not self.first_prediction:
            return
        x_pose = enu_msg.pose.position.x
        y_pose = enu_msg.pose.position.y 
        self.ekf.gps_sensor_rear.update(self.ekf.prediction, np.array([x_pose, y_pose], dtype=float))

    def imu_callback(self, imu_msg: Imu):
        if not self.first_prediction:
            return
        lin_acc = imu_msg.linear_acceleration.x
        ang_vel = imu_msg.angular_velocity.z
        self.ekf.accel_sensor.update(self.ekf.prediction, np.array([lin_acc], dtype=float))
        self.ekf.gyro_sensor.update(self.ekf.prediction, np.array([ang_vel], dtype=float))
        self.ekf.u[0] = lin_acc
        self.ekf.u[1] = ang_vel

    def options_callback(self, opt_msg: Options1):
        if not self.first_prediction:
            return

        direction = (
            1 if opt_msg.sens_roue_arg == 1 and opt_msg.sens_roue_arg == 1 else -1
        )
        one_turn_len = 1.93  # ((185*0.65 *2) + (15*25.4))*3.14/1000 meters
        cur_speed = ((opt_msg.vit_roue_arg + opt_msg.vit_roue_ard)/2 * one_turn_len / 60 * direction)

        self.ekf.wheel_sensor.update(self.ekf.prediction, np.array([cur_speed], dtype=float))

    def pub_timer_callback(self):
        self.ekf.prediction.predict(*self.ekf.u)
        self.ekf.u = np.array([0.0, 0.0])
        self.first_prediction = True

        pub_msg = PoseStamped()
        pub_msg.pose.position.x = self.ekf.prediction.states[0]
        pub_msg.pose.position.y = self.ekf.prediction.states[1]
        pub_msg.pose.orientation.z = self.ekf.prediction.states[2]

        self._filtered_pose_pub.publish(pub_msg)
