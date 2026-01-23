#! /usr/bin/env python
import rclpy

from rclpy.node import Node

# from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from uha_zoe_can_msgs.msg import Options1
from simpleekf.parameters_handler import ParametersHandler
from simpleekf.base_code.ekf import EKF

import numpy as np

default_params = {
    "true_bg": 0.01,  # rad/s
    "true_ba": 0.15,  # m/s^2
    "wheelbase": 2.7,  # m
    "dt": 0.01,  # s
    "gps_front_arm": [0.0, 0.0],  # [rx, ry]
    "use_second_gps": False,
    "gps_rear_arm": [0.0, 0.0],  # [rx, ry]
    "sigma_gyro_yaw": 0.005,
    "sigma_acc_x": 0.1,
    "sigma_odom": 0.2,
    "sigma_gps": 0.75,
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

        # subscribers
        self._imu_sub = self.create_subscription(
            Imu, self.imu_topic, self.imu_callback, 10
        )
        self._gps_sub_front = self.create_subscription(
            PoseStamped, self.gps_enu_front_topic, self.gps_callback_front, 10
        )
        self._odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10
        )
        self._steer_sub = self.create_subscription(
            Options1, self.car_data, self.steer_callback, 10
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
        self._pub_timer = self.create_timer(0.1, self.pub_timer_callback)

        # ekf filter instance definition
        filter_parameters = {
            "dt": self.dt,
            "wheelbase": self.wheelbase,
            "sigma_gyro_bias": self.true_bg,  # check that this is the value
            "sigma_acc_bias": self.true_ba,
            "use_second_gps": self.use_second_gps,
            "gps_front_arm": self.gps_front_arm,
            "sigma_gyro_yaw": self.sigma_gyro_yaw,
            "sigma_acc_x": self.sigma_acc_x,
            "sigma_odom": self.sigma_odom,
            "sigma_gps": self.sigma_gps,
        }
        if self.use_second_gps:
            filter_parameters["gps_rear_arm"] = self.gps_rear_arm
        self.lin_acc = 0.0
        self.steer_val = 0.0
        self.ekf = EKF(filter_parameters)

    def odom_callback(self, odom_msg: Odometry):
        self.ekf.wheel_sensor.update(
            self.ekf, np.ndarray([odom_msg.twist.twist.linear.x])
        )

    def gps_callback_front(self, enu_msg: PoseStamped):
        xy_pose = np.ndarray([enu_msg.pose.position.x, enu_msg.pose.position.y])
        self.ekf.gps_sensor_front.update(self.ekf, xy_pose)

    def gps_callback_rear(self, enu_msg: PoseStamped):
        xy_pose = np.ndarray([enu_msg.pose.position.x, enu_msg.pose.position.y])
        self.ekf.gps_sensor_rear.update(self.ekf, xy_pose)

    def imu_callback(self, imu_msg: Imu):
        self.lin_acc = imu_msg.linear_acceleration.x
        ang_vel = np.ndarray([imu_msg.angular_velocity.z])
        self.ekf.accel_sensor(self.ekf, np.ndarray([self.lin_acc]))
        self.ekf.gyro_sensor(self.ekf, ang_vel)

    def steer_callback(self, opt_msg: Options1):
        def steer_ratio_calc(veh_speed: float):
            return 1.0

        steer_wheel_pos = opt_msg.angle_volant
        direction = (
            1 if opt_msg.sens_roue_arg == 1 and opt_msg.sens_roue_arg == 1 else -1
        )
        one_turn_len = 1.93  # ((185*0.65 *2) + (15*25.4))*3.14/1000 meters
        cur_speed = (
            (opt_msg.vit_roue_arg + opt_msg.vit_roue_ard)
            / 2
            * one_turn_len
            / 60
            * direction
        )
        self.steer_val = -steer_wheel_pos / (14 * steer_ratio_calc(cur_speed))

    def pub_timer_callback(self):
        self.ekf.prediction.predict(self.lin_acc, self.steer_val)
