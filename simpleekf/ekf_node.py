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
    'true_bg': 0.01,     # rad/s
    'true_ba': 0.15,     # m/s^2
    'wheelbase': 2.7,    # m
    'dt': 0.01,          # s
    "gps_a_arm": [0.0, 0.0], # [rx, ry]
    "use_second_gps": False,
    "gps_b_arm": [0.0, 0.0], # [rx, ry]
    "sigma_gyro_yaw": 0.005,
    "sigma_acc_x": 0.1,
    "sigma_odom": 0.2,
    "sigma_gps": 0.75,
}

class EkfNode(Node):

    def __init__(self):
        super().__init__("ekf_node",
            allow_undeclared_parameters=True,
            automatically_declare_parameters_from_overrides=True,
        )
        parameters_handler = ParametersHandler(self, default_params)
        parameters_handler.review_parameters()

        # subscribers
        self._imu_sub = self.create_subscription(Imu, 'imu', self.imu_callback, 10)
        self._gps_sub_a = self.create_subscription(PoseStamped, 'position_enu_a', self.gps_callback_a, 10)
        self._odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self._steer_sub = self.create_subscription(Options1, 'can/options1', self.steer_callback, 10)
        if self.use_second_gps:
            self._gps_sub_b = self.create_subscription(PoseStamped, 'position_enu_b', self.gps_callback_b, 10)

        # publisher
        self._filtered_pose_pub = self.create_publisher(PoseStamped, 'pose_filtered', 10)

        # timer
        self._pub_timer = self.create_timer(0.1, self.pub_timer_callback)
        
        # ekf filter instance definition
        filter_parameters = {
            'dt': self.dt,
            'wheelbase': self.wheelbase,
            'sigma_gyro_bias': self.true_bg, #check that this is the value 
            'sigma_acc_bias': self.true_ba,
            'use_second_gps': self.use_second_gps,
            "gps_a_arm": self.gps_a_arm, 
            "sigma_gyro_yaw": self.sigma_gyro_yaw,
            "sigma_acc_x": self.sigma_acc_x,
            "sigma_odom": self.sigma_odom,
            "sigma_gps": self.sigma_gps,
        }
        if self.use_second_gps:
            filter_parameters['gps_b_arm'] = self.gps_b_arm


        self.ekf = EKF(filter_parameters)

    def odom_callback(self, odom_msg: Odometry):
        pass

    def gps_callback(self, enu_msg: PoseStamped):
        pass

    def gps_callback_a(self, enu_msg: PoseStamped):
        self.gps_callback(enu_msg)

    def gps_callback_b(self, enu_msg: PoseStamped):
        self.gps_callback(enu_msg)

    def imu_callback(self, imu_msg: Imu):
        pass

    def steer_callback(self, opt_msg: Options1):
        pass

    def pub_timer_callback(self):
        pass