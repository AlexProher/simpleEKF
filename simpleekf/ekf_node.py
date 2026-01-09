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
        self._imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self._gps_sub = self.create_subscription(PoseStamped, '/position_enu', self.gps_callback, 10)
        self._odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self._steer_sub = self.create_subscription(Options1, '/can/options1', self.steer_callback, 10)

        # publisher
        self._filtered_pose_pub = self.create_publisher(PoseStamped, '/pose_filtered', 10)

        # timer
        self._pub_timer = self.create_timer(0.1, self.pub_timer_callback)
        
        # ekf filter instance definition
        filter_parameters = {
            'dt': self.dt,
            'wheelbase': self.wheelbase,
            'sigma_gyro_bias': self.true_bg, #check that this is the value 
            'sigma_acc_bias': self.true_ba,
        }
        self.ekf = EKF(filter_parameters)

    def odom_callback(self, odom_msg: Odometry):
        pass

    def gps_callback(self, enu_msg: PoseStamped):
        pass

    def imu_callback(self, imu_msg: Imu):
        pass

    def steer_callback(self, opt_msg: Options1):
        pass

    def pub_timer_callback(self):
        pass