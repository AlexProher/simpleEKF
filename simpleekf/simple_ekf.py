import rclpy
from rclpy.node import Node

import numpy as np
from simpleekf.ekf_node import EkfNode

def main(args=None):
    
    rclpy.init(args=args)
    node = EkfNode()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()

    rclpy.shutdown()



if __name__ == '__main__':
    main()
