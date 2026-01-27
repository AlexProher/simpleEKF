from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os


def generate_launch_description():
    simple_ekf_config = os.path.join(
        get_package_share_directory("simpleekf"), "config", "ekf_config.yaml"
    )
    ld = LaunchDescription()

    simple_ekf_la = DeclareLaunchArgument(
        "simple_ekf_config",
        default_value=simple_ekf_config,
        description="Descriptions for ekf configs",
    )
    ld.add_action(simple_ekf_la)

    ekf = Node(
        package="simpleekf",
        executable="simple_ekf",
        # namespace="test",
        name="simple_ekf",
        parameters=[LaunchConfiguration("simple_ekf_config")],
    )

    ld.add_action(ekf)
    return ld
