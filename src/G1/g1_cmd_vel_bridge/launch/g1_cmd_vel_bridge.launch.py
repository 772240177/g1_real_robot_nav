from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("g1_cmd_vel_bridge"),
        "config",
        "bridge_params.yaml",
    )
    params_file = LaunchConfiguration("params_file")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Bridge parameter YAML file",
            ),
            Node(
                package="g1_cmd_vel_bridge",
                executable="g1_cmd_vel_bridge_node",
                name="g1_cmd_vel_bridge",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
