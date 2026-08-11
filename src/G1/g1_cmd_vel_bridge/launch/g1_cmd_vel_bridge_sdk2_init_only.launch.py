import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("g1_cmd_vel_bridge"),
        "config",
        "bridge_params_sdk2_init_only.yaml",
    )

    params_file = LaunchConfiguration("params_file")
    network_interface = LaunchConfiguration("sdk2_network_interface")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Stage 1C SDK2 init-only parameter YAML file",
            ),
            DeclareLaunchArgument(
                "sdk2_network_interface",
                default_value="",
                description="Explicit G1 Ethernet interface; empty is rejected safely",
            ),
            Node(
                package="g1_cmd_vel_bridge",
                executable="g1_cmd_vel_bridge_node",
                name="g1_cmd_vel_bridge",
                output="screen",
                parameters=[
                    params_file,
                    {"sdk2_network_interface": network_interface},
                ],
            ),
        ]
    )
