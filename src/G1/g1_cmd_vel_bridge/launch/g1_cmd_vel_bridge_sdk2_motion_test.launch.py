import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    network_interface = LaunchConfiguration("network_interface")
    params_file = os.path.join(
        get_package_share_directory("g1_cmd_vel_bridge"),
        "config",
        "bridge_params_sdk2_motion_test.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "network_interface",
                description="Explicit NIC used by the Unitree SDK2 transport",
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
            )
        ]
    )
