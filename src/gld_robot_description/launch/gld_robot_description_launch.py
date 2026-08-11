"""Launch the simplified G1 description and the Nav2 RViz view."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('gld_robot_description')
    rviz_file = os.path.join(pkg_share, 'rviz', 'nav2_new.rviz')
    urdf_file = os.path.join(pkg_share, 'model', 'gld_robot_description.urdf')

    with open(urdf_file, 'r', encoding='utf-8') as infp:
        robot_desc = infp.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_file],
        ),
    ])
