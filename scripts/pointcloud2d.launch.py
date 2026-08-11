import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            output='screen',
            parameters=[{
                'target_frame': 'base_link',
                'min_height': 0.05,
                'max_height': 0.5,
                'angle_min': -3.14159,
                'angle_max': 3.14159,
                'angle_increment': 0.0087,
                'range_min': 0.45,
                'range_max': 40.0,
                'use_sim_time': False,
                # QoS override for /scan publisher → match slam_toolbox BEST_EFFORT
                'qos_overrides./scan.publisher.reliability': 'best_effort',
                'qos_overrides./scan.publisher.durability': 'volatile',
            }],
            remappings=[
                ('cloud_in', '/cloud_registered_body'),
                ('scan', '/scan'),
            ],
        ),
    ])
