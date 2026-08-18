import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rosbridge_launch = os.path.join(
        get_package_share_directory('rosbridge_server'),
        'launch', 'rosbridge_websocket_launch.xml')

    map_yaml = LaunchConfiguration('map')
    web_pcd = LaunchConfiguration('pcd')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('pcd'),
        DeclareLaunchArgument('port', default_value='9090'),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='web_map_server',
            output='screen',
            parameters=[{
                'yaml_filename': map_yaml,
                # Keep the latched map internal. The request node below sends
                # exactly one /map message when a browser asks for it.
                'topic_name': '/map_static_source',
                'frame_id': 'map',
                'use_sim_time': False,
            }],
        ),
        Node(
            package='me_nav2_bringup',
            executable='web_map_republisher.py',
            name='web_map_republisher',
            output='screen',
            parameters=[{
                'source_topic': '/map_static_source',
                'output_topic': '/map',
                'request_service': '/app/request_map',
                'get_map_service': '/app/get_map',
            }],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='web_map_lifecycle_manager',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['web_map_server'],
                'bond_timeout': 15.0,
            }],
        ),
        Node(
            package='pcl_ros',
            executable='pcd_to_pointcloud',
            name='web_map_cloud_publisher',
            output='screen',
            parameters=[{
                'file_name': web_pcd,
                'tf_frame': 'map',
                'publishing_period_ms': 5000,
            }],
            remappings=[('cloud_pcd', '/map_cloud')],
        ),
        Node(
            package='me_nav2_bringup',
            executable='app_motion_services.py',
            name='app_motion_services',
            output='screen',
            parameters=[{'workspace': os.path.expanduser('~/Lidar_nav2_ws')}],
        ),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(rosbridge_launch),
            launch_arguments={
                'port': port,
                'address': '0.0.0.0',
                'max_message_size': '10000000',
            }.items(),
        ),
    ])
