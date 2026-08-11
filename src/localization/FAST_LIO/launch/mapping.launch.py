import os.path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition

from launch_ros.actions import Node


def generate_launch_description():
    package_path = get_package_share_directory('fast_lio')
    default_config_path = os.path.join(package_path, 'config')
    default_rviz_config_path = os.path.join(
        package_path, 'rviz', 'fastlio.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    decalre_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='mid360.yaml',
        description='Config file'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=default_rviz_config_path,
        description='RViz config file path'
    )
    # ---- g1_cloud_relay 相关参数 ----
    default_relay_path = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(package_path)))),
        'g1_cloud_relay.py')
    declare_use_relay_cmd = DeclareLaunchArgument(
        'use_relay', default_value='false',
        description='Launch g1_cloud_relay for LivoxPointXyzrtl format conversion'
    )
    declare_relay_script_cmd = DeclareLaunchArgument(
        'relay_script', default_value=default_relay_path,
        description='Path to g1_cloud_relay script'
    )

    # ---- relay 进程: G1 PointCloud2 → LivoxPointXyzrtl ----
    relay_node = ExecuteProcess(
        cmd=['python3', LaunchConfiguration('relay_script')],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_relay'))
    )

    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        parameters=[PathJoinSubstitution([config_path, config_file]),
                    {'use_sim_time': use_sim_time}],
        output='screen'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz_use)
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(decalre_config_file_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)
    ld.add_action(declare_use_relay_cmd)
    ld.add_action(declare_relay_script_cmd)

    ld.add_action(relay_node)
    ld.add_action(fast_lio_node)
    ld.add_action(rviz_node)

    return ld
