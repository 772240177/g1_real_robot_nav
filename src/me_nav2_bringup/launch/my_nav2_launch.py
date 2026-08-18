import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # 获取共享目录路径
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    me_share_path = get_package_share_directory('me_nav2_bringup')
    robot_share_path = get_package_share_directory('gld_robot_description')

    # 配置文件与地图路径
    params_file = os.path.join(me_share_path, 'config', 'nav2_params.yaml')
    urdf_file = os.path.join(
        robot_share_path, 'model', 'gld_robot_description.urdf')
    with open(urdf_file, 'r', encoding='utf-8') as urdf_stream:
        robot_description = urdf_stream.read()
    default_map_file = os.path.join(
        os.path.expanduser('~'), 'Lidar_nav2_ws', 'src',
        'me_nav2_bringup', 'map', 'map1', 'test_map.yaml')
    map_yaml_file = LaunchConfiguration('map')
    use_rviz = LaunchConfiguration('rviz')
    rviz_file = os.path.join(robot_share_path, 'rviz', 'nav2_new.rviz')

    # 是否使用仿真时间
    use_sim_time = False

    map_topic_override = '/map'

    # Fixed visualization/sensor frames below base_link.  The dynamic
    # odom_2d -> base_link transform remains exclusively owned by pc2_to_scan.py.
    robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
    )

    # 1. map_server（与 save_map.sh、AMCL 和全局代价地图统一使用 /map）
    map_server_cmd = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[params_file,
                    {'yaml_filename': map_yaml_file, 'use_sim_time': use_sim_time},
                    {'topic_name': map_topic_override}],
    )

    # 2. map_server 生命周期
    lifecycle_map_cmd = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[
            {'autostart': True}, {'node_names': ['map_server']},
            {'bond_timeout': 15.0}]
    )

    # 3. AMCL（手动启动，避免 localization_launch 内置的 map_server 冲突）
    amcl_cmd = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params_file],
        remappings=[('/map', map_topic_override)],
    )

    # 4. AMCL 生命周期
    lifecycle_local_cmd = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {'autostart': True}, {'node_names': ['amcl']},
            {'bond_timeout': 15.0}]
    )

    # Final autonomous-command safety layer. Its output connects directly to
    # the SDK2 bridge; the G1's native handheld controller stays outside ROS.
    collision_monitor_cmd = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        parameters=[params_file],
    )
    # The persistent Pad/Nav2 selector and SDK2 bridge are deliberately not
    # owned by this launch file. scripts/motion_bridge_real.sh starts them once,
    # so stopping Nav2 never removes Pad control.
    lifecycle_collision_cmd = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_collision_monitor',
        output='screen',
        parameters=[
            {'autostart': True},
            {'node_names': ['collision_monitor']},
            {'bond_timeout': 15.0},
        ],
    )

    # 5. 导航组件。Humble 组合模式会让本项目的两个 costmap 参数串用，
    # 因此保持独立进程，确保 local_costmap 使用 odom_2d/rolling_window。
    navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'params_file': params_file,
            'use_sim_time': str(use_sim_time),
            'autostart': 'True',
            'use_composition': 'False',
        }.items()
    )

    # Voice-agent navigation endpoint: forwards /guard/navi goals to Nav2 and
    # publishes execution results on /guard/navi_status.
    guard_navi_receiver_cmd = Node(
        package='me_nav2_bringup',
        executable='guard_navi_receiver.py',
        name='guard_navi_receiver',
        output='screen',
    )

    # 6. rviz
    rviz_cmd = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_file],
        condition=IfCondition(use_rviz),
    )

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'map', default_value=default_map_file,
        description='Absolute path to the saved occupancy-grid YAML'))
    ld.add_action(DeclareLaunchArgument(
        'rviz', default_value='true', description='Start RViz'))
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(map_server_cmd)
    ld.add_action(lifecycle_map_cmd)
    ld.add_action(amcl_cmd)
    ld.add_action(lifecycle_local_cmd)
    ld.add_action(collision_monitor_cmd)
    ld.add_action(lifecycle_collision_cmd)
    ld.add_action(navigation_cmd)
    ld.add_action(guard_navi_receiver_cmd)
    ld.add_action(rviz_cmd)

    return ld
