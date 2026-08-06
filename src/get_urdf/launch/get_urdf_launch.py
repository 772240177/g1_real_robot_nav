import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share_path = get_package_share_directory('get_urdf')

    rviz_config_path = os.path.join(pkg_share_path, 'rviz', 'nav2_new.rviz')
    urdf_file_path = os.path.join(pkg_share_path, 'model', 'simple_car.urdf')
    sdf_file_path = os.path.join(pkg_share_path, 'model', 'simple_car.sdf')
    world_file_path = os.path.join(pkg_share_path, 'worlds', 'test_world.world')

    # 读取 URDF
    with open(urdf_file_path, 'r') as infp:
        robot_desc = infp.read()

    # Gazebo Harmonic 启动
    # 注意: 此版本 ros_gz_sim 的 gz_sim.launch.py 只有 gz_args 参数,
    # world 文件必须通过 gz_args 传入, 否则会被静默忽略并加载 Gazebo 默认世界
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            ])
        ]),
        launch_arguments={
            'gz_args': f'-r {world_file_path}',
        }.items()
    )

    # 在 Gazebo 中生成机器人 — 延迟 3 秒等 Gazebo 启动完毕
    spawn_robot = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                name='spawn_simple_car',
                output='screen',
                arguments=[
                    '-world', 'default',
                    '-file', sdf_file_path,
                    '-name', 'simple_car',
                    '-x', '0.0',
                    '-y', '0.0',
                    # 轮子半径0.1m, 轮心相对 chassis 为 z=0, chassis 相对 base_footprint 高 0.1,
                    # 所以 z=0.0 时轮底正好贴地; z=0.1 会让轮子陷入地面 0.1m 被物理引擎弹飞
                    '-z', '0.0',
                    '-Y', '0.0',
                ]
            )
        ]
    )

    # robot_state_publisher
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]
    )

    # ros_gz_bridge: LiDAR, IMU, Clock
    # 注意: gz gpu_lidar 的点云(PointCloudPacked)发布在 <topic>/points 上,
    # <topic> 本身是 LaserScan 类型。这里桥接 /livox/lidar/points
    # 并 remap 回 ROS 侧的 /livox/lidar, 与 FAST-LIO 的 lid_topic 对应。
    # 注意: 所有桥都用单向语法(第二个分隔符 [ = GZ->ROS, ] = ROS->GZ)。
    # clock 尤其必须单向: 双向桥会在 gz 网络 advertise /clock,
    # 导致 gz server 检测到"额外发布者"而弃用根 /clock 话题,
    # ROS 侧将永远收不到仿真时钟
    bridge_lidar = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_lidar',
        output='screen',
        arguments=['/livox/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'],
        parameters=[{'use_sim_time': True}],
        remappings=[('/livox/lidar/points', '/livox/lidar')],
    )

    bridge_imu = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_imu',
        output='screen',
        arguments=['/livox/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'],
        parameters=[{'use_sim_time': True}],
    )

    bridge_clock = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_clock',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        parameters=[{'use_sim_time': True}],
    )

    # cmd_vel: ROS -> Gazebo (diff-drive 插件在 gz 侧监听 /cmd_vel)
    bridge_cmd_vel = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_cmd_vel',
        output='screen',
        arguments=['/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'],
        parameters=[{'use_sim_time': True}],
    )

    # joint_states: Gazebo -> ROS (轮子 revolute 关节的 TF 需要它,
    # 否则 rviz RobotModel 报 No transform from [xxx_wheel] to [map])
    bridge_joint_states = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_joint_states',
        output='screen',
        arguments=['/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'],
        parameters=[{'use_sim_time': True}],
    )

    # RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        gz_sim_launch,
        spawn_robot,
        robot_state_pub,
        bridge_lidar,
        bridge_imu,
        bridge_clock,
        bridge_cmd_vel,
        bridge_joint_states,
        rviz_node,
    ])
