import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # 获取共享目录路径
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    me_share_path = get_package_share_directory('me_nav2_bringup')

    # 配置文件与地图路径
    params_file = os.path.join(me_share_path, 'config', 'nav2_params.yaml')
    map_yaml_file = os.path.join(me_share_path, 'map', 'test_map.yaml')   # 
    rviz_file = os.path.join(me_share_path, 'rviz', 'nav2.rviz')
    
    # 是否使用仿真时间
    use_sim_time = True   # 仿真模式必须 True 

    # 启动 AMCL 定位
    localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')
        ),
        launch_arguments={
            'params_file': params_file,
            'use_sim_time': str(use_sim_time),
            'autostart': 'True',
            'map': map_yaml_file,
        }.items()
    )

    # 启动导航组件 (planner + controller)
    navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'params_file': params_file,
            'use_sim_time': str(use_sim_time),
            'autostart': 'True'
        }.items()
    )

    # rviz
    rviz_cmd = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_file],
    )

    # 组合 LaunchDescription 返回
    # 注意: localization_launch.py 已内置 map_server + lifecycle_manager,
    # 不需要再单独启动
    ld = LaunchDescription()
    ld.add_action(localization_cmd)
    ld.add_action(navigation_cmd)
    ld.add_action(rviz_cmd)

    return ld