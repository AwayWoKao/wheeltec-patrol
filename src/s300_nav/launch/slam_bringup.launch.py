#!/usr/bin/env python3
"""一键启动：Gazebo + slam_toolbox 在线建图 + Nav2（无先验地图）

  用途：不依赖 maps/patrol_world.pgm，验证「边建图边导航」（探索式规划）。

      ros2 launch s300_nav slam_bringup.launch.py
      ros2 launch s300_nav slam_bringup.launch.py headless:=true gui:=false

  建完图保存地图（另开终端）：
      ros2 run nav2_map_server map_saver_cli -f ~/mymap
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg = get_package_share_directory('s300_nav')
    sim_pkg = get_package_share_directory('s300_sim')
    patrol_pkg = get_package_share_directory('s300_patrol')

    use_rviz = LaunchConfiguration('gui')
    use_patrol = LaunchConfiguration('patrol')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='patrol_world.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('software_rendering', default_value='auto'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('patrol', default_value='false',
                              description='SLAM 模式下默认不开巡逻（地图会边跑边长大）'),
        DeclareLaunchArgument('params_file', default_value='nav2_params.yaml'),
        # SLAM 地图原点 = 出生点，所以默认用平移过的路径点文件（见该文件里的说明）
        DeclareLaunchArgument('waypoints_file',
                              default_value=os.path.join(patrol_pkg, 'config',
                                                         'patrol_waypoints_slam.yaml')),
        DeclareLaunchArgument('spawn_x', default_value='-8.2'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),

        LogInfo(msg='[s300] 启动 Gazebo 仿真 + slam_toolbox 建图 + Nav2'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim_pkg, 'launch', 'gazebo.launch.py')),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'headless': LaunchConfiguration('headless'),
                'software_rendering': LaunchConfiguration('software_rendering'),
                'spawn_x': LaunchConfiguration('spawn_x'),
                'spawn_y': LaunchConfiguration('spawn_y'),
                'spawn_yaw': LaunchConfiguration('spawn_yaw'),
            }.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_pkg, 'launch', 'nav2.launch.py')),
            launch_arguments={
                'params_file': LaunchConfiguration('params_file'),
                'use_slam': 'true',
            }.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(patrol_pkg, 'launch', 'patrol.launch.py')),
            condition=IfCondition(use_patrol),
            launch_arguments={
                'waypoints_file': LaunchConfiguration('waypoints_file'),
            }.items()),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             condition=IfCondition(use_rviz),
             arguments=['-d', os.path.join(nav_pkg, 'config', 'nav2.rviz')],
             parameters=[{'use_sim_time': True}]),
    ])
