#!/usr/bin/env python3
"""一键启动：Gazebo + Nav2(AMCL 定位) + 巡逻任务 + RViz

  最常用：
      ros2 launch s300_nav patrol_bringup.launch.py
      ros2 launch s300_nav patrol_bringup.launch.py headless:=true gui:=false
      ros2 launch s300_nav patrol_bringup.launch.py patrol:=false      # 只导航不巡逻

启动后：
  * 在 RViz 里用 "2D Goal Pose" 手动给目标点（Navigation 2 面板可看状态）
  * 或者直接让 s300_patrol 按 config/patrol_waypoints.yaml 巡场
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg = get_package_share_directory('s300_nav')
    sim_pkg = get_package_share_directory('s300_sim')
    patrol_pkg = get_package_share_directory('s300_patrol')

    use_patrol = LaunchConfiguration('patrol')
    use_rviz = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='patrol_world.sdf'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = 只起 Gazebo server（SSH / 无显示器）'),
        DeclareLaunchArgument('software_rendering', default_value='auto'),
        DeclareLaunchArgument('gui', default_value='true', description='是否启动 RViz'),
        DeclareLaunchArgument('patrol', default_value='true', description='是否启动巡逻任务'),
        DeclareLaunchArgument('map', default_value='patrol_world.yaml'),
        DeclareLaunchArgument('params_file', default_value='nav2_params.yaml'),
        DeclareLaunchArgument('collision_monitor', default_value='false'),
        DeclareLaunchArgument('bt_xml', default_value='navigate_to_pose_patrol.xml'),
        DeclareLaunchArgument('speed_governor', default_value='false',
                              description='true = 在 controller 与 smoother 之间插差速底盘 governor'),
        DeclareLaunchArgument('waypoints_file',
                              default_value=os.path.join(patrol_pkg, 'config',
                                                         'patrol_waypoints.yaml')),
        DeclareLaunchArgument('spawn_x', default_value='-8.2'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('enable_camera', default_value='false'),
        DeclareLaunchArgument('patrol_delay', default_value='20.0',
                              description='延迟多少秒后再启动巡逻任务（等 Nav2 激活）'),

        LogInfo(msg='[s300] 启动 Gazebo 仿真 + Nav2 (AMCL) + 巡逻任务'),

        # 1) 仿真世界 + 机器人 + 桥接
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
                'enable_camera': LaunchConfiguration('enable_camera'),
            }.items()),

        # 2) Nav2（静态地图 + AMCL）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_pkg, 'launch', 'nav2.launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'use_slam': 'false',
                'speed_governor': LaunchConfiguration('speed_governor'),
                'collision_monitor': LaunchConfiguration('collision_monitor'),
                'bt_xml': LaunchConfiguration('bt_xml'),
                'initial_pose_x': LaunchConfiguration('spawn_x'),
                'initial_pose_y': LaunchConfiguration('spawn_y'),
                'initial_pose_yaw': LaunchConfiguration('spawn_yaw'),
            }.items()),

        # 3) 巡逻任务（延迟启动，等 Nav2 生命周期激活完成，避免目标被拒）
        TimerAction(
            period=LaunchConfiguration('patrol_delay'),
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(patrol_pkg, 'launch', 'patrol.launch.py')),
                condition=IfCondition(use_patrol),
                launch_arguments={
                    'waypoints_file': LaunchConfiguration('waypoints_file'),
                }.items())]),

        # 4) RViz
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             condition=IfCondition(use_rviz),
             arguments=['-d', os.path.join(nav_pkg, 'config', 'nav2.rviz')],
             parameters=[{'use_sim_time': True}]),
    ])
