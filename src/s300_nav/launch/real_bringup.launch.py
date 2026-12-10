#!/usr/bin/env python3
"""真车拉起 s300_nav 导航栈（底盘 + 雷达 + EKF + s300 Nav2）。

与生产栈 gdut-navigation 二选一：两者都会启动底盘和 Nav2，不能同时跑。

用法：
  ros2 launch s300_nav real_bringup.launch.py
  ros2 launch s300_nav real_bringup.launch.py map:=/home/gdut/ros2_ws/maps/入厂测试_20261124.yaml
  ros2 launch s300_nav real_bringup.launch.py params_file:=config/nav2_params_escape.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    s300 = get_package_share_directory('s300_nav')
    vendor = get_package_share_directory('turn_on_wheeltec_robot')
    vendor_launch = os.path.join(vendor, 'launch')

    # 跟随 patrol 面板写下的 ACTIVE_MAP（gdut_stack.env），这样页面切地图也生效
    def _active_map():
        try:
            with open('/home/gdut/.config/gdut_stack.env', encoding='utf-8') as handle:
                for line in handle:
                    if line.startswith('ACTIVE_MAP='):
                        return line.split('=', 1)[1].strip()
        except OSError:
            pass
        return '入厂测试_20261124'

    default_map = '/home/gdut/ros2_ws/maps/' + _active_map() + '.yaml'

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params_file', default_value='nav2_params_real.yaml'),
        DeclareLaunchArgument('bt_xml', default_value=os.path.join(s300, 'config', 'bt', 'navigate_to_pose_escape.xml')),

        # odom -> odom_combined（与生产栈一致）
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='odom_to_odom_combined',
             arguments=['--frame-id', 'odom', '--child-frame-id', 'odom_combined']),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(vendor_launch, 'imu_processor.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(vendor_launch, 'turn_on_wheeltec_robot.launch.py')),
            launch_arguments={'carto_slam': 'false', 'robot_nav': 'false'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(vendor_launch, 'wheeltec_lidar.launch.py'))),

        # s300_nav 自己的 Nav2（不含 Gazebo、不含底盘）
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(s300, 'launch', 'nav2.launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'bt_xml': LaunchConfiguration('bt_xml'),
                'use_sim_time': 'false',
                'set_initial_pose': 'true',    # 先用占位位姿把栈拉起来，再由面板校正
                # 占位点必须在所有地图的空白处：《测试窄口》的 (0,0) 是墙内
                'initial_pose_x': '1.0',
                'initial_pose_y': '9.0',
            }.items()),
    ])