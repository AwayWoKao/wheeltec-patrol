# 一键建图启动：底盘 + EKF + 激光雷达(/scan) + slam_toolbox
#
# 用法（树莓派上）：
#   ros2 launch wheeltec_mapping_bringup one_key_mapping.launch.py          # 不带 rviz
#   ros2 launch wheeltec_mapping_bringup one_key_mapping.launch.py rviz:=true  # 带 rviz2(需 DISPLAY)
#
# 包含内容（全部只启动一份，避免重复冲突）：
#   1) turn_on_wheeltec_robot.launch.py  -> base_serial(底盘串口) + wheeltec_ekf(EKF)
#                                           + joint_state_publisher + URDF(robot_state_publisher)
#   2) wheeltec_lidar.launch.py          -> lslidar X10 驱动(/scan) + laser_filter(/scan_filtered)
#   3) slam_toolbox async 建图节点        -> wheeltec 建图参数，odom 重映射 odom_combined，
#                                           lifecycle 自动 configure+activate
#   4) rviz2（可选，rviz:=true）
#
# 建图完成后（关节点之前）别忘了序列化位姿图（slam_toolbox 定位模式需要）：
#   ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
#     "{filename: '/home/gdut/ros2_ws/maps/my_map_v2'}"
#   再保存 pgm/yaml：
#   ros2 run nav2_map_server map_saver_cli -f /home/gdut/ros2_ws/maps/my_map_v2

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('wheeltec_mapping_bringup')

    wheeltec_launch_dir = os.path.join(
        get_package_share_directory('turn_on_wheeltec_robot'), 'launch')

    slam_config = os.path.join(
        get_package_share_directory('wheeltec_slam_toolbox'), 'config',
        'mapper_params_online_async.yaml')

    use_rviz = LaunchConfiguration('rviz')

    # 1) 底盘 + EKF + URDF
    chassis = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(wheeltec_launch_dir, 'turn_on_wheeltec_robot.launch.py')),
        launch_arguments={'carto_slam': 'false', 'robot_nav': 'false'}.items())

    # 2) 激光雷达 + speckle 滤波
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(wheeltec_launch_dir, 'wheeltec_lidar.launch.py')))

    # 3) slam_toolbox 建图节点（async）
    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config],
        remappings=[('odom', 'odom_combined')],
    )

    # lifecycle 自动激活：节点起来后 sleep 2 -> configure(1) -> sleep 1 -> activate(3)
    auto_activate = RegisterEventHandler(OnProcessStart(
        target_action=slam_node,
        on_start=[ExecuteProcess(cmd=[
            'bash', '-c',
            'sleep 2 && '
            'ros2 service call /slam_toolbox/change_state '
            'lifecycle_msgs/srv/ChangeState "{transition: {id: 1}}" && '
            'sleep 1 && '
            'ros2 service call /slam_toolbox/change_state '
            'lifecycle_msgs/srv/ChangeState "{transition: {id: 3}}"'
        ], output='screen')]))

    # 4) 可选 rviz2（预配置地图+点云+TF，Fixed Frame=map）
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(use_rviz),
        arguments=['-d', os.path.join(bringup_dir, 'config', 'mapping.rviz')],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='同时启动 rviz2（需要 DISPLAY，例如 MobaXterm X11 或本机桌面）'),
        chassis,
        lidar,
        slam_node,
        auto_activate,
        rviz,
    ])
