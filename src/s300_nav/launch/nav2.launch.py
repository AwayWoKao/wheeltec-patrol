#!/usr/bin/env python3
"""Nav2 导航栈（本机没有 nav2_bringup，这里手工拉起全部生命周期节点）。

参数：
  map        静态地图 yaml（默认 maps/patrol_world.yaml）
  params_file Nav2 参数（默认 config/nav2_params.yaml）
  use_slam    true  = 用 slam_toolbox 提供 map->odom（不启动 map_server / amcl）
              false = 用静态地图 + AMCL 定位
  autostart   是否自动 configure + activate

速度链路：
  controller_server --(cmd_vel_nav)--> velocity_smoother --(/cmd_vel)--> Gazebo
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('s300_nav')
    nav2_bt = get_package_share_directory('nav2_bt_navigator')

    params_file = LaunchConfiguration('params_file').perform(context)
    map_yaml = LaunchConfiguration('map').perform(context)
    use_slam = LaunchConfiguration('use_slam').perform(context).lower() in ('true', '1', 'yes')
    autostart = LaunchConfiguration('autostart').perform(context).lower() in ('true', '1', 'yes')

    if not os.path.isabs(params_file):
        params_file = os.path.join(pkg, 'config', params_file)
    if not os.path.isabs(map_yaml):
        map_yaml = os.path.join(pkg, 'maps', map_yaml)
    if not os.path.exists(params_file):
        raise RuntimeError(f'找不到 Nav2 参数文件: {params_file}')
    if not use_slam and not os.path.exists(map_yaml):
        raise RuntimeError(f'找不到地图文件: {map_yaml}')

    # 行为树：默认 Nav2 原版（规划器用 GridBased/NavFn，开箱即用）；
    # 想默认走 PatrolPlanner 就传 bt_xml:=navigate_to_pose_patrol.xml
    bt_xml = LaunchConfiguration('bt_xml').perform(context)
    if not os.path.isabs(bt_xml):
        bt_xml = os.path.join(pkg, 'config', 'bt', bt_xml)
    if not os.path.exists(bt_xml):
        raise RuntimeError(f'找不到行为树文件: {bt_xml}')
    # 真车必须 use_sim_time:=false，否则节点在等 /clock，全都不会动
    use_sim = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')
    use_initial_pose = LaunchConfiguration('set_initial_pose').perform(context).lower() in ('true', '1', 'yes')
    governor = LaunchConfiguration('speed_governor').perform(context).lower() in ('true', '1', 'yes')
    monitor = LaunchConfiguration('collision_monitor').perform(context).lower() in ('true', '1', 'yes')
    if governor and monitor:
        raise RuntimeError('collision_monitor 实验档要求 speed_governor:=false')
    common = [params_file, {'use_sim_time': use_sim}]

    lifecycle_nodes = ['controller_server', 'planner_server', 'behavior_server',
                       'bt_navigator', 'waypoint_follower', 'velocity_smoother']
    nodes = []

    if monitor:
        lifecycle_nodes.append('collision_monitor')
        nodes.append(Node(package='nav2_collision_monitor', executable='collision_monitor',
                          name='collision_monitor', output='screen', parameters=common))

    if use_slam:
        lifecycle_nodes.insert(0, 'slam_toolbox')
        nodes.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node',
            name='slam_toolbox', output='screen',
            parameters=[os.path.join(pkg, 'config', 'slam_params.yaml'),
                        {'use_sim_time': use_sim}]))
    else:
        lifecycle_nodes = ['map_server', 'amcl'] + lifecycle_nodes
        nodes.append(Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen', parameters=common + [{'yaml_filename': map_yaml}]))
        nodes.append(Node(
            package='nav2_amcl', executable='amcl', name='amcl',
            output='screen', parameters=common + [{
                'set_initial_pose': use_initial_pose,
                'always_reset_initial_pose': False,
                'initial_pose.x': LaunchConfiguration('initial_pose_x'),
                'initial_pose.y': LaunchConfiguration('initial_pose_y'),
                'initial_pose.z': 0.0,
                'initial_pose.yaw': LaunchConfiguration('initial_pose_yaw'),
            }]))

    if governor:
        # 按局部代价图的车体间隙限速：开阔 0.50 / 狭小 0.35，插在 controller 与 smoother 之间
        nodes.append(Node(
            package='s300_nav', executable='speed_governor.py', name='speed_governor',
            output='screen',
            parameters=[{'use_sim_time': use_sim}]))

    nodes += [
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen', parameters=common,
             remappings=[('/cmd_vel', 'cmd_vel_nav'), ('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen', parameters=common,
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', output='screen', parameters=common,
             remappings=[('/cmd_vel', 'cmd_vel_nav'), ('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen', parameters=common + [{
                 'default_nav_to_pose_bt_xml': bt_xml,
                 'default_nav_through_poses_bt_xml': os.path.join(
                     nav2_bt, 'behavior_trees',
                     'navigate_through_poses_w_replanning_and_recovery.xml'),
             }],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen', parameters=common,
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=common,
             remappings=[('/cmd_vel', 'cmd_vel_nav_safe' if governor else 'cmd_vel_nav'),
                         ('/cmd_vel_smoothed', '/cmd_vel_smoothed' if monitor else '/cmd_vel'),
                         ('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager', output='screen',
             parameters=[{'use_sim_time': use_sim,
                          'autostart': autostart,
                          'bond_timeout': 0.0,
                          'attempt_respawn_reconnection': True,
                          'node_names': lifecycle_nodes}]),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='仿真 true；真车必须 false'),
        DeclareLaunchArgument('set_initial_pose', default_value='true',
                              description='真车传 false：等面板发 /initialpose，不要用假位姿'),
        DeclareLaunchArgument('initial_pose_x', default_value='0.0',
                              description='AMCL 初始位姿 x（仿真由 spawn 传入，真机由面板设定）'),
        DeclareLaunchArgument('initial_pose_y', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'),
        DeclareLaunchArgument('map', default_value='patrol_world.yaml'),
        DeclareLaunchArgument('params_file', default_value='nav2_params.yaml'),
        DeclareLaunchArgument('use_slam', default_value='false'),
        DeclareLaunchArgument('speed_governor', default_value='false',
                              description='true = 在 controller 与 smoother 之间插入按间隙限速的节点'),
        DeclareLaunchArgument('collision_monitor', default_value='false'),
        DeclareLaunchArgument('bt_xml', default_value='navigate_to_pose_patrol.xml',
                              description='行为树：navigate_to_pose_patrol.xml（pm 快速恢复 + '
                                          'PatrolPlanner）或 Nav2 原版绝对路径'),
        DeclareLaunchArgument('autostart', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])
