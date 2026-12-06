#!/usr/bin/env python3
"""Gazebo 仿真基座：世界 + 机器人 + ros_gz 桥接 + TF 规范化。

  单独使用（只看仿真，不起 Nav2）：
      ros2 launch s300_sim gazebo.launch.py
      ros2 launch s300_sim gazebo.launch.py headless:=true        # 无显示器 / SSH

  一般不用单独起，Nav2 的 launch 会 include 它。

启动内容：
  1. gz sim (server [+ gui])，加载 patrol_world.sdf
  2. robot_state_publisher（从 xacro 生成 robot_description）
  3. ros_gz_sim create：把机器人放到世界里的出生点
  4. ros_gz_bridge：/clock /scan_raw /odom_raw /imu_raw /joint_states /cmd_vel
  5. gazebo_normalizer：把 gz 的怪 frame 洗成 /scan /odom /imu，并发布 odom->base_footprint
  6. static_transform_publisher：base_footprint -> base_link（恒等，车体原点就在地面）
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('s300_sim')
    gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_file = LaunchConfiguration('world').perform(context)
    world_name = LaunchConfiguration('world_name').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    software = LaunchConfiguration('software_rendering').perform(context).lower()
    robot_name = LaunchConfiguration('robot_name').perform(context)
    xacro_file = LaunchConfiguration('xacro_file').perform(context)
    enable_camera = LaunchConfiguration('enable_camera').perform(context)

    if not os.path.isabs(world_file):
        world_file = os.path.join(pkg_share, 'worlds', world_file)
    if not os.path.exists(world_file):
        raise RuntimeError(f'找不到世界文件: {world_file}')
    if not os.path.isabs(xacro_file):
        xacro_file = os.path.join(pkg_share, 'urdf', xacro_file)

    # gz sim 参数：headless 时只开 server（仍然会做离屏渲染以支持 GPU 雷达）
    gz_args = '-r -v2 ' + world_file
    if headless:
        gz_args = '-s -r -v2 ' + world_file

    # 无 GPU 驱动时（纯 CPU / 容器 / SSH），用 Mesa llvmpipe 软件渲染
    # software_rendering=auto 时：headless 就强制软件渲染（没有窗口系统可借）
    if software in ('true', 'false'):
        use_software = software == 'true'
    else:
        # auto：本机 NVIDIA 驱动未加载（Secure Boot），一律软渲染，GUI 才能起来
        use_software = True
    # 本机没加载 NVIDIA 驱动时，EGL 会先去试 NVIDIA/ZINK 然后失败（libEGL: failed to create dri2 screen），
    # gz GUI 因此起不来。强制走 Mesa llvmpipe：指定 EGL vendor + LIBGL_ALWAYS_SOFTWARE
    set_soft = ([
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('GALLIUM_DRIVER', 'llvmpipe'),
        SetEnvironmentVariable(
            '__EGL_VENDOR_LIBRARY_FILENAMES',
            '/usr/share/glvnd/egl_vendor.d/50_mesa.json'),
        SetEnvironmentVariable('LIBGL_DRIVERS_PATH', '/usr/lib/x86_64-linux-gnu/dri'),
    ] if use_software else [])

    lidar_fov = LaunchConfiguration('lidar_fov_deg').perform(context)
    xacro_cmd = Command(['xacro ', xacro_file, ' enable_camera:=', enable_camera,
                         ' lidar_fov_deg:=', lidar_fov,
                         ' max_lin_acc:=', LaunchConfiguration('max_lin_acc'),
                         ' max_ang_acc:=', LaunchConfiguration('max_ang_acc')])
    robot_description = ParameterValue(xacro_cmd, value_type=str)

    # ros_gz_bridge 的话题对：<话题>@<ros 类型>[<gz 类型>  =  gz -> ros
    #                     <话题>@<ros 类型>]<gz 类型>  =  ros -> gz
    # 传感器直接用 gz 侧原始名字，规范化节点负责变成 /scan /odom /imu
    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/scan_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        '/odom_raw@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/imu_raw@sensor_msgs/msg/Imu[gz.msgs.IMU',
        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        (f'/world/{world_name}/model/{robot_name}/link/base_link/sensor/'
         'chassis_contact/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'),
        # 仿真真值位姿（打滑测量用）：true pose vs 轮速里程计。
        # 为什么用 PoseArray 而不是 tf2_msgs/TFMessage：ros_gz_bridge 的
        # gz.msgs.Pose_V -> TFMessage 转换会丢掉 child_frame_id 和 header.stamp
        # （实测每条 transform 的 frame_id/child_frame_id 全为空、stamp=0），
        # 既没法按名字取车体也无法对时。PoseArray 保留 header.stamp，可用。
        # dynamic_pose/info 由 SceneBroadcaster 发布，消息里只有本机器人：
        # poses[0] = 模型在世界系的位姿，其余为其子 link（相对模型系的局部位姿）。
        '/world/patrol_world/dynamic_pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V',
    ]
    if enable_camera.lower() in ('true', '1', 'yes'):
        bridge_args += [
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ]

    return [
        SetEnvironmentVariable('GTK_PATH', ''),
        SetEnvironmentVariable('GTK_EXE_PREFIX', ''),
        *set_soft,
        # 让 gz 能找到本工作空间的 world / mesh
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            pkg_share + os.pathsep + os.path.expanduser('~/.gz/models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gz_sim_share, 'launch', 'gz_sim.launch.py')),
            # on_exit_shutdown 默认 false：gz GUI 在本机软件渲染下会崩，
            # 不允许它把 RViz / Nav2 一起带走（崩了还能看 RViz 定位与路径）
            launch_arguments={'gz_args': gz_args,
                              'on_exit_shutdown': LaunchConfiguration('gz_exit_shutdown')}.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        # 等 gz server 就绪再 spawn
        TimerAction(period=3.0, actions=[
            Node(package='ros_gz_sim', executable='create', name='spawn_robot',
                 output='screen',
                 arguments=['-world', world_name, '-name', robot_name,
                            '-string', xacro_cmd,
                            '-x', LaunchConfiguration('spawn_x'),
                            '-y', LaunchConfiguration('spawn_y'),
                            '-z', LaunchConfiguration('spawn_z'),
                            '-Y', LaunchConfiguration('spawn_yaw')]),
        ]),

        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='gz_bridge', output='screen', arguments=bridge_args,
             remappings=[(f'/world/{world_name}/model/{robot_name}/link/base_link/sensor/'
                          'chassis_contact/contact', '/chassis_contacts')]),

        Node(package='s300_sim', executable='gazebo_normalizer.py',
             name='gazebo_normalizer', output='screen',
             parameters=[{'use_sim_time': True,
                          'laser_frame': LaunchConfiguration('laser_frame'),
                          'imu_frame': LaunchConfiguration('imu_frame')}]),

        # base_footprint 是地面投影点，与 base_link 重合（车体原点本来就在地面）
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='tf_base_footprint', output='screen',
             arguments=['--frame-id', 'base_footprint', '--child-frame-id', 'base_link',
                        '--x', '0', '--y', '0', '--z', '0'],
             parameters=[{'use_sim_time': True}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='patrol_world.sdf',
                              description='worlds/ 目录下的世界文件名或绝对路径'),
        DeclareLaunchArgument('world_name', default_value='patrol_world',
                              description='SDF 里的 <world name>'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = 只起 gz server（无 GUI）'),
        DeclareLaunchArgument('gz_exit_shutdown', default_value='false',
                              description='gz 退出时是否同时关掉整个 launch'),
        DeclareLaunchArgument('software_rendering', default_value='auto',
                              description='auto/true/false，无 GPU 时用 llvmpipe 软件渲染'),
        DeclareLaunchArgument('robot_name', default_value='s300_robot'),
        DeclareLaunchArgument('xacro_file', default_value='s300_gz.urdf.xacro'),
        DeclareLaunchArgument('enable_camera', default_value='false'),
        DeclareLaunchArgument('max_lin_acc', default_value='1.0',
                              description='gz DiffDrive 线加速度限幅 m/s²（默认=环境验证值）'),
        DeclareLaunchArgument('max_ang_acc', default_value='2.0',
                              description='gz DiffDrive 角加速度限幅 rad/s²（默认=环境验证值）'),
        DeclareLaunchArgument('lidar_fov_deg', default_value='180',
                              description='雷达视场角；真车是 180（车尾盲区），360 仅用于对照'),
        DeclareLaunchArgument('laser_frame', default_value='laser_link'),
        DeclareLaunchArgument('imu_frame', default_value='imu_link'),
        DeclareLaunchArgument('spawn_x', default_value='-8.2',
                              description='离墙至少 1.1 m，否则膨胀半径会让车一出生就贴障'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.05'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        OpaqueFunction(function=_launch_setup),
    ])
