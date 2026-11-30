# 导航启动（slam_toolbox 定位版）
# 与 wheeltec_nav2.launch.py 的区别：定位后端由 AMCL(map_server+amcl) 换成
# slam_toolbox localization（加载序列化位姿图，实时更新栅格地图）。
#
# 结构（等价于 bringup 的 localization+navigation 两件套，仅替换定位侧）：
#   1. 底盘/IMU/雷达 bringup（与原版完全一致）
#   2. slam_toolbox localization 节点（本包 slam_toolbox_localization.yaml）
#      - 发布 /map、map->odom_combined TF、/pose
#   3. nav2_bringup/navigation_launch.py（规划器/控制器/行为树，与原版一致）
#
# 注意： 此路径不再启动 map_server —— /map 由 slam_toolbox 发布。
#
# 用法：
#   ros2 launch wheeltec_nav2 wheeltec_nav2_slam_loc.launch.py
#
# 回滚： 仍用原 AMCL 启动
#   ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py

import os,yaml
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def load_yaml(file_path: Path) -> dict:
    with open(file_path, 'r') as f:
        return yaml.safe_load(f)

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    wheeltec_robot_dir = get_package_share_directory('turn_on_wheeltec_robot')
    wheeltec_launch_dir = os.path.join(wheeltec_robot_dir, 'launch')

    wheeltec_nav_dir = get_package_share_directory('wheeltec_nav2')
    cfg_params = load_yaml(os.path.join(wheeltec_robot_dir, 'config', 'wheeltec_param.yaml'))
    car_mode = cfg_params['car_mode']
    print(f'car_mode:{car_mode}')

    param_dir = os.path.join(wheeltec_nav_dir, 'param', 'wheeltec_params')
    param_file = LaunchConfiguration('params', default=os.path.join(
        param_dir, f'param_{car_mode}.yaml'))

    # slam_toolbox 定位参数（本包随 param 目录安装）
    slam_loc_params = os.path.join(
        wheeltec_nav_dir, 'param', 'wheeltec_params', 'slam_toolbox_localization.yaml')

    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')

    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=param_file),

        # odom -> odom_combined 静态变换（EKF 用 odom_combined，Nav2 需要 odom）
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='odom_to_odom_combined',
            arguments=['--frame-id', 'odom', '--child-frame-id', 'odom_combined'],
        ),
        Node(
            name='waypoint_cycle',
            package='nav2_waypoint_cycle',
            executable='nav2_waypoint_cycle',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(wheeltec_launch_dir, 'imu_processor.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(wheeltec_launch_dir, 'turn_on_wheeltec_robot.launch.py')),
            launch_arguments={'carto_slam': 'false', 'robot_nav': 'false'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(wheeltec_launch_dir, 'wheeltec_lidar.launch.py')),
        ),

        # slam_toolbox 定位节点（lifecycle 自激活，autostart=true）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_toolbox_dir, 'launch', 'localization_launch.py')),
            launch_arguments={
                'use_sim_time': 'false',
                'slam_params_file': slam_loc_params,
                'autostart': 'True',
            }.items(),
        ),

        # Nav2 规划/控制栈（与原版 bringup 相同的 navigation_launch）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
            launch_arguments={
                'namespace': '',
                'use_sim_time': use_sim_time,
                'autostart': 'True',
                'params_file': param_file,
                'use_composition': 'False',
                'use_respawn': 'False',
            }.items(),
        ),
    ])
