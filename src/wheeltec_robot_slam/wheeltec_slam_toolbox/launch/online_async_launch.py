from ament_index_python.packages import get_package_share_directory
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessStart
import launch_ros.actions
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    bringup_dir = get_package_share_directory('turn_on_wheeltec_robot')
    launch_dir = os.path.join(bringup_dir, 'launch')

    wheeltec_robot = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'turn_on_wheeltec_robot.launch.py')),
    )
    wheeltec_lidar = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'wheeltec_lidar.launch.py')),
    )

    slam_toolbox_node = launch_ros.actions.Node(
            parameters=[
                    get_package_share_directory("wheeltec_slam_toolbox") + '/config/mapper_params_online_async.yaml'
            ],
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            remappings=[('odom','odom_combined')]
    )

    # 自动激活 lifecycle 节点（顺序执行：先 configure，再 activate）
    auto_activate = RegisterEventHandler(
            OnProcessStart(
                    target_action=slam_toolbox_node,
                    on_start=[
                            ExecuteProcess(
                                    cmd=['bash', '-c',
                                         'ros2 service call /slam_toolbox/change_state '
                                         'lifecycle_msgs/srv/ChangeState "{transition: {id: 1}}" '
                                         '&& sleep 1 && '
                                         'ros2 service call /slam_toolbox/change_state '
                                         'lifecycle_msgs/srv/ChangeState "{transition: {id: 3}}"'],
                                    output='screen'
                            ),
                    ]
            )
    )

    return LaunchDescription([
            wheeltec_robot, wheeltec_lidar,
            slam_toolbox_node,
            auto_activate
    ])
