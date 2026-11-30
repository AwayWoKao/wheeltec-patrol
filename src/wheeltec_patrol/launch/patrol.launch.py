from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'maps_directory',
            default_value='/home/gdut/ros2_ws/maps',
        ),
        DeclareLaunchArgument('active_map_id', default_value='my_map'),
        DeclareLaunchArgument('web_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('robot_radius_m', default_value='0.22'),
        DeclareLaunchArgument('enable_ble_goto', default_value='false'),
        Node(
            package='wheeltec_patrol',
            executable='patrol_server',
            name='wheeltec_patrol',
            output='screen',
            parameters=[{
                'maps_directory': LaunchConfiguration('maps_directory'),
                'active_map_id': LaunchConfiguration('active_map_id'),
                'web_host': LaunchConfiguration('web_host'),
                'web_port': LaunchConfiguration('web_port'),
                'robot_radius_m': LaunchConfiguration('robot_radius_m'),
                'enable_ble_goto': LaunchConfiguration('enable_ble_goto'),
            }],
        ),
    ])
