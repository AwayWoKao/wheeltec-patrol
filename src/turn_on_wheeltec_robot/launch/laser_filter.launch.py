from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 斑点滤波：消除孤立噪点，同时保留真实轮廓
    filter_chain_yaml = """
scan_filter_chain:
  - name: speckle_filter
    type: laser_filters/LaserScanSpeckleFilter
    params:
      window: 2           # 检查左右各1个点（共3个点），温和
      range_filter: 0.05   # 距离差阈值（米），大于此值视为孤立点
"""
    return LaunchDescription([
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='laser_filter_node',
            output='screen',
            remappings=[('scan', '/scan')],
            parameters=[{'scan_filter_chain': filter_chain_yaml}]
        )
    ])