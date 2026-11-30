#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class SpeckleFilterNode(Node):
    def __init__(self):
        super().__init__('laser_filter_node')
        # 参数
        self.declare_parameter('window', 3)
        self.declare_parameter('range_filter', 0.1)
        self.window = self.get_parameter('window').value
        self.range_filter = self.get_parameter('range_filter').value

        # 订阅和发布
        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.pub = self.create_publisher(LaserScan, '/scan_filtered', 10)

        self.get_logger().info(f'SpeckleFilter started: window={self.window}, range_filter={self.range_filter}')

    def scan_callback(self, msg):
        # 复制消息
        filtered = LaserScan()
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.time_increment = msg.time_increment
        filtered.scan_time = msg.scan_time
        filtered.range_min = msg.range_min
        filtered.range_max = msg.range_max
        filtered.intensities = msg.intensities

        ranges = list(msg.ranges)
        n = len(ranges)
        filtered_ranges = [float('inf')] * n

        # 对每个点应用斑点滤波
        for i in range(n):
            if math.isinf(ranges[i]) or math.isnan(ranges[i]):
                continue
            # 检查左右 window 个点
            is_isolated = True
            for j in range(1, self.window + 1):
                left_idx = (i - j) % n
                right_idx = (i + j) % n
                # 如果左右点有效且距离差小于阈值，则不是孤立点
                if not math.isinf(ranges[left_idx]) and not math.isnan(ranges[left_idx]):
                    if abs(ranges[i] - ranges[left_idx]) < self.range_filter:
                        is_isolated = False
                        break
                if not math.isinf(ranges[right_idx]) and not math.isnan(ranges[right_idx]):
                    if abs(ranges[i] - ranges[right_idx]) < self.range_filter:
                        is_isolated = False
                        break
            if is_isolated:
                filtered_ranges[i] = float('inf')  # 删除孤立点
            else:
                filtered_ranges[i] = ranges[i]

        filtered.ranges = filtered_ranges
        self.pub.publish(filtered)

def main(args=None):
    rclpy.init(args=args)
    node = SpeckleFilterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
