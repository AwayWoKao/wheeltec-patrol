"""堵转检测节点：/cmd_vel + /odom_combined -> /stall_event (std_msgs/Bool)。

用法： ros2 run gdut_patrol stall_detector
参数： stall_cmd_linear_min / stall_cmd_angular_min / stall_ratio /
      stall_seconds / stall_hold_seconds / stall_enabled
"""
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool

from .stall_detector import StallDetector


class StallDetectorNode(Node):
    def __init__(self):
        super().__init__('stall_detector')
        self.declare_parameter('stall_cmd_linear_min', 0.05)
        self.declare_parameter('stall_cmd_angular_min', 0.30)
        self.declare_parameter('stall_ratio', 0.25)
        self.declare_parameter('stall_seconds', 0.30)
        self.declare_parameter('stall_hold_seconds', 0.50)
        self.declare_parameter('stall_enabled', True)
        self.declare_parameter('stall_disp_seconds', 2.0)
        self.declare_parameter('stall_disp_min_m', 0.015)
        self.declare_parameter('stall_disp_min_rad', 0.03)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom_combined')
        self.declare_parameter('publish_hz', 20.0)

        get = lambda name: self.get_parameter(name).value  # noqa: E731
        self._detector = StallDetector(
            cmd_linear_min=get('stall_cmd_linear_min'),
            cmd_angular_min=get('stall_cmd_angular_min'),
            ratio=get('stall_ratio'),
            stall_seconds=get('stall_seconds'),
            hold_seconds=get('stall_hold_seconds'),
            enabled=bool(get('stall_enabled')),
            disp_seconds=get('stall_disp_seconds'),
            disp_min_m=get('stall_disp_min_m'),
            disp_min_rad=get('stall_disp_min_rad'),
        )
        self._cmd = (0.0, 0.0)
        self._act = (0.0, 0.0)
        self._cmd_stamp = 0.0
        self.create_subscription(Twist, get('cmd_vel_topic'), self._on_cmd, 10)
        self.create_subscription(Odometry, get('odom_topic'), self._on_odom, 20)
        self._pub = self.create_publisher(Bool, '/stall_event', 10)
        self._timer = self.create_timer(1.0 / float(get('publish_hz')), self._tick)
        self.get_logger().info('堵转检测已启动（/cmd_vel vs /odom_combined -> /stall_event）')

    def _on_cmd(self, msg):
        self._cmd = (msg.linear.x, msg.angular.z)
        self._cmd_stamp = self.get_clock().now().nanoseconds / 1e9

    def _on_odom(self, msg):
        import math
        self._act = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._detector.record_pose(p.x, p.y, yaw, self.get_clock().now().nanoseconds / 1e9)

    def _tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        # 指令超时（0.5s 没收到）按 0 处理，避免最后一帧指令被永远当成"还在指挥"
        cmd_v, cmd_w = self._cmd if now - self._cmd_stamp < 0.5 else (0.0, 0.0)
        value = self._detector.update(cmd_v, cmd_w,
                                      self._act[0], self._act[1], now)
        self._pub.publish(Bool(data=bool(value)))


def main(args=None):
    rclpy.init(args=args)
    node = StallDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass