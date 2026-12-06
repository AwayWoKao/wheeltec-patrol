#!/usr/bin/env python3
"""Gazebo ↔ ROS 2 数据规范化节点。

为什么需要它？
  gz-sim 里的传感器 / 里程计消息使用「作用域实体名」作为 frame_id，例如
      sensor: s300_robot::base_link::lidar
      odom  : s300_robot/odom -> s300_robot/base_link
  这种 frame 名字在 Nav2 / AMCL / RViz 里是无法直接用的。本节点把原始话题
  （/scan_raw、/odom_raw、/imu_raw，由 ros_gz_bridge 转发）清洗成标准话题：

      /scan_raw  -> /scan   (header.frame_id = laser_link)
      /odom_raw  -> /odom   (frame_id = odom, child_frame_id = base_footprint, z 归零)
                      同时发布 TF  odom -> base_footprint
      /imu_raw   -> /imu    (header.frame_id = imu_link)

  另外给 gz 里程计补上合理的协方差，方便以后接 robot_localization。
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster


class GazeboNormalizer(Node):
    def __init__(self):
        super().__init__('gazebo_normalizer')

        self.declare_parameter('laser_frame', 'laser_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_odom_tf', True)
        self.declare_parameter('scan_topic_in', '/scan_raw')
        self.declare_parameter('odom_topic_in', '/odom_raw')
        self.declare_parameter('imu_topic_in', '/imu_raw')

        p = self.get_parameter
        self.laser_frame = p('laser_frame').value
        self.imu_frame = p('imu_frame').value
        self.odom_frame = p('odom_frame').value
        self.base_frame = p('base_frame').value
        self.publish_odom_tf = p('publish_odom_tf').value

        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 20)
        self.imu_pub = self.create_publisher(Imu, '/imu', qos_profile_sensor_data)

        self.create_subscription(LaserScan, p('scan_topic_in').value,
                                 self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('odom_topic_in').value, self.on_odom, 20)
        self.create_subscription(Imu, p('imu_topic_in').value, self.on_imu,
                                 qos_profile_sensor_data)
        self.tf_broadcaster = TransformBroadcaster(self)

        self._warned_scan = False
        self._warned_odom = False
        self.get_logger().info(
            f'Gazebo 数据规范化已启动: /scan->{self.laser_frame}, '
            f'/odom->({self.odom_frame}->{self.base_frame}), /imu->{self.imu_frame}')

    # ------------------------------------------------------------ 激光雷达
    def on_scan(self, msg: LaserScan):
        if not self._warned_scan and msg.header.frame_id != self.laser_frame:
            self.get_logger().info(
                f'激光雷达原始 frame "{msg.header.frame_id}" -> "{self.laser_frame}"')
            self._warned_scan = True
        msg.header.frame_id = self.laser_frame
        self.scan_pub.publish(msg)

    # ------------------------------------------------------------ IMU
    def on_imu(self, msg: Imu):
        msg.header.frame_id = self.imu_frame
        self.imu_pub.publish(msg)

    # ------------------------------------------------------------ 里程计 + TF
    def on_odom(self, msg: Odometry):
        if not self._warned_odom:
            self.get_logger().info(
                f'里程计原始 frame "{msg.header.frame_id}" / '
                f'"{msg.child_frame_id}" -> "{self.odom_frame}" / "{self.base_frame}"')
            self._warned_odom = True

        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        # gz 差速插件的里程计本来就是 2D 的（z 恒为 0），这里再兜一层保险
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        # 四元数归一化（gz 会给出带噪声的 z/w）
        qz, qw = msg.pose.pose.orientation.z, msg.pose.pose.orientation.w
        norm = (qz * qz + qw * qw) ** 0.5
        if norm > 1e-6:
            msg.pose.pose.orientation.z = qz / norm
            msg.pose.pose.orientation.w = qw / norm
        else:
            msg.pose.pose.orientation.z = 0.0
            msg.pose.pose.orientation.w = 1.0

        # gz 不填协方差，补一个「轮式里程计」的典型值，供 robot_localization 使用
        if msg.pose.covariance[0] == 0.0:
            msg.pose.covariance[0] = 0.02 ** 2   # x
            msg.pose.covariance[7] = 0.02 ** 2   # y
            msg.pose.covariance[35] = 0.03 ** 2  # yaw
        if msg.twist.covariance[0] == 0.0:
            msg.twist.covariance[0] = 0.02 ** 2
            msg.twist.covariance[35] = 0.05 ** 2

        self.odom_pub.publish(msg)
        if self.publish_odom_tf:
            t = TransformStamped()
            t.header = msg.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x = msg.pose.pose.position.x
            t.transform.translation.y = msg.pose.pose.position.y
            t.transform.translation.z = 0.0
            t.transform.rotation = msg.pose.pose.orientation
            self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = GazeboNormalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
