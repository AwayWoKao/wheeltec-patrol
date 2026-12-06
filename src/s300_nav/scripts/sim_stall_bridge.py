#!/usr/bin/env python3
"""Simulation stand-in for the real robot's stall/contact signal.

Subscribes to the Gazebo chassis contact sensor and republishes a single
boolean on /stall_event.  On the real robot this topic is produced by the
base driver from motor current + encoder speed; the behaviour tree only ever
consumes /stall_event, so the escape logic is identical in sim and on hardware.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool
from ros_gz_interfaces.msg import Contacts


class SimStallBridge(Node):
    def __init__(self):
        super().__init__('sim_stall_bridge')
        self.hold_s = float(self.declare_parameter('hold_s', 0.30).value)
        self.last_contact = None
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Contacts, 'chassis_contacts', self.on_contacts, qos)
        self.pub = self.create_publisher(Bool, 'stall_event', 10)
        self.create_timer(0.05, self.tick)
        self.active = False
        self.get_logger().info('sim_stall_bridge ready (chassis_contacts -> stall_event)')

    def on_contacts(self, msg):
        if len(msg.contacts) > 0:
            self.last_contact = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()
        active = False
        if self.last_contact is not None:
            age = (now - self.last_contact).nanoseconds / 1e9
            active = age <= self.hold_s
        if active != self.active:
            self.get_logger().info('stall_event %s' % ('true' if active else 'false'))
            self.active = active
        self.pub.publish(Bool(data=active))


def main():
    rclpy.init()
    node = SimStallBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
