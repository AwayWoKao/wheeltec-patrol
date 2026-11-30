"""原地慢转：先试探性转 2 秒确认可控，成功再转整圈。"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

CMD_TOPIC = '/cmd_vel_nav'   # 经 velocity_smoother + collision_monitor 安全链
SPEED = 0.25                 # rad/s，约 25 秒转一圈
MIN_CLEARANCE = 0.35         # 任何光束近于此值就不启动


class Sweeper(Node):
    def __init__(self):
        super().__init__('rotate_sweep')
        self.pub = self.create_publisher(Twist, CMD_TOPIC, 10)
        self.yaw = None
        self.scan = None
        self.samples = []
        self.last_record = 0.0
        self.create_subscription(Odometry, '/odom_combined', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan_filtered', self.scan_cb, 10)

    def odom_cb(self, msg):
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def scan_cb(self, msg):
        self.scan = msg
        if self.yaw is None:
            return
        now = time.monotonic()
        if now - self.last_record < 0.5:
            return
        self.last_record = now
        self.samples.append({
            'yaw': self.yaw,
            'ranges': [float(v) for v in msg.ranges],
            'angle_min': msg.angle_min,
            'angle_increment': msg.angle_increment,
            'range_min': msg.range_min,
            'range_max': msg.range_max,
        })

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def command(self, wz, hold=0.3):
        msg = Twist()
        msg.angular.z = float(wz)
        end = time.monotonic() + hold
        while time.monotonic() < end and rclpy.ok():
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)

    def stop(self):
        self.command(0.0, 0.5)


def nearest_obstacle(node):
    msg = node.scan
    if msg is None:
        return None
    values = [float(r) for r in msg.ranges
              if math.isfinite(r) and r >= msg.range_min]
    return min(values) if values else None


def main():
    rclpy.init()
    node = Sweeper()
    print('等待里程计与激光...')
    deadline = time.time() + 20
    while (node.yaw is None or node.scan is None) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.3)
    if node.yaw is None or node.scan is None:
        print('失败：拿不到里程计或激光')
        rclpy.shutdown()
        return 1

    gap = nearest_obstacle(node)
    print('最近障碍物距离 = %.2f m' % (gap if gap else -1))
    if gap is not None and gap < MIN_CLEARANCE:
        print('最近障碍物 %.2f m < %.2f m，空间太窄，不启动旋转' % (gap, MIN_CLEARANCE))
        rclpy.shutdown()
        return 2
    print('空间检查通过，开始原地慢转')
    print()

    start_yaw = node.yaw
    try:
        print('--- 第一步：试探性旋转 2 秒 ---')
        node.command(0.20, 2.0)
        node.stop()
        node.spin_for(1.0)
        delta = node.yaw - start_yaw
        while delta > math.pi:
            delta -= 2 * math.pi
        while delta < -math.pi:
            delta += 2 * math.pi
        print('  2 秒后偏航变化 = %.3f rad (%.1f 度)' % (delta, math.degrees(delta)))
        if abs(delta) < 0.05:
            print('  旋转没有生效，中止（检查底盘使能/急停）')
            return 3
        print('  旋转可控 ✓  继续转完整一圈')
        print()

        print('--- 第二步：转整圈（记录每个角度的激光）---')
        accumulated = delta
        started = time.time()
        limit = 75.0
        while abs(accumulated) < 2 * math.pi and time.time() - started < limit:
            node.command(SPEED, 0.4)
            accumulated += SPEED * 0.4
            if int(time.time() - started) % 5 == 0:
                print('  已转 %.0f 度，记录 %d 帧' % (
                    math.degrees(accumulated), len(node.samples)))
        print('  累计 %.1f 度，共记录 %d 帧，用时 %.1f 秒'
              % (math.degrees(accumulated), len(node.samples), time.time() - started))
    finally:
        node.stop()
        node.stop()
        print('已发送停止指令')

    end_yaw = node.yaw
    with open('/tmp/sweep.json', 'w') as handle:
        json.dump({'start_yaw': start_yaw, 'end_yaw': end_yaw,
                   'samples': node.samples}, handle)
    print('数据已保存到 /tmp/sweep.json（%d 帧）' % len(node.samples))
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
