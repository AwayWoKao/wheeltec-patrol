#!/usr/bin/env python3
"""巡逻过程记录器：把 /amcl_pose 轨迹和 /patrol/* 事件写成 CSV / 日志。

典型用法（仿真已经在跑）：
    python3 src/s300_nav/tools/monitor_patrol.py 400 /tmp/patrol_run

产物：
    /tmp/patrol_run_traj.csv      t,x,y,yaw（每 0.5 s 一条）
    /tmp/patrol_run_events.log    状态 / 当前路径点 / 摘要 的时间线

配合 analyze_patrol_trajectory.py 可以自动判断「有没有穿墙、离障碍最近多远」。
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from std_msgs.msg import String


class PatrolMonitor(Node):
    def __init__(self, traj_path, log_path):
        super().__init__('patrol_monitor')
        self.traj = open(traj_path, 'w')
        self.log = open(log_path, 'w')
        self.traj.write('t,x,y,yaw\n')
        self.t0 = time.time()
        self.last_pose_t = 0.0
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.on_pose, 10)
        for topic in ('/patrol/state', '/patrol/current_waypoint', '/patrol/status'):
            self.create_subscription(String, topic,
                                     lambda m, t=topic: self.on_msg(t, m), 10)

    def on_pose(self, msg):
        t = time.time() - self.t0
        if t - self.last_pose_t < 0.5:
            return
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.traj.write(f'{t:.2f},{p.position.x:.3f},{p.position.y:.3f},{yaw:.3f}\n')
        self.traj.flush()
        self.last_pose_t = t

    def on_msg(self, topic, msg):
        self.log.write(f'{time.time() - self.t0:8.1f}s {topic:28s} {msg.data}\n')
        self.log.flush()

    def close(self):
        self.traj.close()
        self.log.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('duration', type=float, help='记录时长（秒）')
    ap.add_argument('out_prefix', help='输出文件前缀，如 /tmp/patrol_run')
    args = ap.parse_args()

    rclpy.init()
    node = PatrolMonitor(args.out_prefix + '_traj.csv', args.out_prefix + '_events.log')
    t0 = time.time()
    try:
        while time.time() - t0 < args.duration and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    node.close()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    print(f'[OK] {args.out_prefix}_traj.csv / _events.log')


if __name__ == '__main__':
    main()
