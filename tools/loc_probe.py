"""决定性实验：用一帧真实激光在地图上搜位姿，验证体检的区分能力。"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time as RclTime
from sensor_msgs.msg import LaserScan
import tf2_ros

sys.path.insert(0, '/home/gdut/ros2_ws/src/wheeltec_patrol')
from wheeltec_patrol.map_store import MapStore
from wheeltec_patrol.localization_check import (
    MapGrid, evaluate_localization, scan_endpoints)

MAP_DIR = '/home/gdut/ros2_ws/maps'
MAP_ID = 'my_map'


class Probe(Node):
    def __init__(self):
        super().__init__('loc_probe')
        self.scan = None
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.create_subscription(LaserScan, '/scan_filtered', self.cb, 10)

    def cb(self, msg):
        if self.scan is None:
            self.scan = msg

    def pose(self, target, reference='map'):
        t = self.buffer.lookup_transform(reference, target, RclTime())
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return (tr.x, tr.y, yaw)


def score_at(grid, scan, laser_pose, step=4):
    endpoints, stats = scan_endpoints(
        laser_pose, scan.ranges, scan.angle_min, scan.angle_increment,
        scan.range_min, scan.range_max, beam_step=step)
    result = evaluate_localization(grid, endpoints, True, min_beams=20)
    return result, stats


def main():
    rclpy.init()
    node = Probe()
    deadline = time.time() + 20
    while (node.scan is None or not node.buffer.can_transform(
            'map', 'base_footprint', RclTime())) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.3)
    if node.scan is None:
        print('没有激光数据')
        return 1
    scan = node.scan

    store = MapStore(MAP_DIR)
    grid = MapGrid(store.grid_item(MAP_ID))
    print('地图 %dx%d  分辨率 %.3f  原点 %s' % (
        grid.width, grid.height, grid.resolution, grid.origin))

    base = node.pose('base_footprint')
    laser = node.pose(scan.header.frame_id)
    offset = (laser[0] - base[0], laser[1] - base[1],
              math.atan2(math.sin(laser[2] - base[2]),
                         math.cos(laser[2] - base[2])))
    print('AMCL 当前位姿 x=%.3f y=%.3f yaw=%.3f deg' % (
        base[0], base[1], math.degrees(base[2])))
    print('base->laser 偏移 dx=%.3f dy=%.3f dyaw=%.2f deg' % (
        offset[0], offset[1], math.degrees(offset[2])))

    now_result, stats = score_at(grid, scan, laser)
    print()
    print('=== 当前 AMCL 位姿下的得分 ===')
    print('  吻合度 = %.3f   命中/有效 = %s/%s   地图内 = %s   地图外 = %s'
          % (now_result['score'] or 0, now_result['hits'],
             now_result['considered'], now_result.get('in_map'),
             now_result['off_map']))
    print('  判定 = %s  (%s)' % (now_result['verdict'], now_result['reason']))

    print()
    print('=== 全图位姿搜索（1.0m x 30度高阶搜索）===')
    best = []
    width_m = grid.width * grid.resolution
    height_m = grid.height * grid.resolution
    started = time.time()
    tried = 0
    y = 0.5
    while y < height_m:
        x = 0.5
        while x < width_m:
            wx = grid.origin[0] + x
            wy = grid.origin[1] + y
            cell = grid.cell_of(wx, wy)
            if cell is not None and not grid.occupied_within(cell[0], cell[1], 4):
                for k in range(12):
                    ryaw = -math.pi + k * (math.pi / 6.0)
                    lx = wx + offset[0] * math.cos(ryaw) - offset[1] * math.sin(ryaw)
                    ly = wy + offset[0] * math.sin(ryaw) + offset[1] * math.cos(ryaw)
                    result, _ = score_at(grid, scan, (lx, ly, ryaw + offset[2]), step=8)
                    tried += 1
                    if result['score'] is not None and result['considered'] >= 20:
                        best.append((result['score'], wx, wy, ryaw, result))
            x += 1.0
        y += 1.0
    best.sort(key=lambda item: -item[0])
    print('  搜索了 %d 个候选位姿，用时 %.1f 秒' % (tried, time.time() - started))
    print('  得分分布: 最高 %.3f  最低 %.3f' % (
        best[0][0] if best else 0, best[-1][0] if best else 0))
    print()
    print('  --- 前 5 名 ---')
    for score, wx, wy, ryaw, result in best[:5]:
        print('    %.3f  x=%.2f y=%.2f yaw=%6.1f deg   (命中 %s/%s)'
              % (score, wx, wy, math.degrees(ryaw),
                 result['hits'], result['considered']))
    if best:
        top = best[0]
        dx = top[1] - base[0]
        dy = top[2] - base[1]
        print()
        print('  最佳位姿与 AMCL 当前位置相差 %.2f m' % math.hypot(dx, dy))
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
