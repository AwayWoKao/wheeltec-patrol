"""在你确认的正确位姿附近做精细搜索：判断指标是否有系统性偏移。"""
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
from wheeltec_patrol.localization_check import MapGrid


class Probe(Node):
    def __init__(self):
        super().__init__('fine_probe')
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
        return (tr.x, tr.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y),
                           1 - 2 * (q.y * q.y + q.z * q.z)))


def median_at(grid, transform, scan, x, y, yaw, step=4):
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    width = grid.width
    values = []
    for index in range(0, len(scan.ranges), step):
        r = scan.ranges[index]
        if not math.isfinite(r) or r < scan.range_min or r >= scan.range_max:
            continue
        bearing = scan.angle_min + index * scan.angle_increment
        # 激光在机体坐标系中的位置已知，这里直接把位姿当作激光位姿的近似会
        # 引入偏差，所以按 base->laser 偏移换算
        px = LX + r * math.cos(bearing)
        py = LY + r * math.sin(bearing)
        mx = x + px * cos_y - py * sin_y
        my = y + px * sin_y + py * cos_y
        cell = grid.cell_of(mx, my)
        if cell is None:
            continue
        values.append(transform[cell[0] * width + cell[1]])
    if len(values) < 20:
        return None, 0
    values.sort()
    return values[len(values) // 2], len(values)


LX, LY = 0.278, 0.200


def main():
    rclpy.init()
    node = Probe()
    deadline = time.time() + 20
    while (node.scan is None or not node.buffer.can_transform(
            'map', 'base_footprint', RclTime())) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.3)
    scan = node.scan
    base = node.pose('base_footprint')
    print('当前位姿 x=%.3f y=%.3f yaw=%.2f 度' % (base[0], base[1], math.degrees(base[2])))

    store = MapStore('/home/gdut/ros2_ws/maps')
    grid = MapGrid(store.grid_item('my_map'))
    transform = grid.distance_transform()

    here, count = median_at(grid, transform, scan, base[0], base[1], base[2])
    print('该位姿中位距离 = %s (n=%d)' % ('%.3f' % here if here else '-', count))
    print()

    print('=== 局部精细搜索：x/y ±1.5m（步长 0.1m），yaw ±30 度（步长 5 度）===')
    best = []
    dx = -1.5
    while dx <= 1.501:
        dy = -1.5
        while dy <= 1.501:
            ddeg = -30.0
            while ddeg <= 30.01:
                value, n = median_at(grid, transform, scan,
                                     base[0] + dx, base[1] + dy,
                                     base[2] + math.radians(ddeg), step=8)
                if value is not None:
                    best.append((value, dx, dy, ddeg))
                ddeg += 5.0
            dy += 0.1
        dx += 0.1
    best.sort(key=lambda item: item[0])
    print('  评估了 %d 个偏移' % len(best))
    print()
    print('  --- 前 10 名偏移 ---')
    for value, dx, dy, ddeg in best[:10]:
        print('    中位=%.3f   偏移 dx=%+.2f dy=%+.2f  dyaw=%+.0f 度' % (value, dx, dy, ddeg))
    print()
    print('  --- 最差 ---')
    value, dx, dy, ddeg = best[-1]
    print('    中位=%.3f   偏移 dx=%+.2f dy=%+.2f  dyaw=%+.0f 度' % (value, dx, dy, ddeg))
    print()
    print('=== 结论 ===')
    top = best[0]
    shift = math.hypot(top[1], top[2])
    if shift < 0.15 and abs(top[3]) < 6:
        print('  最优就在当前位姿附近（偏移 %.2fm / %.0f 度）→ 指标在局部是对的' % (shift, top[3]))
    else:
        print('  最优位姿偏移了 %.2fm / %.0f 度 → 存在系统性偏差' % (shift, top[3]))
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
