"""指标对比实验：命中率 vs 端点到最近障碍的距离。"""
import math
import random
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time as RclTime
from sensor_msgs.msg import LaserScan
import tf2_ros

sys.path.insert(0, '/home/gdut/ros2_ws/src/wheeltec_patrol')
from wheeltec_patrol.map_store import MapStore

MAP_DIR = '/home/gdut/ros2_ws/maps'
MAP_ID = 'my_map'


def distance_transform(grid):
    """两遍 chamfer 距离变换：每格到最近障碍格的距离（单位：格）。"""
    width, height = grid.width, grid.height
    occ = grid.occupied_mask()
    INF = 1e9
    dist = [0.0 if occ[i] else INF for i in range(width * height)]
    diag = 1.41421356
    for row in range(height):
        base = row * width
        for col in range(width):
            i = base + col
            best = dist[i]
            if row > 0:
                up = i - width
                if dist[up] + 1.0 < best: best = dist[up] + 1.0
                if col > 0 and dist[up - 1] + diag < best: best = dist[up - 1] + diag
                if col < width - 1 and dist[up + 1] + diag < best: best = dist[up + 1] + diag
            if col > 0 and dist[i - 1] + 1.0 < best: best = dist[i - 1] + 1.0
            dist[i] = best
    for row in range(height - 1, -1, -1):
        base = row * width
        for col in range(width - 1, -1, -1):
            i = base + col
            best = dist[i]
            if row < height - 1:
                down = i + width
                if dist[down] + 1.0 < best: best = dist[down] + 1.0
                if col > 0 and dist[down - 1] + diag < best: best = dist[down - 1] + diag
                if col < width - 1 and dist[down + 1] + diag < best: best = dist[down + 1] + diag
            if col < width - 1 and dist[i + 1] + 1.0 < best: best = dist[i + 1] + 1.0
            dist[i] = best
    return dist


def endpoint_distances(grid, dist, scan, laser_pose, step=4):
    """返回每个有效端点到最近障碍的距离（米）。"""
    pose_x, pose_y, pose_yaw = laser_pose
    out = []
    cap = scan.range_max
    for index in range(0, len(scan.ranges), step):
        r = scan.ranges[index]
        if not math.isfinite(r) or r < scan.range_min or r >= cap:
            continue
        angle = pose_yaw + scan.angle_min + index * scan.angle_increment
        x = pose_x + r * math.cos(angle)
        y = pose_y + r * math.sin(angle)
        cell = grid.cell_of(x, y)
        if cell is None:
            out.append(None)          # 地图外，单独统计
            continue
        out.append(dist[cell[0] * grid.width + cell[1]] * grid.resolution)
    return out


def summarise(grid, dist, scan, laser_pose, label):
    values = endpoint_distances(grid, dist, scan, laser_pose)
    inside = [v for v in values if v is not None]
    outside = len(values) - len(inside)
    if not inside:
        print('  %-28s 无地图内端点' % label)
        return None
    inside_sorted = sorted(inside)
    median = inside_sorted[len(inside_sorted) // 2]
    p90 = inside_sorted[int(len(inside_sorted) * 0.9)]
    hits15 = sum(1 for v in inside if v <= 0.15) / len(inside)
    hits25 = sum(1 for v in inside if v <= 0.25) / len(inside)
    hits40 = sum(1 for v in inside if v <= 0.40) / len(inside)
    print('  %-28s n=%3d 中位数=%.3f 均值=%.3f p90=%.3f | 命中率 0.15m=%.2f 0.25m=%.2f 0.40m=%.2f | 图外=%d'
          % (label, len(inside), median, sum(inside) / len(inside), p90,
             hits15, hits25, hits40, outside))
    return {'median': median, 'hits25': hits25}


class Probe(Node):
    def __init__(self):
        super().__init__('loc_probe2')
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


def main():
    rclpy.init()
    node = Probe()
    deadline = time.time() + 20
    while (node.scan is None or not node.buffer.can_transform(
            'map', 'base_footprint', RclTime())) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.3)
    scan = node.scan
    store = MapStore(MAP_DIR)
    grid = MapGrid_like = None
    from wheeltec_patrol.localization_check import MapGrid
    grid = MapGrid(store.grid_item(MAP_ID))
    print('地图 %dx%d  分辨率 %.3f' % (grid.width, grid.height, grid.resolution))
    started = time.time()
    dist = distance_transform(grid)
    print('距离变换用时 %.2f 秒' % (time.time() - started))

    base = node.pose('base_footprint')
    laser = node.pose(scan.header.frame_id)
    off = (laser[0] - base[0], laser[1] - base[1], laser[2] - base[2])
    print()
    print('=== 当前 AMCL 位姿 x=%.2f y=%.2f ===' % (base[0], base[1]))
    summarise(grid, dist, scan, laser, 'AMCL 当前位置')

    print()
    print('=== 上一轮搜索的前 5 名 ===')
    tops = [(-4.21, 1.97, 30.0), (-1.21, -3.03, 90.0), (-3.21, 1.97, 60.0),
            (-15.21, -1.03, -180.0), (-4.21, -5.03, -180.0)]
    for x, y, deg in tops:
        yaw = math.radians(deg)
        lx = x + off[0] * math.cos(yaw) - off[1] * math.sin(yaw)
        ly = y + off[0] * math.sin(yaw) + off[1] * math.cos(yaw)
        summarise(grid, dist, scan, (lx, ly, yaw + off[2]),
                  'x=%.2f y=%.2f yaw=%.0f' % (x, y, deg))

    print()
    print('=== 随机乱放的 5 个位姿（应当明显更差）===')
    rng = random.Random(7)
    for _ in range(5):
        while True:
            x = rng.uniform(grid.origin[0], grid.origin[0] + grid.width * grid.resolution)
            y = rng.uniform(grid.origin[1], grid.origin[1] + grid.height * grid.resolution)
            cell = grid.cell_of(x, y)
            if cell and not grid.occupied_within(cell[0], cell[1], 4):
                break
        yaw = rng.uniform(-math.pi, math.pi)
        lx = x + off[0] * math.cos(yaw) - off[1] * math.sin(yaw)
        ly = y + off[0] * math.sin(yaw) + off[1] * math.cos(yaw)
        summarise(grid, dist, scan, (lx, ly, yaw + off[2]), '随机 x=%.1f y=%.1f' % (x, y))
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
