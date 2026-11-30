"""用 360 度扫掠数据做定位：把多帧拼成机体坐标系点云再搜位姿。"""
import json
import math
import sys

sys.path.insert(0, '/home/gdut/ros2_ws/src/wheeltec_patrol')
from wheeltec_patrol.map_store import MapStore
from wheeltec_patrol.localization_check import MapGrid

MAP_DIR = '/home/gdut/ros2_ws/maps'
MAP_ID = 'my_map'
LASER_DX, LASER_DY = 0.278, 0.200     # base_footprint -> laser（实测）
CLOUD_STEP = 6                        # 点云降采样
GRID_STEP = 1.0                       # 搜索步长（米）
ANGLE_STEP = math.radians(30.0)


def unwrap(yaws):
    out = [yaws[0]]
    for value in yaws[1:]:
        delta = value - out[-1]
        while delta > math.pi:
            delta -= 2 * math.pi
        while delta < -math.pi:
            delta += 2 * math.pi
        out.append(out[-1] + delta)
    return out


def build_cloud(samples):
    """把每一帧的端点转到"参考时刻的机体坐标系"。"""
    yaws = unwrap([s['yaw'] for s in samples])
    cloud = []
    for sample, yaw in zip(samples, yaws):
        delta = yaw - yaws[0]
        cos_d, sin_d = math.cos(-delta), math.sin(-delta)
        ranges = sample['ranges']
        for index in range(0, len(ranges), CLOUD_STEP):
            r = ranges[index]
            if not math.isfinite(r) or r < sample['range_min'] or r >= sample['range_max']:
                continue
            bearing = sample['angle_min'] + index * sample['angle_increment']
            # 机体坐标系（时刻 k）
            bx = LASER_DX + r * math.cos(bearing)
            by = LASER_DY + r * math.sin(bearing)
            # 旋回到参考时刻
            cloud.append((bx * cos_d - by * sin_d, bx * sin_d + by * cos_d))
    return cloud, yaws


def score_cloud(grid, transform, cloud, x, y, yaw):
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    width = grid.width
    distances = []
    for px, py in cloud:
        mx = x + px * cos_y - py * sin_y
        my = y + px * sin_y + py * cos_y
        cell = grid.cell_of(mx, my)
        if cell is None:
            continue
        distances.append(transform[cell[0] * width + cell[1]])
    if not distances:
        return None, 0
    distances.sort()
    return distances[len(distances) // 2], len(distances)


def main():
    data = json.load(open('/tmp/sweep.json'))
    samples = data['samples']
    print('扫掠帧数 = %d' % len(samples))
    cloud, yaws = build_cloud(samples)
    print('机体坐标系点云 = %d 点（降采样 %d 倍）' % (len(cloud), CLOUD_STEP))
    print('实测总转角 = %.1f 度' % math.degrees(yaws[-1] - yaws[0]))

    store = MapStore(MAP_DIR)
    grid = MapGrid(store.grid_item(MAP_ID))
    transform = grid.distance_transform()

    print()
    print('=== 候选位姿（360 度数据，搜索 1.0m x 30 度）===')
    best = []
    width_m = grid.width * grid.resolution
    height_m = grid.height * grid.resolution
    y = 0.5
    while y < height_m:
        x = 0.5
        while x < width_m:
            wx = grid.origin[0] + x
            wy = grid.origin[1] + y
            cell = grid.cell_of(wx, wy)
            if cell is not None and not grid.occupied_within(cell[0], cell[1], 4):
                angle = -math.pi
                while angle < math.pi:
                    median, count = score_cloud(grid, transform, cloud, wx, wy, angle)
                    if median is not None and count >= 100:
                        best.append((median, wx, wy, angle, count))
                    angle += ANGLE_STEP
            x += GRID_STEP
        y += GRID_STEP
    best.sort(key=lambda item: item[0])
    print('  候选 %d 个，中位距离分布: 最好 %.3f  最差 %.3f'
          % (len(best), best[0][0] if best else -1, best[-1][0] if best else -1))
    print()
    print('  --- 前 8 名 ---')
    for median, wx, wy, angle, count in best[:8]:
        print('    中位=%.3f  x=%7.2f y=%7.2f yaw=%7.1f 度  (n=%d)'
              % (median, wx, wy, math.degrees(angle), count))
    print()
    print('  --- 第 100 名 ---')
    if len(best) > 100:
        median, wx, wy, angle, count = best[99]
        print('    中位=%.3f  x=%.2f y=%.2f' % (median, wx, wy))

    # 与用户设置的位姿对比
    print()
    print('=== 对比：用户设置的位姿 (-3.358, -0.011, yaw=177.4度) ===')
    median, count = score_cloud(grid, transform, cloud, -3.358, -0.011, 3.097)
    print('  中位距离 = %s  (n=%d)' % ('%.3f' % median if median else '-', count))
    return 0


if __name__ == '__main__':
    sys.exit(main())
