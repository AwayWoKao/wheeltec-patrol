"""定位体检的单元测试（不依赖 ROS）。"""
from wheeltec_patrol.localization_check import (
    VERDICT_GOOD, VERDICT_LOST, VERDICT_UNKNOWN, VERDICT_WEAK, VERDICT_WRONG,
    LocalizationMonitor, MapGrid, evaluate_localization, scan_endpoints,
)


def make_grid_item(pixels, width, height, resolution=0.05,
                   origin=(0.0, 0.0, 0.0), maximum=255, negate=0,
                   occupied_thresh=0.65, free_thresh=0.196, map_id='test'):
    """构造一个 MapStore 风格的地图项：0=黑=占用，255=白=空闲。"""
    return {
        'id': map_id, 'width': width, 'height': height,
        'resolution': resolution, 'origin': list(origin),
        'maximum': maximum, 'negate': negate, 'pixels': bytes(pixels),
        'occupied_thresh': occupied_thresh, 'free_thresh': free_thresh,
    }


def walled_item(size=40):
    """四周一圈墙、内部全空的方形地图项。"""
    pixels = [255] * (size * size)
    for index in range(size):
        pixels[index] = 0                        # 上边（图像第 0 行）
        pixels[(size - 1) * size + index] = 0    # 下边
        pixels[index * size] = 0                 # 左边
        pixels[index * size + size - 1] = 0      # 右边
    return make_grid_item(pixels, size, size)


def walled_grid(size=40):
    return MapGrid(walled_item(size))


def free_item(size=40):
    return make_grid_item([255] * (size * size), size, size)


class FakeMapStore(object):
    def __init__(self, item):
        self.item = item

    def grid_item(self, _map_id):
        return self.item


class FakeScan(object):
    """LaserScan 的鸭子类型替身（含真实消息一定有的角度字段）。"""

    def __init__(self, ranges, angle_min=0.0, angle_increment=0.1,
                 range_min=0.1, range_max=10.0, angle_max=None):
        self.ranges = list(ranges)
        self.angle_min = angle_min
        self.angle_increment = angle_increment
        self.range_min = range_min
        self.range_max = range_max
        self.angle_max = (angle_min + angle_increment * (len(self.ranges) - 1)
                          if angle_max is None else angle_max)


class Clock(object):
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


# ───────────────────────── 栅格 ─────────────────────────

def test_cell_of_uses_origin_and_flips_rows():
    grid = MapGrid(make_grid_item([255] * 100, 10, 10))
    assert grid.cell_of(0.25, 0.25) == (4, 5)
    # y 轴向上、图像行向下：y 越大行号越小
    assert grid.cell_of(0.25, 0.45)[0] == 0
    # y=0.05 落在第 1 行格（0.05~0.10），翻转后图像行号 10-1-1=8
    assert grid.cell_of(0.05, 0.05) == (8, 1)


def test_cell_of_rejects_out_of_bounds():
    grid = MapGrid(make_grid_item([255] * 100, 10, 10))
    assert grid.cell_of(-0.01, 0.25) is None
    assert grid.cell_of(0.25, -0.01) is None
    assert grid.cell_of(0.6, 0.25) is None      # 10 * 0.05 = 0.5m 宽
    assert grid.cell_of(0.25, 0.6) is None


def test_cell_of_honours_origin_offset():
    grid = MapGrid(make_grid_item([255] * 100, 10, 10, origin=(-1.0, -2.0, 0.0)))
    assert grid.cell_of(-1.0 + 0.25, -2.0 + 0.25) == (4, 5)


def test_occupied_mask_and_neighbourhood():
    grid = walled_grid()
    assert grid.is_occupied(0, 5) is True        # 上边墙
    assert grid.is_occupied(20, 20) is False     # 内部空地
    assert grid.occupied_within(0, 5, 0) is True
    assert grid.occupied_within(1, 5, 1) is True   # 一格内摸到墙
    assert grid.occupied_within(3, 20, 1) is False
    assert grid.occupied_within(2, 20, 2) is True   # 半径 2 会摸到第 0 行的墙
    assert grid.occupied_within(4, 20, 2) is False  # 再往内一格就够不着了
    assert grid.occupied_within(2, 2, 2) is True    # 角落


# ───────────────────────── 光束投影 ─────────────────────────

def test_scan_endpoints_basic_projection():
    endpoints, stats = scan_endpoints(
        (0.0, 0.0, 0.0), [1.0, 2.0], 0.0, 1.5707963267948966,
        range_min=0.15, range_max=10.0)
    assert len(endpoints) == 2
    assert abs(endpoints[0][0] - 1.0) < 1e-6 and abs(endpoints[0][1]) < 1e-6
    assert abs(endpoints[1][0]) < 1e-6 and abs(endpoints[1][1] - 2.0) < 1e-6
    assert stats['skipped'] == 0
    assert stats['valid'] == 2
    assert stats['sampled'] == 2


def test_scan_endpoints_skips_invalid_readings():
    ranges = [1.0, float('inf'), float('nan'), 0.05, 50.0]
    endpoints, stats = scan_endpoints(
        (0.0, 0.0, 0.0), ranges, 0.0, 0.1, range_min=0.15, range_max=10.0)
    assert len(endpoints) == 1          # 只有第一条有效
    assert stats['skipped'] == 4        # inf / nan / 太近 / 超量程
    assert stats['valid'] == 1


def test_scan_endpoints_respects_beam_step_and_range_cap():
    ranges = [1.0, 1.0, 1.0, 1.0]
    endpoints, stats = scan_endpoints(
        (0.0, 0.0, 0.0), ranges, 0.0, 0.1, 0.15, 10.0, beam_step=2)
    assert len(endpoints) == 2
    assert stats['sampled'] == 2        # 只统计抽样到的光束
    endpoints, _ = scan_endpoints(
        (0.0, 0.0, 0.0), [2.0], 0.0, 0.1, 0.15, 10.0, max_usable_range=1.5)
    assert endpoints == []


def test_scan_endpoints_uses_laser_pose():
    endpoints, _ = scan_endpoints(
        (10.0, 20.0, 1.5707963267948966), [1.0], 0.0, 0.1, 0.15, 10.0)
    assert abs(endpoints[0][0] - 10.0) < 1e-6
    assert abs(endpoints[0][1] - 21.0) < 1e-6


def test_scan_coverage_measures_real_field_of_view():
    """模拟本车真实配置：驱动把 90°~270° 裁掉（填 inf），

    但 LaserScan 的 angle_min/angle_max 仍然写 ±π。
    所以"声明的视场角"是 360°，而实际可用只有 180° —— 必须实测覆盖。
    """
    import math as _math
    total = 360
    angle_min = -_math.pi
    increment = 2.0 * _math.pi / total
    ranges = []
    for index in range(total):
        degree = _math.degrees(angle_min + index * increment) % 360.0
        ranges.append(float('inf') if 90.0 <= degree < 270.0 else 1.0)
    endpoints, stats = scan_endpoints(
        (0.0, 0.0, 0.0), ranges, angle_min, increment, 0.15, 12.0)
    assert stats['total'] == 360
    assert stats['valid'] == 180
    assert abs(stats['covered_deg'] - 180.0) <= 10.0
    # 声明 360°、实测 180°：这正是不能拿 angle_min/max 当视场角的原因
    assert abs(_math.degrees(2.0 * _math.pi) - 360.0) < 1e-9


# ───────────────────────── 判定 ─────────────────────────

def _border_endpoints(grid, count=60):
    """在墙内侧生成一批一定命中障碍物的端点。"""
    points = []
    for index in range(count):
        offset = 0.1 + (index % 10) * 0.1
        points.append((0.05, offset))     # 贴着左边墙
    return points


def _empty_endpoints(count=60):
    """在空地中央生成一批远离任何障碍物的端点。"""
    return [(1.0 + (index % 5) * 0.02, 1.0 + (index // 5) * 0.02)
            for index in range(count)]


def test_evaluate_reports_good_when_beams_hit_walls():
    grid = walled_grid()
    result = evaluate_localization(grid, _border_endpoints(grid), True,
                                   hit_tolerance_m=0.15, min_beams=10)
    assert result['verdict'] == VERDICT_GOOD
    assert result['score'] == 1.0
    assert result['median_distance_m'] <= 0.12
    assert result['hit_ratio'] >= 0.70


def test_evaluate_needs_both_median_and_hit_ratio_to_be_good():
    """只靠中位距离会误报：命中率不达标时不能判良好（本车实测踩过）。"""
    grid = walled_grid()
    # 中位距离很小（都贴在墙边），但只有 55% 的端点在容差内
    near = _endpoints_at_distance_from_left_wall(55, 0.05)
    off = _endpoints_at_distance_from_left_wall(45, 0.30)
    result = evaluate_localization(grid, near + off, True,
                                   hit_tolerance_m=0.15, min_beams=10)
    assert result['median_distance_m'] <= 0.12      # 中位很漂亮
    assert result['hit_ratio'] < 0.70               # 但命中率不够
    assert result['verdict'] == VERDICT_WEAK


def test_evaluate_reports_lost_when_beams_hit_nothing():
    grid = walled_grid()
    result = evaluate_localization(grid, _empty_endpoints(), True,
                                   hit_tolerance_m=0.15, min_beams=10)
    assert result['verdict'] == VERDICT_LOST
    assert result['score'] == 0.0
    # 空地中央离最近的墙约 1m —— 中位距离把"明显错了"区分得很清楚
    assert result['median_distance_m'] > 0.45


def test_evaluate_wrong_pose_overrides_score():
    grid = walled_grid()
    result = evaluate_localization(grid, _border_endpoints(grid), False,
                                   min_beams=10)
    assert result['verdict'] == VERDICT_WRONG
    assert '障碍物' in result['reason']


def test_evaluate_needs_enough_beams():
    grid = walled_grid()
    result = evaluate_localization(grid, [(0.05, 0.1)], True, min_beams=40)
    assert result['verdict'] == VERDICT_UNKNOWN
    assert result['score'] is None


def test_evaluate_ignores_off_map_endpoints():
    grid = walled_grid()
    # 60 条命中 + 40 条打在地图外：分母只算地图内的
    endpoints = _border_endpoints(grid, 60) + [(99.0, 99.0)] * 40
    result = evaluate_localization(grid, endpoints, True, min_beams=10)
    assert result['off_map'] == 40
    assert result['in_map'] == 60
    assert result['score'] == 1.0
    assert result['verdict'] == VERDICT_GOOD


def _endpoints_at_distance_from_left_wall(count, distance_m, height=1.0):
    """在离左墙固定距离处生成端点（左墙在 col 0）。"""
    return [(distance_m, 0.2 + (index % 20) * 0.03) for index in range(count)]


def test_evaluate_weak_in_between():
    """一半端点贴墙、一半离墙 0.30m：中位距离落在存疑区间。"""
    grid = walled_grid()
    on_wall = _endpoints_at_distance_from_left_wall(30, 0.05)
    near_wall = _endpoints_at_distance_from_left_wall(40, 0.30)
    far_away = _endpoints_at_distance_from_left_wall(30, 1.00)
    result = evaluate_localization(grid, on_wall + near_wall + far_away, True,
                                   min_beams=10)
    assert 0.12 < result['median_distance_m'] <= 0.45, result['median_distance_m']
    assert result['verdict'] == VERDICT_WEAK


# ───────────────────────── 体检器 ─────────────────────────

def _monitor(item, clock=None, **overrides):
    options = {
        'robot_radius_m': 0.22, 'hit_tolerance_m': 0.15,
        'good_median_m': 0.12, 'good_hit_ratio': 0.70,
        'weak_median_m': 0.45, 'weak_hit_ratio': 0.30, 'min_beams': 10,
        'confirm_updates': 3, 'stale_seconds': 3.0, 'beam_step': 1,
    }
    options.update(overrides)
    return LocalizationMonitor(FakeMapStore(item), 'test',
                               clock=clock or Clock(), **options)


def test_monitor_requires_confirmation_before_publishing():
    # 全空地图 + 短距离扫描：端点落在空地中央，一定判为丢失
    monitor = _monitor(free_item())
    scan = FakeScan([0.3] * 20, angle_min=0.0, angle_increment=0.3)
    pose = (1.0, 1.0, 0.0)
    assert monitor.status()['verdict'] == VERDICT_UNKNOWN
    monitor.update(pose, scan, (1.0, 1.0, 0.0))
    monitor.update(pose, scan, (1.0, 1.0, 0.0))
    assert monitor.status()['verdict'] == VERDICT_UNKNOWN   # 还没连续够 3 次
    monitor.update(pose, scan, (1.0, 1.0, 0.0))
    assert monitor.status()['verdict'] == VERDICT_LOST


def test_monitor_wrong_pose_takes_effect_immediately():
    monitor = _monitor(walled_item())
    # 把车放在左墙里（x∈[0,0.05) 是墙）
    monitor.update((0.025, 1.0, 0.0), FakeScan([1.0] * 20), (0.025, 1.0, 0.0))
    assert monitor.status()['verdict'] == VERDICT_WRONG


def test_monitor_reports_unknown_when_data_is_stale():
    clock = Clock()
    monitor = _monitor(free_item(), clock=clock)
    monitor.update((1.0, 1.0, 0.0), FakeScan([1.0] * 20), (1.0, 1.0, 0.0))
    clock.now += 10.0
    status = monitor.status()
    assert status['verdict'] == VERDICT_UNKNOWN
    assert '中断' in status['detail']


def test_monitor_reports_real_scan_geometry():
    """视场角不能靠假设：必须把激光实测几何原样报出来。"""
    import math as _math
    monitor = _monitor(free_item())
    # 覆盖 -90°~+90°（约 180°），其余填 inf —— 模拟被驱动裁掉的一半
    total = 360
    angle_min = -_math.pi
    increment = 2.0 * _math.pi / total
    ranges = []
    for index in range(total):
        degree = _math.degrees(angle_min + index * increment) % 360.0
        ranges.append(float('inf') if 90.0 <= degree < 270.0 else 1.0)
    scan = FakeScan(ranges, angle_min=angle_min, angle_increment=increment)
    monitor.update((1.0, 1.0, 0.0), scan, (1.0, 1.0, 0.0))
    geometry = monitor.status()['scan']
    assert geometry['total'] == 360
    assert geometry['valid'] == 180
    assert abs(geometry['covered_deg'] - 180.0) <= 10.0
    # 驱动/消息声明的接近整圈，实测只有一半 —— 两者必须分开报
    assert geometry['declared_fov_deg'] > 350.0
    assert geometry['covered_deg'] < 200.0
    assert geometry['beam_step'] == 1


def test_monitor_reports_unknown_without_inputs():
    monitor = _monitor(free_item())
    monitor.update(None, None, None)
    status = monitor.status()
    assert status['verdict'] == VERDICT_UNKNOWN
    assert status['score'] is None
