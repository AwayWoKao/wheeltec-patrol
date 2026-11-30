"""定位体检：用激光与地图的一致性，独立判断当前位姿是否可信。

为什么需要它
------------
AMCL 是局部贝叶斯滤波器：粒子云只在你给的初始位姿附近搜索，它**不会怀疑自己**。
而 likelihood_field 模型在重复结构（走廊、相似工位）里，错误位姿也能拿到不低的
似然，于是滤波器会"自信地收敛到错误位置"——这正是"设错初始位姿却毫无察觉"的根源。

本模块做一个完全不依赖 AMCL 内部状态的外部校验：

  1. **硬判据**：机器人位姿是否落在障碍物里 —— 一旦命中，必然是错的
  2. **软判据**：把激光束端点按当前位姿投到地图上，统计有多少条真的打在障碍物上

两个判据都不使用 AMCL 的信心值，所以能抓到"AMCL 自信地错了"这种最危险的情况。

设计：栅格与打分都是纯函数，可脱离 ROS 单元测试；只有 LocalizationMonitor
持有缓存与迟滞状态。
"""
import math
import threading
import time

VERDICT_UNKNOWN = 'unknown'
VERDICT_GOOD = 'good'
VERDICT_WEAK = 'weak'
VERDICT_LOST = 'lost'
VERDICT_WRONG = 'wrong'

VERDICT_LABELS = {
    VERDICT_UNKNOWN: '定位未知',
    VERDICT_GOOD: '定位良好',
    VERDICT_WEAK: '定位存疑',
    VERDICT_LOST: '定位丢失',
    VERDICT_WRONG: '定位错误',
}

# 默认阈值
# 主指标是"端点到最近障碍的中位距离"：实测本车最优位姿 ≈0.12~0.17m，
# 明显错的位姿 >0.4m，区分度比命中率好得多（命中率连最优位姿都到不了 0.6）。
# 判"良好"要同时满足两个条件（本车实测标定）：
#   正确位姿      中位 0.050m / 命中率 0.84  -> good
#   位置对朝向错  中位 0.400m / 命中率 0.13  -> lost
#   错误位姿      中位 0.121m / 命中率 0.56  -> 必须判 weak（只靠中位会误报 good）
# 单看中位距离时，"位置略偏但仍对着墙"的位姿也能拿到 0.12 左右，所以必须加上
# 命中率这道闸：真正正确的位姿命中率会到 0.8 以上。
DEFAULT_GOOD_MEDIAN_M = 0.12     # 中位距离 ≤ 此值（且命中率达标）才算良好
# 命中率阈值留余量：正确位姿实测在 0.73~0.84 之间波动，取 0.65 避免误报，
# 同时仍能把"错误位姿"（实测 0.56）挡在"良好"之外。
DEFAULT_GOOD_HIT_RATIO = 0.60    # 命中率 ≥ 此值（且中位达标）才算良好
DEFAULT_WEAK_MEDIAN_M = 0.30     # 中位距离 > 此值判为丢失
DEFAULT_WEAK_HIT_RATIO = 0.30    # 命中率 < 此值判为丢失
DEFAULT_HIT_TOLERANCE_M = 0.15   # 端点离障碍多近算"命中"
DEFAULT_MAX_OFF_MAP_RATIO = 0.40 # 太多端点落在地图外时不敢判"良好"
DEFAULT_POSE_CLEARANCE_M = 0.10  # 位姿离障碍物多近就认定“车在墙里”
DEFAULT_MIN_BEAMS = 40           # 参与打分的有效光束下限
# 说明：激光视场角由雷达型号与安装遮挡决定（不假定 360°）。视场越窄、
# 周围越空旷，能用的光束越少；此时宁可报 unknown（证据不足），也不误报 lost。
DEFAULT_CONFIRM_UPDATES = 3      # 连续多少次同样的结论才对外发布
DEFAULT_STALE_SECONDS = 3.0      # 多久没有新数据就认为体检失效
DEFAULT_BEAM_STEP = 4            # 每隔几条光束取一条（2000 线雷达降采样）
COVERAGE_SECTORS = 36            # 覆盖统计粒度：每 10° 一个扇区


class MapGrid(object):
    """地图栅格的只读视图（由 MapStore 的地图项构造）。

    坐标系遵循 ROS 地图约定：origin 是世界坐标下左下角，y 轴向上，
    而 PGM 像素第 0 行是图像顶部，因此行号需要翻转。
    """

    def __init__(self, item):
        self.map_id = str(item.get('id', ''))
        self.width = int(item['width'])
        self.height = int(item['height'])
        self.resolution = float(item['resolution'])
        self.origin = [float(value) for value in item['origin']]
        self.maximum = int(item['maximum'])
        self.negate = int(item['negate'])
        self.occupied_thresh = float(item['occupied_thresh'])
        self.free_thresh = float(item['free_thresh'])
        self._pixels = item['pixels']
        self._occupied = None
        self._distance = None

    # ---------- 栅格 ----------

    def cell_of(self, x, y):
        """世界坐标 -> (row, col)；出界返回 None。"""
        dx = x - self.origin[0]
        dy = y - self.origin[1]
        yaw = self.origin[2]
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        if not 0.0 <= local_x < self.width * self.resolution:
            return None
        if not 0.0 <= local_y < self.height * self.resolution:
            return None
        col = int(local_x / self.resolution)
        row = self.height - 1 - int(local_y / self.resolution)
        return row, col

    def occupied_mask(self):
        """惰性预计算占用掩码（每格 0/1），避免逐点做浮点比较。"""
        if self._occupied is None:
            mask = bytearray(self.width * self.height)
            maximum = float(self.maximum)
            threshold = self.occupied_thresh
            negate = self.negate
            for index, value in enumerate(self._pixels):
                normalized = value / maximum
                probability = normalized if negate else 1.0 - normalized
                if probability >= threshold:
                    mask[index] = 1
            self._occupied = mask
        return self._occupied

    def is_occupied(self, row, col):
        return bool(self.occupied_mask()[row * self.width + col])

    def distance_transform(self):
        """两遍 chamfer 距离变换：每格到最近障碍格的**米**距离。

        只算一次并缓存（本车地图约 0.12 秒），之后每个端点查表 O(1)。
        """
        if self._distance is not None:
            return self._distance
        width = self.width
        height = self.height
        occupied = self.occupied_mask()
        huge = 1.0e9
        distance = [0.0 if occupied[index] else huge
                    for index in range(width * height)]
        diagonal = 1.41421356
        for row in range(height):
            base = row * width
            for col in range(width):
                index = base + col
                best = distance[index]
                if row > 0:
                    up = index - width
                    value = distance[up] + 1.0
                    if value < best:
                        best = value
                    if col > 0:
                        value = distance[up - 1] + diagonal
                        if value < best:
                            best = value
                    if col < width - 1:
                        value = distance[up + 1] + diagonal
                        if value < best:
                            best = value
                if col > 0:
                    value = distance[index - 1] + 1.0
                    if value < best:
                        best = value
                distance[index] = best
        for row in range(height - 1, -1, -1):
            base = row * width
            for col in range(width - 1, -1, -1):
                index = base + col
                best = distance[index]
                if row < height - 1:
                    down = index + width
                    value = distance[down] + 1.0
                    if value < best:
                        best = value
                    if col > 0:
                        value = distance[down - 1] + diagonal
                        if value < best:
                            best = value
                    if col < width - 1:
                        value = distance[down + 1] + diagonal
                        if value < best:
                            best = value
                if col < width - 1:
                    value = distance[index + 1] + 1.0
                    if value < best:
                        best = value
                distance[index] = best
        scale = self.resolution
        self._distance = [value * scale for value in distance]
        return self._distance

    def occupied_within(self, row, col, radius):
        """(row, col) 周围 radius 格内是否存在障碍物（圆形邻域）。"""
        mask = self.occupied_mask()
        width = self.width
        height = self.height
        radius_squared = radius * radius
        for offset_row in range(-radius, radius + 1):
            check_row = row + offset_row
            if not 0 <= check_row < height:
                continue
            base = check_row * width
            row_squared = offset_row * offset_row
            for offset_col in range(-radius, radius + 1):
                if offset_col * offset_col + row_squared > radius_squared:
                    continue
                check_col = col + offset_col
                if not 0 <= check_col < width:
                    continue
                if mask[base + check_col]:
                    return True
        return False


def scan_endpoints(laser_pose, ranges, angle_min, angle_increment,
                   range_min, range_max, beam_step=1, max_usable_range=None,
                   coverage_sectors=COVERAGE_SECTORS):
    """把激光束端点投到地图坐标系，并统计有效回波的真实覆盖范围（纯函数）。

    laser_pose 是激光坐标系在 map 下的 (x, y, yaw)。
    超出量程、非有限值的读数一律丢弃——这些光束不携带位置信息。

    **为什么必须实测覆盖**：有些驱动（例如本项目的 lslidar X10）会把被裁掉的
    角度段填成 inf，但 angle_min/angle_max 仍然写 ±π。所以不能拿消息声明的
    范围当视场角，只能按"真的有回波"的光束去量。

    返回 (endpoints, stats)，stats 含 total/sampled/valid/skipped/covered_deg/
    sector_flags。
    """
    pose_x, pose_y, pose_yaw = laser_pose
    cap = range_max if max_usable_range is None else min(range_max, max_usable_range)
    sectors = max(1, int(coverage_sectors))
    sector_flags = [0] * sectors
    endpoints = []
    skipped = 0
    sampled = 0
    step = max(1, int(beam_step))
    for index in range(0, len(ranges), step):
        sampled += 1
        distance = ranges[index]
        if distance is None:
            skipped += 1
            continue
        try:
            distance = float(distance)
        except (TypeError, ValueError):
            skipped += 1
            continue
        if not math.isfinite(distance) or distance < range_min or distance >= cap:
            skipped += 1
            continue
        angle = angle_min + index * angle_increment
        slot = int((angle % (2.0 * math.pi)) / (2.0 * math.pi) * sectors) % sectors
        sector_flags[slot] = 1
        endpoints.append((pose_x + distance * math.cos(pose_yaw + angle),
                          pose_y + distance * math.sin(pose_yaw + angle)))
    covered = sum(sector_flags)
    return endpoints, {
        'total': len(ranges),
        'sampled': sampled,
        'valid': len(endpoints),
        'skipped': skipped,
        'covered_deg': covered * (360.0 / sectors),
        'sectors': sectors,
        'sector_flags': sector_flags,
    }


def evaluate_localization(grid, endpoints, pose_clear,
                          hit_tolerance_m=DEFAULT_HIT_TOLERANCE_M,
                          good_median_m=DEFAULT_GOOD_MEDIAN_M,
                          good_hit_ratio=DEFAULT_GOOD_HIT_RATIO,
                          weak_median_m=DEFAULT_WEAK_MEDIAN_M,
                          weak_hit_ratio=DEFAULT_WEAK_HIT_RATIO,
                          max_off_map_ratio=DEFAULT_MAX_OFF_MAP_RATIO,
                          min_beams=DEFAULT_MIN_BEAMS):
    """纯函数：根据光束端点到最近障碍的距离给出体检结论。

    **主指标是端点到最近障碍的中位距离**：位姿正确时，激光端点应该正好落在
    墙/障碍上，距离接近 0；位姿错了，端点就落在空地中间，距离明显变大。

    实测（本车 my_map）：最优位姿中位 ≈0.12~0.17m，AMCL 一个明显错的位姿
    ≈0.47m，随机位姿 0.4~4.0m。相比之下命中率区分度不足 —— 连最优位姿都
    只有 0.5 左右，所以命中率只作为诊断信息上报，不参与判定。

    pose_clear=False 表示硬判据命中（位姿落在障碍物里），直接判为错误。
    端点落在地图外的光束无法判断对错，单独统计并在过多时限制结论。
    """
    total = len(endpoints)
    if total < min_beams:
        return {
            'verdict': VERDICT_UNKNOWN,
            'score': None,
            'hits': 0,
            'considered': total,
            'off_map': 0,
            'reason': '激光点太少，无法评估（%d 条）' % total,
        }
    transform = grid.distance_transform()
    width = grid.width
    distances = []
    off_map = 0
    for x, y in endpoints:
        cell = grid.cell_of(x, y)
        if cell is None:
            off_map += 1
            continue
        distances.append(transform[cell[0] * width + cell[1]])
    in_map = len(distances)
    if in_map < min_beams:
        return {
            'verdict': VERDICT_UNKNOWN,
            'score': None,
            'hits': 0,
            'considered': total,
            'off_map': off_map,
            'reason': '大部分激光打在地图外，无法评估',
        }
    distances.sort()
    median = distances[in_map // 2]
    mean = sum(distances) / in_map
    p90 = distances[min(in_map - 1, int(in_map * 0.9))]
    hits = sum(1 for value in distances if value <= hit_tolerance_m)
    hit_ratio = hits / in_map
    off_ratio = off_map / total
    if not pose_clear:
        verdict = VERDICT_WRONG
        reason = '当前位姿落在障碍物里，一定是错的'
    elif median > weak_median_m or hit_ratio < weak_hit_ratio:
        verdict = VERDICT_LOST
        reason = ('激光与地图对不上（中位 %.2fm，命中率 %.0f%%），定位很可能已经错了'
                  % (median, hit_ratio * 100))
    elif median <= good_median_m and hit_ratio >= good_hit_ratio:
        if off_ratio > max_off_map_ratio:
            verdict = VERDICT_WEAK
            reason = '大部分激光打在地图外（%.0f%%），暂时无法确认' % (off_ratio * 100)
        else:
            verdict = VERDICT_GOOD
            reason = ('激光端点紧贴地图障碍物（中位 %.2fm，命中率 %.0f%%），'
                      '与地图一致' % (median, hit_ratio * 100))
    else:
        verdict = VERDICT_WEAK
        reason = ('激光与地图只是部分吻合（中位 %.2fm，命中率 %.0f%%），定位存疑'
                  % (median, hit_ratio * 100))
    return {
        'verdict': verdict,
        'score': hit_ratio,          # 保留旧字段：诊断用命中率
        'hit_ratio': hit_ratio,
        'median_distance_m': median,
        'mean_distance_m': mean,
        'p90_distance_m': p90,
        'hits': hits,
        'considered': total,
        'in_map': in_map,
        'off_map': off_map,
        'reason': reason,
    }


class LocalizationMonitor(object):
    """带地图缓存与迟滞的定位体检器。

    - update() 由 ROS 线程按固定频率调用
    - status() 由 HTTP 线程调用
    两者用锁隔开，因此内部状态始终自洽。
    """

    def __init__(self, map_store, active_map_id, robot_radius_m=0.22,
                 hit_tolerance_m=DEFAULT_HIT_TOLERANCE_M,
                 good_median_m=DEFAULT_GOOD_MEDIAN_M,
                 good_hit_ratio=DEFAULT_GOOD_HIT_RATIO,
                 weak_median_m=DEFAULT_WEAK_MEDIAN_M,
                 weak_hit_ratio=DEFAULT_WEAK_HIT_RATIO,
                 max_off_map_ratio=DEFAULT_MAX_OFF_MAP_RATIO,
                 pose_clearance_m=DEFAULT_POSE_CLEARANCE_M,
                 min_beams=DEFAULT_MIN_BEAMS,
                 confirm_updates=DEFAULT_CONFIRM_UPDATES,
                 stale_seconds=DEFAULT_STALE_SECONDS,
                 beam_step=DEFAULT_BEAM_STEP,
                 max_usable_range=None,
                 clock=None, logger=None):
        self._map_store = map_store
        self._active_map_id = active_map_id
        self._robot_radius_m = float(robot_radius_m)
        self._hit_tolerance_m = float(hit_tolerance_m)
        self._good_median_m = float(good_median_m)
        self._good_hit_ratio = float(good_hit_ratio)
        self._weak_median_m = float(weak_median_m)
        self._weak_hit_ratio = float(weak_hit_ratio)
        self._max_off_map_ratio = float(max_off_map_ratio)
        self._pose_clearance_m = float(pose_clearance_m)
        self._min_beams = int(min_beams)
        self._confirm = max(1, int(confirm_updates))
        self._stale_seconds = float(stale_seconds)
        self._beam_step = max(1, int(beam_step))
        self._max_usable_range = max_usable_range
        self._clock = clock or time.monotonic
        self._logger = logger
        self._lock = threading.RLock()
        self._grid = None
        self._grid_map_id = None
        self._run_verdict = VERDICT_UNKNOWN
        self._run_count = 0
        self._verdict = VERDICT_UNKNOWN
        self._last = None
        self._last_update_at = None
        self._updates = 0

    # ---------- 内部 ----------

    def _log(self, message):
        if self._logger is not None:
            try:
                self._logger.info(message)
            except Exception:
                pass

    def _grid_for(self, map_id):
        """按需构造并缓存地图栅格视图。"""
        if self._grid is not None and self._grid_map_id == map_id:
            return self._grid
        try:
            item = self._map_store.grid_item(map_id)
        except Exception as error:
            self._log('localization check: 读取地图失败: ' + str(error))
            return None
        self._grid = MapGrid(item)
        self._grid_map_id = map_id
        self._log('localization check: 已载入地图 %s (%dx%d, %.3fm/格)'
                  % (map_id, self._grid.width, self._grid.height,
                     self._grid.resolution))
        return self._grid

    def set_active_map(self, map_id):
        """活动地图切换：丢掉缓存的栅格与旧结论，下次 update 重新载入。"""
        with self._lock:
            if self._active_map_id == map_id:
                return
            self._active_map_id = str(map_id)
            self._grid = None
            self._grid_map_id = None
            self._last = None
            self._verdict = VERDICT_UNKNOWN
            self._run_verdict = VERDICT_UNKNOWN
            self._run_count = 0

    def _pose_clear(self, grid, x, y):
        """硬判据：位姿是否落在障碍物里。"""
        cell = grid.cell_of(x, y)
        if cell is None:
            return False, '位姿落在地图范围外'
        radius = max(1, int(math.ceil(self._pose_clearance_m / grid.resolution)))
        if grid.occupied_within(cell[0], cell[1], radius):
            return False, '位姿周围存在障碍物'
        return True, ''

    # ---------- 对外 ----------

    def update(self, pose, scan, laser_pose):
        """做一次体检。

        pose       : 机器人在 map 下的 (x, y, yaw)，None 表示暂时拿不到
        scan       : LaserScan 消息（鸭子类型：ranges/angle_min/...），可为 None
        laser_pose : 激光坐标系在 map 下的 (x, y, yaw)，None 表示 TF 不可用
        """
        now = self._clock()
        result = {
            'verdict': VERDICT_UNKNOWN,
            'score': None,
            'reason': '等待激光或位姿数据',
        }
        if pose is not None and scan is not None and laser_pose is not None:
            grid = self._grid_for(self._active_map_id)
            if grid is not None:
                endpoints, geometry = scan_endpoints(
                    laser_pose,
                    scan.ranges,
                    float(scan.angle_min),
                    float(scan.angle_increment),
                    float(scan.range_min),
                    float(scan.range_max),
                    beam_step=self._beam_step,
                    max_usable_range=self._max_usable_range,
                )
                geometry['declared_fov_deg'] = math.degrees(
                    float(scan.angle_max) - float(scan.angle_min))
                geometry['range_max'] = float(scan.range_max)
                geometry['beam_step'] = self._beam_step
                pose_clear, pose_reason = self._pose_clear(grid, pose[0], pose[1])
                result = evaluate_localization(
                    grid, endpoints, pose_clear,
                    hit_tolerance_m=self._hit_tolerance_m,
                    good_median_m=self._good_median_m,
                    good_hit_ratio=self._good_hit_ratio,
                    weak_median_m=self._weak_median_m,
                    weak_hit_ratio=self._weak_hit_ratio,
                    max_off_map_ratio=self._max_off_map_ratio,
                    min_beams=self._min_beams,
                )
                result['skipped'] = geometry['skipped']
                result['pose_clear'] = pose_clear
                # 把激光几何原样报出来：真实视场角由雷达型号、安装遮挡与
                # 驱动角度裁剪共同决定，不靠假设，让现场直接看到实测值
                result['scan'] = geometry
                if not pose_clear:
                    result['reason'] = pose_reason
        with self._lock:
            self._updates += 1
            self._last_update_at = now
            self._last = result
            self._apply_hysteresis(result['verdict'])
        return result

    def _apply_hysteresis(self, verdict):
        """连续 confirm 次同样的结论才对外发布；硬判据立即生效。"""
        if verdict == self._run_verdict:
            self._run_count += 1
        else:
            self._run_verdict = verdict
            self._run_count = 1
        if verdict == VERDICT_WRONG or self._run_count >= self._confirm:
            if verdict != self._verdict:
                self._log('localization check: %s -> %s' % (self._verdict, verdict))
            self._verdict = verdict

    def status(self):
        with self._lock:
            now = self._clock()
            age = None if self._last_update_at is None else now - self._last_update_at
            last = dict(self._last) if self._last else {}
            stale = age is None or age > self._stale_seconds
            verdict = self._verdict
            detail = last.get('reason') or '等待激光或位姿数据'
            if stale:
                verdict = VERDICT_UNKNOWN
                detail = '激光或位姿数据中断，无法评估定位'
            return {
                'verdict': verdict,
                'label': VERDICT_LABELS.get(verdict, verdict),
                'detail': detail,
                # 稳定判定（迟滞后的）与最近一次采样的判定分开暴露：
                # 只拿 verdict 去判断会漏掉「稳定 good、最新一次已经 lost」的情况。
                'sample_verdict': last.get('verdict'),
                'last_verdict': self._verdict,
                'score': last.get('score'),
                'hit_ratio': last.get('hit_ratio'),
                'median_distance_m': last.get('median_distance_m'),
                'mean_distance_m': last.get('mean_distance_m'),
                'p90_distance_m': last.get('p90_distance_m'),
                'hits': last.get('hits'),
                'considered': last.get('considered'),
                'in_map': last.get('in_map'),
                'off_map': last.get('off_map'),
                'pose_clear': last.get('pose_clear'),
                'scan': last.get('scan'),
                'skipped': last.get('skipped'),
                'age_seconds': age,
                'updates': self._updates,
                'map_id': self._active_map_id,
                'thresholds': {
                    'good_median_m': self._good_median_m,
                    'good_hit_ratio': self._good_hit_ratio,
                    'weak_median_m': self._weak_median_m,
                    'weak_hit_ratio': self._weak_hit_ratio,
                    'hit_tolerance_m': self._hit_tolerance_m,
                    'max_off_map_ratio': self._max_off_map_ratio,
                    'beam_step': self._beam_step,
                    'min_beams': self._min_beams,
                },
            }
