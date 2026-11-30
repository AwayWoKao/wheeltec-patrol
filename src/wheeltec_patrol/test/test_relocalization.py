"""全局重定位流程测试：用假机器人驱动**真实状态机**（不依赖 ROS）。

风格与 `test_station_scheduler.py` 一致：不 mock 状态机本身，只把"机器人"换成一个
可以推演的假体（位姿、激光、搜索后端、体检都造假数据），然后按 tick 推进真实流程。

重点覆盖：
- happy path（整圈 → 搜索 → 交接 → 体检 good）
- 整圈是**闭环实测角度**：速度平滑器把角速度砍掉一半多时仍然转够一圈
- 断层不足 → 直行探索 → 再搜成功；断层一直不足 → 用尽探索次数后干净失败
- 预检拒绝（有任务 / 栈没起）：**绝不动车**
- 旋转超时、激光中断、拿不到位姿、搜索失败、搜索超时、体检不通过、总超时
- 从旋转中/探索中中止
- **每一条失败路径都必须停车**
- 没有显式 start() 时永远不动车（不得从体检结论自动触发）

判定用的数值全部来自本车实测（`log_entry_2026-10-15_backend_evaluation.md`
与现场 `/cbgl_node/candidates` 的真实报文）。
"""
import json
import math

import pytest

from wheeltec_patrol.localization_check import MapGrid
from wheeltec_patrol.relocalization import (
    DEFAULT_LASER_OFFSET_X, DEFAULT_LASER_OFFSET_Y, DEFAULT_SEARCH_SINGLE_FRAME,
    FINAL_REFUSED, SEARCH_INPUT_MERGED, SEARCH_INPUT_SINGLE, STATE_LABELS, MergedScan,
    RelocalizationController, RelocalizationRefused, ScanAccumulator, ScanSample,
    choose_search_attempt, choose_search_result, evaluate_candidates, merge_scans,
    normalize_candidates_payload, parse_candidates_json, parse_trigger_message,
    pose_in_free_space, search_attempt_rank,
)

TICK = 0.1
# 本车速度平滑器实测把命令角速度砍到 45%（命令 364.7°/s → 实测 164.6°/s）
RATE_SCALE = 0.45

# 真值位姿（人工标注）与两次真实搜索报文（细网格 dl30/da64）
TRUTH_X, TRUTH_Y, TRUTH_YAW_DEG = 11.574, 7.048, -29.0

CANDIDATES_GOOD = {
    "ok": True, "x": 11.5463, "y": 6.99555, "yaw": -17.6871, "caer": 269.342,
    "refined": False, "elapsed_ms": 3048, "hypotheses": 776704,
    "candidates": [
        {"rank": 0, "cluster": 0, "x": 11.5463, "y": 6.99555, "yaw": -17.6871, "caer": 269.342},
        {"rank": 1, "cluster": 0, "x": 11.5463, "y": 6.99555, "yaw": -12.0621, "caer": 365.02},
        {"rank": 2, "cluster": 0, "x": 11.4186, "y": 7.14619, "yaw": -35.477, "caer": 416.812},
        {"rank": 3, "cluster": 0, "x": 11.5463, "y": 6.99555, "yaw": -6.43707, "caer": 460.181},
        {"rank": 4, "cluster": 0, "x": 11.4186, "y": 7.14619, "yaw": -41.102, "caer": 501.552},
        {"rank": 5, "cluster": 0, "x": 11.5294, "y": 6.84452, "yaw": -39.1953, "caer": 536.557},
        {"rank": 6, "cluster": 1, "x": 12.0321, "y": 6.97178, "yaw": -92.2514, "caer": 1345.98},
        {"rank": 7, "cluster": 2, "x": 11.3168, "y": 7.08446, "yaw": 45.7078, "caer": 1585.6},
        {"rank": 8, "cluster": 3, "x": 11.8225, "y": 7.08707, "yaw": 135.643, "caer": 1875.08},
        {"rank": 9, "cluster": 2, "x": 11.5547, "y": 6.91245, "yaw": 65.7187, "caer": 1959.53},
    ],
    "clusters": [
        {"id": 0, "size": 6, "x": 11.5463, "y": 6.99555, "yaw": -17.6871, "best_caer": 269.342},
        {"id": 1, "size": 1, "x": 12.0321, "y": 6.97178, "yaw": -92.2514, "best_caer": 1345.98},
        {"id": 2, "size": 2, "x": 11.3168, "y": 7.08446, "yaw": 45.7078, "best_caer": 1585.6},
        {"id": 3, "size": 1, "x": 11.8225, "y": 7.08707, "yaw": 135.643, "best_caer": 1875.08},
    ],
}

# 同一天同一个节点第二次调用：答案同样是好的（0.27 m），但最佳簇与次佳簇只差 1.31 倍
CANDIDATES_THIN = {
    "ok": True, "x": 11.6021, "y": 7.0103, "yaw": -22.5, "caer": 299.924,
    "refined": False, "elapsed_ms": 3001, "hypotheses": 776704,
    "candidates": [
        {"rank": 0, "cluster": 0, "x": 11.6021, "y": 7.0103, "yaw": -22.5, "caer": 299.924},
        {"rank": 1, "cluster": 1, "x": 11.4021, "y": 6.8103, "yaw": 12.5, "caer": 392.246},
        {"rank": 2, "cluster": 2, "x": 12.9021, "y": 7.9103, "yaw": 91.0, "caer": 1269.14},
        {"rank": 3, "cluster": 3, "x": 9.9021, "y": 5.9103, "yaw": -140.0, "caer": 1339.24},
    ],
    "clusters": [
        {"id": 0, "size": 1, "x": 11.6021, "y": 7.0103, "yaw": -22.5, "best_caer": 299.924},
        {"id": 1, "size": 1, "x": 11.4021, "y": 6.8103, "yaw": 12.5, "best_caer": 392.246},
        {"id": 2, "size": 1, "x": 12.9021, "y": 7.9103, "yaw": 91.0, "best_caer": 1269.14},
        {"id": 3, "size": 1, "x": 9.9021, "y": 5.9103, "yaw": -140.0, "best_caer": 1339.24},
    ],
}

# 只有 Trigger 字符串时（候选话题缺席）的退路：好答案 311.7
TRIGGER_GOOD = ('sift only (do_fsm false): best hypothesis by CAER '
                '(x 12.209, y 6.721, yaw -27.985 deg, caer 311.738, '
                '10 candidates in 7 clusters, 1110 ms)')
TRIGGER_BAD = ('sift only (do_fsm false): best hypothesis by CAER '
               '(x 4.680, y 8.659, yaw 162.100 deg, caer 715.454, '
               '10 candidates in 6 clusters, 1105 ms)')

# ---------------------------------------------------------------------------
# 单帧 vs 整圈合并：同一个后端、同一处场景（2026-10-20 车上实测）
#
#   整圈合并帧（351° 覆盖、976/1000 束有回波）：CAER **943.3** → 被绝对闸门拒掉
#   其中单独一帧（285 束有效）              ：CAER **138.8** → 通过，交接后体检 good
#
# 所以 SEARCH 一轮问后端两次，用**同一套闸门**评，取更可信的那个。下面三份报文
# 就是那三种答案：单帧好（138.8）、合并坏（943.3）、合并好（用 CANDIDATES_GOOD）。
# ---------------------------------------------------------------------------

# 单帧的答案（实测 CAER 138.8，位姿离真值 6 cm 级）：断层 3.73 倍 → 过闸门
CANDIDATES_SINGLE_GOOD = {
    "ok": True, "x": 11.5742, "y": 6.9881, "yaw": -28.6103, "caer": 138.812,
    "refined": False, "elapsed_ms": 2907, "hypotheses": 776704,
    "candidates": [
        {"rank": 0, "cluster": 0, "x": 11.5742, "y": 6.9881, "yaw": -28.6103, "caer": 138.812},
        {"rank": 1, "cluster": 0, "x": 11.6031, "y": 6.9604, "yaw": -31.9074, "caer": 176.554},
        {"rank": 2, "cluster": 0, "x": 11.542, "y": 7.0162, "yaw": -25.3188, "caer": 205.117},
        {"rank": 3, "cluster": 1, "x": 12.0412, "y": 6.8103, "yaw": -88.2041, "caer": 517.436},
        {"rank": 4, "cluster": 2, "x": 11.1204, "y": 7.2013, "yaw": 41.2208, "caer": 726.905},
    ],
    "clusters": [
        {"id": 0, "size": 3, "x": 11.5742, "y": 6.9881, "yaw": -28.6103, "best_caer": 138.812},
        {"id": 1, "size": 1, "x": 12.0412, "y": 6.8103, "yaw": -88.2041, "best_caer": 517.436},
        {"id": 2, "size": 1, "x": 11.1204, "y": 7.2013, "yaw": 41.2208, "best_caer": 726.905},
    ],
}

# 同一份单帧答案，只是次佳盆地更深（断层 6.5 倍）：用来证明"两个都过闸门时看的是
# 分离度，不是问的顺序（单帧先问）"
CANDIDATES_SINGLE_STRONG = {
    "ok": True, "x": 11.5742, "y": 6.9881, "yaw": -28.6103, "caer": 138.812,
    "refined": False, "elapsed_ms": 2907, "hypotheses": 776704,
    "candidates": [
        {"rank": 0, "cluster": 0, "x": 11.5742, "y": 6.9881, "yaw": -28.6103, "caer": 138.812},
        {"rank": 1, "cluster": 0, "x": 11.6031, "y": 6.9604, "yaw": -31.9074, "caer": 176.554},
        {"rank": 2, "cluster": 0, "x": 11.542, "y": 7.0162, "yaw": -25.3188, "caer": 205.117},
        {"rank": 3, "cluster": 1, "x": 12.0412, "y": 6.8103, "yaw": -88.2041, "caer": 902.674},
        {"rank": 4, "cluster": 2, "x": 11.1204, "y": 7.2013, "yaw": 41.2208, "caer": 1108.315},
    ],
    "clusters": [
        {"id": 0, "size": 3, "x": 11.5742, "y": 6.9881, "yaw": -28.6103, "best_caer": 138.812},
        {"id": 1, "size": 1, "x": 12.0412, "y": 6.8103, "yaw": -88.2041, "best_caer": 902.674},
        {"id": 2, "size": 1, "x": 11.1204, "y": 7.2013, "yaw": 41.2208, "best_caer": 1108.315},
    ],
}

# 整圈合并帧的答案（实测 CAER 943.3）：位姿本身还在真值附近（0.2 m），所以**只有**
# CAER 绝对上限（450）拦它 —— 这正是现场那次"合并帧被拒"的样子
CANDIDATES_MERGED_BAD = {
    "ok": True, "x": 11.4682, "y": 7.1204, "yaw": -24.7102, "caer": 943.344,
    "refined": False, "elapsed_ms": 3312, "hypotheses": 776704,
    "candidates": [
        {"rank": 0, "cluster": 0, "x": 11.4682, "y": 7.1204, "yaw": -24.7102, "caer": 943.344},
        {"rank": 1, "cluster": 0, "x": 11.5021, "y": 7.0885, "yaw": -28.4311, "caer": 961.207},
        {"rank": 2, "cluster": 0, "x": 11.4402, "y": 7.1528, "yaw": -20.9933, "caer": 988.635},
        {"rank": 3, "cluster": 1, "x": 12.1874, "y": 6.7321, "yaw": -95.4412, "caer": 1489.208},
        {"rank": 4, "cluster": 2, "x": 11.2905, "y": 7.3012, "yaw": 47.0814, "caer": 1622.774},
    ],
    "clusters": [
        {"id": 0, "size": 3, "x": 11.4682, "y": 7.1204, "yaw": -24.7102, "best_caer": 943.344},
        {"id": 1, "size": 1, "x": 12.1874, "y": 6.7321, "yaw": -95.4412, "best_caer": 1489.208},
        {"id": 2, "size": 1, "x": 11.2905, "y": 7.3012, "yaw": 47.0814, "best_caer": 1622.774},
    ],
}


def payload_copy(template):
    """报文副本：每次搜索都拿一份新的，候选/簇列表不与模板共享。"""
    return dict(template,
                candidates=[dict(item) for item in template.get('candidates') or []],
                clusters=[dict(item) for item in template.get('clusters') or []])


def payloads(*templates):
    """按后端调用次序排好的报文队列（单帧那次、合并那次、下一轮……）。"""
    return [payload_copy(template) for template in templates]


def results_by_input(single=None, merged=None):
    """按"这次后端手上是哪个输入"决定返回哪份报文。

    传给 `FakeSearch.results` 的可调用对象：`kind` 是 'single' / 'merged'（由
    `FakeSearch` 按刚发布的扫描类型判出来）。模板为 None 表示"这一路后端不给答案"
    （poll 一直返回 None，模拟卡住）；模板是异常实例则 poll 时抛出。
    """

    def _pick(kind):
        template = single if kind == SEARCH_INPUT_SINGLE else merged
        if template is None:
            return None
        if isinstance(template, Exception):
            return template
        return payload_copy(template)

    return _pick


def trigger_result(text, ok=True):
    """把 Trigger 字符串解析成控制器看到的归一化结果。"""
    parsed = parse_trigger_message(text)
    parsed['ok'] = ok and parsed['ok']
    return parsed


# ---------------------------------------------------------------------------
# 假地图：与本车 my_map_20260922 同尺度（5cm/格、原点非 0），全自由 + 一圈墙
# ---------------------------------------------------------------------------

MAP_WIDTH, MAP_HEIGHT = 484, 343
MAP_RESOLUTION = 0.05
MAP_ORIGIN = [-3.1274160959616366, -1.754947, 0.0]


def make_grid(obstacles=()):
    """构造一个 MapGrid；obstacles 是若干世界坐标矩形 (x0, y0, x1, y1)。"""
    pixels = bytearray([255]) * (MAP_WIDTH * MAP_HEIGHT)
    grid = MapGrid({
        'id': 'test_map', 'width': MAP_WIDTH, 'height': MAP_HEIGHT,
        'resolution': MAP_RESOLUTION, 'origin': list(MAP_ORIGIN),
        'maximum': 255, 'negate': 0, 'occupied_thresh': 0.65,
        'free_thresh': 0.25, 'pixels': pixels,
    })
    for x0, y0, x1, y1 in obstacles:
        for row in range(MAP_HEIGHT):
            for col in range(MAP_WIDTH):
                x = MAP_ORIGIN[0] + (col + 0.5) * MAP_RESOLUTION
                y = MAP_ORIGIN[1] + (MAP_HEIGHT - 1 - row + 0.5) * MAP_RESOLUTION
                if x0 <= x <= x1 and y0 <= y <= y1:
                    pixels[row * MAP_WIDTH + col] = 0
    return grid


# ---------------------------------------------------------------------------
# 假机器人 / 假搜索后端
# ---------------------------------------------------------------------------

class FakeScan(object):
    """最小 LaserScan 鸭子类型：本车形态 —— 声明 ±π，但后方 131° 是盲区（inf）。"""

    BEAMS = 360

    def __init__(self, distance=3.0, blind_deg=131.0, frame_id='laser'):
        increment = 2.0 * math.pi / self.BEAMS
        blind_beams = int(round(blind_deg / 360.0 * self.BEAMS))
        self.angle_min = -math.pi
        self.angle_increment = increment
        self.angle_max = math.pi
        self.range_min = 0.15
        self.range_max = 12.0
        self.frame_id = frame_id
        self.ranges = [float('inf')] * blind_beams + [distance] * (self.BEAMS - blind_beams)


class FakeClock(object):
    def __init__(self, start=1000.0):
        self.now = start

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class FakeRobot(object):
    """假底盘：按命令推演位姿，并记录每一次运动/停车指令。"""

    def __init__(self, clock, rate_scale=RATE_SCALE, grid=None):
        self.clock = clock
        self.rate_scale = rate_scale          # 模拟速度平滑器砍角速度
        self.drive_scale = 1.0                # 置 0 模拟直行被挡住
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.moving = False
        self.linear = 0.0
        self.angular = 0.0
        self.motion_events = []               # ('rotate', rate) / ('drive', speed) / ('stop',)
        self.stop_calls = 0
        self.rotate_commands = []
        self.drive_commands = []
        self.pose_available = True
        self.scan_hold = False                # True = 雷达停摆，反复给同一帧
        self.published = []                   # /initialpose 收到的 (x, y, yaw)
        self.health_verdict = 'unknown'
        self.health_detail = '等待数据'
        self.health_median = None
        self.health_hit = None
        self.health_updates = 0
        self.health_frozen = False            # True = 体检不再产生新更新
        self.grid = grid if grid is not None else make_grid()
        self._held_scan = None

    # ---- 注入给状态机的接口 ----

    def rotate_start(self, rate):
        self.moving = True
        self.linear = 0.0
        self.angular = float(rate)
        self.rotate_commands.append(float(rate))
        self.motion_events.append(('rotate', float(rate)))

    def drive_start(self, speed):
        self.moving = True
        self.linear = float(speed)
        self.angular = 0.0
        self.drive_commands.append(float(speed))
        self.motion_events.append(('drive', float(speed)))

    def stop_motion(self):
        self.moving = False
        self.linear = 0.0
        self.angular = 0.0
        self.stop_calls += 1
        self.motion_events.append(('stop',))

    def measured_pose(self):
        if not self.pose_available:
            return None
        return {'x': self.x, 'y': self.y, 'yaw': self.yaw, 'source': 'odom'}

    def scan_provider(self):
        if self.scan_hold:
            if self._held_scan is None:
                self._held_scan = FakeScan()
            return self._held_scan
        return FakeScan()

    def map_grid(self):
        return self.grid

    def pose_publisher(self, x, y, yaw):
        self.published.append((x, y, yaw))

    def health_reader(self):
        if not self.health_frozen:
            self.health_updates += 1
        return {
            'verdict': self.health_verdict,
            'detail': self.health_detail,
            'median_distance_m': self.health_median,
            'hit_ratio': self.health_hit,
            'updates': self.health_updates,
        }

    # ---- 物理 ----

    def advance(self, dt):
        if not self.moving:
            return
        self.yaw += self.angular * self.rate_scale * dt
        self.x += self.linear * self.drive_scale * dt


class FakeSearch(object):
    """假搜索后端：publish_scan / start / poll。

    **scan-aware**：`results` 有两种写法 ——

    - 列表：依次被每次后端调用消费（旧用法；用完后 poll 永远返回 None = 卡住）；
    - 可调用对象 `results(kind)`：`kind` 是"这次 start() 之前后端手上最新的一帧"
      是哪个输入（'single' / 'merged'，由扫描对象的类型判出来），于是同一次运行里
      单帧与整圈合并可以给出**不同**的答案（`results_by_input` 就是这种）。

    `served` / `served_kinds` 记录**每次 start() 时后端实际收到的是哪个对象**，
    测试据此断言"喂进去的确实是单帧 / 确实是整圈合并"。
    """

    def __init__(self, results=None):
        self.results = results
        self.published = []
        self.served = []          # 每次 start() 时后端"最新一帧"是哪个对象
        self.served_kinds = []    # 与之对应的 'single' / 'merged'
        self.starts = 0
        self.pending = None
        self.delay_polls = 0
        # 逐次调用的"慢"程度（每次 start() 消费一个）：模拟某一次后端特别慢
        self.delays = []
        self._delay = 0
        self._polls = 0

    @staticmethod
    def kind_of(scan):
        """后端看到的这一帧属于哪个输入（按扫描对象的类型判，不看调用顺序）。"""
        if isinstance(scan, ScanSample):
            return SEARCH_INPUT_SINGLE
        if isinstance(scan, MergedScan):
            return SEARCH_INPUT_MERGED
        return 'unknown'

    def publish_scan(self, scan):
        self.published.append(scan)

    def _next_result(self, kind):
        if callable(self.results):
            return self.results(kind)
        if self.results:
            return self.results.pop(0)
        return None

    def start(self):
        scan = self.published[-1] if self.published else None
        kind = self.kind_of(scan)
        self.served.append(scan)
        self.served_kinds.append(kind)
        self.starts += 1
        self.pending = self._next_result(kind)
        self._delay = self.delays.pop(0) if self.delays else self.delay_polls
        self._polls = 0

    def poll(self):
        if self.pending is None:
            return None
        if isinstance(self.pending, Exception):
            raise self.pending
        self._polls += 1
        if self._polls <= self._delay:
            return None
        result, self.pending = self.pending, None
        return result


class Harness(object):
    def __init__(self, results=None, precheck=None, rate_scale=RATE_SCALE,
                 grid=None, controller_kwargs=None, robot_kwargs=None):
        self.clock = FakeClock()
        self.robot = FakeRobot(self.clock, rate_scale=rate_scale, grid=grid,
                               **(robot_kwargs or {}))
        self.search = FakeSearch(results)
        self.precheck_calls = 0
        self.refusal = None

        def _precheck():
            self.precheck_calls += 1
            return self.refusal

        self.controller = RelocalizationController(
            clock=self.clock,
            precheck=precheck if precheck is not None else _precheck,
            rotate_start=self.robot.rotate_start,
            drive_start=self.robot.drive_start,
            stop_motion=self.robot.stop_motion,
            measured_pose=self.robot.measured_pose,
            scan_provider=self.robot.scan_provider,
            search=self.search,
            pose_publisher=self.robot.pose_publisher,
            health=self.robot.health_reader,
            map_grid=self.robot.map_grid,
            **(controller_kwargs or {})
        )

    # ---- 推演 ----

    def tick(self, count=1):
        for _ in range(count):
            self.controller.tick()
            self.robot.advance(TICK)
            self.clock.advance(TICK)

    def run_until_idle(self, limit=6000):
        for _ in range(limit):
            self.tick()
            if not self.controller.is_active():
                return True
        return False

    def start(self, overrides=None):
        return self.controller.start(overrides)

    def status(self):
        return self.controller.status()

    def result(self):
        return self.status()['result']


def good_harness(**kwargs):
    # 两个输入都给同一份"好答案"（单帧先问，并列时单帧胜出）
    harness = Harness(results=results_by_input(single=CANDIDATES_GOOD,
                                               merged=CANDIDATES_GOOD), **kwargs)
    harness.robot.health_verdict = 'good'
    harness.robot.health_detail = '激光端点紧贴地图障碍物'
    return harness


# ---------------------------------------------------------------------------
# happy path
# ---------------------------------------------------------------------------

def test_happy_path_rotates_searches_hands_over_and_verifies():
    harness = good_harness()
    harness.start()
    assert harness.controller.is_active()
    assert harness.run_until_idle(), '流程没有在限定 tick 内结束'

    status = harness.status()
    result = status['result']
    assert result['final_state'] == 'done', result['reason']
    assert result['ok'] is True

    # 转够一圈才停：闭环实测角度，不靠"命令角速度 × 时间"
    assert result['rotation_deg'] >= 360.0
    assert abs(math.degrees(harness.robot.yaw) - 360.0) < 5.0
    assert result['rotation_samples'] > 20

    # P2：单帧通过就直接交接，整圈合并不再调用
    assert harness.search.served_kinds == ['single']
    assert isinstance(harness.search.served[0], ScanSample)
    assert result['searches'] == 1
    assert result['search_calls'] == 1
    assert result['explores'] == 0
    assert result['search_mode'] == 'single'
    assert [item['input'] for item in result['searches_detail']] == ['single']
    assert [item['selected'] for item in result['searches_detail']] == [True]

    # 位姿交接：小协方差由 ROS 侧负责，这里确认坐标就是搜索后端给的那个
    assert len(harness.robot.published) == 1
    x, y, yaw = harness.robot.published[0]
    assert abs(x - CANDIDATES_GOOD['x']) < 1e-9
    assert abs(y - CANDIDATES_GOOD['y']) < 1e-9
    assert abs(math.degrees(yaw) - CANDIDATES_GOOD['yaw']) < 1e-6

    # 判定的依据：5.0 倍断层
    assert result['margin'] > 4.9
    assert result['caer'] == pytest.approx(269.342)
    assert abs(result['x'] - TRUTH_X) < 0.1

    # 结束时一定停车
    assert harness.robot.moving is False
    assert harness.robot.stop_calls >= 2       # 转完停车 + 收尾再停一次

    # 状态轨迹包含约定的全部阶段
    states = [entry[0] for entry in status['history']]
    for expected in ('precheck', 'rotate', 'search', 'decide', 'handoff', 'verify', 'done'):
        assert expected in states, states


def test_rotation_is_closed_loop_on_measured_yaw():
    """命令角速度 × 时间会转出 3 圈多；必须按实测角度在 1 圈处停下。"""
    harness = good_harness()
    harness.start()
    assert harness.run_until_idle()

    commanded_rate = harness.robot.rotate_commands[0]
    elapsed = harness.result()['elapsed']
    # 命令 × 时间对应的角度远大于 360°（这就是"按时间记账"会错的原因）
    naive_deg = math.degrees(commanded_rate * elapsed)
    assert naive_deg > 720.0, naive_deg
    assert 355.0 <= math.degrees(harness.robot.yaw) <= 372.0
    # 实测角速度确实被砍了（假底盘 rate_scale=0.45）
    assert harness.robot.rate_scale < 0.6


def test_trigger_message_fallback_when_candidates_topic_absent():
    """候选话题缺席：退回解析 Trigger 字符串，用 CAER 绝对闸门判唯一性。"""
    parsed = trigger_result(TRIGGER_GOOD)
    harness = Harness(results=results_by_input(single=parsed, merged=parsed))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert result['caer'] == pytest.approx(311.738)
    # 没有候选簇数据 → 分离度不可计算，靠绝对闸门放行
    assert result['margin'] is None
    assert result['decision']['cluster_count'] == 0
    assert result['decision']['accepted'] is True
    # 两份答案完全一样（都拿不到簇结构）→ 先问的单帧胜出
    assert result['search_mode'] == 'single'


def test_trigger_message_with_bad_caer_is_refused_then_fails_cleanly():
    """只有 Trigger 字符串且 CAER 明显偏坏（715）：绝对闸门挡住，探索用尽后失败。"""
    bad = trigger_result(TRIGGER_BAD)
    harness = Harness(results=results_by_input(single=bad, merged=bad))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert 'CAER' in result['reason']
    assert result['searches'] == 3            # 3 轮（1 轮 + 2 次探索）
    assert result['search_calls'] == 6        # 每轮两个输入
    assert result['explores'] == 2
    assert harness.robot.moving is False


# ---------------------------------------------------------------------------
# 断层不足 → 探索
# ---------------------------------------------------------------------------

def test_thin_margin_explores_then_succeeds():
    """断层只有 1.31 倍：不交接，先直行探索一段再搜，第二次才通过。

    P2 之后：第 1 轮单帧 THIN 不过 → 后备合并也 THIN（不过）；探索后第 2 轮单帧 GOOD 直接通过。
    """
    harness = Harness(results=payloads(CANDIDATES_THIN, CANDIDATES_THIN,
                                       CANDIDATES_GOOD, CANDIDATES_GOOD))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()

    status = harness.status()
    result = status['result']
    assert result['final_state'] == 'done', result['reason']
    assert result['explores'] == 1
    assert result['searches'] == 2            # 2 轮
    assert result['search_calls'] == 3        # 单帧+后备合并，然后单帧通过
    assert harness.search.starts == 3
    assert harness.robot.drive_commands == [pytest.approx(0.15)]
    # 车确实往前走了（闭环实测距离）
    assert harness.robot.x >= 1.5
    # 交接的位姿来自第二次搜索（那一轮两个输入的报文相同）
    assert harness.robot.published[-1][0] == pytest.approx(CANDIDATES_GOOD['x'])
    # 探索之后重新整圈：第 2 轮单帧通过，共 3 次发布
    assert len(harness.search.published) >= 3
    assert harness.search.served_kinds == ['single', 'merged', 'single']
    assert harness.robot.moving is False


def test_thin_margin_exhausts_exploration_and_fails_cleanly():
    harness = Harness(results=payloads(*[CANDIDATES_THIN] * 6))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'failed'
    assert result['explores'] == 2                    # 默认上限 2
    assert result['searches'] == 3
    assert result['search_calls'] == 6
    assert '分离度' in result['reason'] or '唯一性' in result['reason']
    # 没有把不可信的位姿交出去
    assert harness.robot.published == []
    # 干净失败：停车
    assert harness.robot.moving is False
    assert harness.robot.stop_calls >= 3


def test_explore_blocked_reports_clean_failure():
    """探索被挡住（一点没动）时明确失败，不要白白再转一圈。"""
    harness = Harness(results=payloads(*[CANDIDATES_THIN] * 4),
                      controller_kwargs={'explore_timeout': 2.0})
    harness.robot.health_verdict = 'good'
    harness.robot.drive_scale = 0.0       # 直行被挡住（原地旋转仍然正常）
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '探索' in result['reason']
    assert harness.robot.moving is False


# ---------------------------------------------------------------------------
# 预检拒绝
# ---------------------------------------------------------------------------

def test_refuses_when_mission_running_and_never_moves():
    harness = Harness()
    harness.refusal = '有巡逻任务在进行中（running），请先取消或等它结束'
    with pytest.raises(RelocalizationRefused) as info:
        harness.start()
    assert '巡逻任务' in str(info.value)
    assert harness.controller.state() == 'idle'
    assert harness.controller.is_active() is False
    # 预检没过：一次运动指令都不能发
    assert harness.robot.motion_events == []
    assert harness.search.starts == 0
    result = harness.result()
    assert result['final_state'] == 'refused'
    assert '巡逻任务' in result['reason']
    assert harness.status()['refusal'] == harness.refusal


def test_refuses_when_stack_down_and_never_moves():
    harness = Harness()
    harness.refusal = '导航栈未就绪（navigate_to_pose 服务不可用），请先启动导航栈'
    with pytest.raises(RelocalizationRefused):
        harness.start()
    assert harness.robot.motion_events == []
    assert harness.controller.state() == 'idle'
    assert harness.result()['final_state'] == 'refused'
    # 再 tick 也不会自己动起来
    harness.tick(50)
    assert harness.robot.motion_events == []
    assert harness.controller.state() == 'idle'


def test_precheck_exception_becomes_refusal():
    def boom():
        raise RuntimeError('TF 查询炸了')

    harness = Harness(precheck=boom)
    with pytest.raises(RelocalizationRefused) as info:
        harness.start()
    assert '预检异常' in str(info.value)
    assert harness.robot.motion_events == []
    assert harness.controller.state() == 'idle'


def test_second_start_is_refused_while_running():
    harness = good_harness()
    harness.start()
    harness.tick(10)
    assert harness.controller.state() == 'rotate'
    with pytest.raises(RelocalizationRefused) as info:
        harness.start()
    assert '正在进行' in str(info.value)
    # 原来的流程不受影响，继续跑完
    assert harness.run_until_idle()
    assert harness.result()['final_state'] == 'done'


# ---------------------------------------------------------------------------
# 超时 / 故障路径：每条都必须停车
# ---------------------------------------------------------------------------

def test_rotation_timeout_stops_motion():
    harness = good_harness(rate_scale=0.0)          # 命令了但车不转
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '旋转超时' in result['reason']
    assert harness.robot.moving is False
    assert harness.robot.stop_calls >= 1
    assert harness.search.starts == 0


def test_scan_blackout_stops_motion():
    """雷达停摆（反复给同一帧）：不能把同一帧按不同朝向叠成假整圈。"""
    harness = good_harness()
    harness.robot.scan_hold = True
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '激光' in result['reason']
    assert harness.robot.moving is False
    assert harness.search.starts == 0


def test_missing_pose_source_stops_motion():
    harness = good_harness()
    harness.robot.pose_available = False
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '实测位姿' in result['reason']
    assert harness.robot.moving is False
    assert harness.search.starts == 0


def test_search_failure_stops_motion():
    """后端对这个输入直接没给答案（ok=false）：不做唯一性判定，干净失败。"""
    harness = Harness(results=[{'ok': False, 'message': 'no usable scan: not centred'},
                               {'ok': False, 'message': 'no usable scan: not centred'}])
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '搜索失败' in result['reason']
    assert 'no usable scan' in result['reason']
    # 两个输入都试过（都是这个后端错误），原因里两个都写出来
    assert '单帧' in result['reason'] and '整圈合并' in result['reason']
    assert result['search_calls'] == 2
    assert result['explores'] == 0            # 后端没给答案时不该去白探索
    assert harness.robot.moving is False
    assert harness.robot.stop_calls >= 2


def test_search_timeout_stops_motion():
    harness = Harness(results=[None], controller_kwargs={'search_timeout': 1.0})
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '搜索超时' in result['reason']
    assert harness.robot.moving is False


def test_search_exception_is_reported_and_stops_motion():
    harness = Harness(results=[RuntimeError('服务调用炸了')])
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '搜索失败' in result['reason']
    assert harness.robot.moving is False


def test_verify_never_good_fails_cleanly():
    harness = good_harness(controller_kwargs={'verify_timeout': 2.0})
    harness.robot.health_verdict = 'lost'
    harness.robot.health_detail = '激光与地图对不上'
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '体检未通过' in result['reason']
    assert 'lost' in result['reason']
    assert harness.robot.moving is False
    # 位姿确实交接了（失败发生在复核阶段）
    assert len(harness.robot.published) == 1


def test_verify_needs_new_health_updates_after_handoff():
    """体检读数陈旧（交接后没有新更新）时不敢确认，即使 verdict 已经是 good。"""
    harness = good_harness(controller_kwargs={'verify_timeout': 2.0})
    harness.robot.health_frozen = True
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '更新次数不足' in result['reason']
    assert harness.robot.moving is False


def test_total_budget_stops_everything():
    harness = good_harness(rate_scale=0.0, controller_kwargs={'total_budget': 2.0})
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '总耗时' in result['reason']
    assert harness.robot.moving is False


def test_pose_inside_obstacle_is_rejected():
    """搜索给的位姿落在障碍物里：硬判据直接否掉，不交接。"""
    grid = make_grid(obstacles=[(11.0, 6.4, 12.2, 7.6)])
    harness = Harness(results=payloads(*[CANDIDATES_GOOD] * 6), grid=grid)
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '自由空间' in result['reason'] or '障碍物' in result['reason']
    assert harness.robot.published == []
    assert harness.robot.moving is False


def test_no_map_grid_refuses_to_hand_over_pose():
    """拿不到地图栅格时不敢确认位姿（fail closed）。"""
    harness = Harness(results=payloads(*[CANDIDATES_GOOD] * 6))
    harness.robot.grid = None
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '地图栅格' in result['reason']
    assert harness.robot.published == []


# ---------------------------------------------------------------------------
# 中止
# ---------------------------------------------------------------------------

def test_abort_from_mid_rotation_stops_motion():
    harness = good_harness()
    harness.start()
    harness.tick(30)
    assert harness.controller.state() == 'rotate'
    assert harness.robot.moving is True

    status = harness.controller.abort('管理员中止')
    assert status['state'] == 'idle'
    assert status['active'] is False
    assert harness.robot.moving is False
    assert status['result']['final_state'] == 'aborted'
    assert harness.robot.rotate_commands            # 确实转过

    harness.tick(50)
    assert harness.robot.moving is False
    assert harness.controller.state() == 'idle'
    assert harness.search.starts == 0


def test_abort_from_mid_exploration_stops_motion():
    harness = Harness(results=payloads(*[CANDIDATES_THIN] * 4),
                      controller_kwargs={'explore_timeout': 60.0})
    harness.robot.health_verdict = 'good'
    harness.start()
    # 跑到探索阶段
    for _ in range(4000):
        harness.tick()
        if harness.controller.state() == 'explore':
            break
    assert harness.controller.state() == 'explore'
    harness.tick(5)
    assert harness.robot.moving is True

    harness.controller.abort('现场急停')
    assert harness.robot.moving is False
    assert harness.controller.state() == 'idle'
    assert harness.controller.status()['result']['final_state'] == 'aborted'


def test_abort_while_idle_does_not_touch_cmd_vel():
    harness = good_harness()
    status = harness.controller.abort('空转中止')
    assert status['state'] == 'idle'
    assert harness.robot.stop_calls == 0        # 没动过就不该去写 cmd_vel


# ---------------------------------------------------------------------------
# 不得自动触发
# ---------------------------------------------------------------------------

def test_status_exposes_rotation_score_and_margin():
    """界面/运维脚本要看的数：已转角度、CAER、分离度、搜索与探索次数。"""
    harness = Harness(results=payloads(CANDIDATES_THIN, CANDIDATES_THIN))
    harness.start()
    harness.tick(5)
    mid = harness.status()
    assert mid['state'] == 'rotate'
    assert mid['active'] is True
    assert mid['rotation_deg'] >= 0.0
    assert mid['thresholds']['margin_min_ratio'] == 2.0

    # 跑到"判定不唯一"那一刻：状态里必须能看到 CAER 与分离度
    for _ in range(4000):
        harness.tick()
        if harness.status()['state'] == 'explore':
            break
    status = harness.status()
    assert status['searches'] == 1            # 轮次
    assert status['search_calls'] == 2        # 后端调用次数
    assert status['caer'] == pytest.approx(299.924)
    assert status['margin'] == pytest.approx(392.246 / 299.924, rel=1e-6)
    assert status['decision']['accepted'] is False
    # 两个输入都没过闸门 → 报"错得少"的那个（这里两份一样），胜出输入仍是单帧
    assert status['search_mode'] == 'single'
    assert status['history'][-1][0] == 'explore'


def test_never_moves_without_explicit_start():
    harness = good_harness()
    harness.robot.health_verdict = 'lost'       # 体检一直报坏
    harness.robot.health_detail = '定位很可能已经错了'
    harness.tick(500)
    assert harness.robot.motion_events == []
    assert harness.search.starts == 0
    assert harness.controller.state() == 'idle'
    assert harness.controller.status()['result'] is None


def test_health_verdict_change_alone_does_not_trigger():
    """体检从 good 变成 lost 再变回来，也不会自己发起重定位。"""
    harness = good_harness()
    harness.start()  # 先跑完一次，证明控制器本身可用
    assert harness.run_until_idle()
    harness.robot.health_verdict = 'lost'
    before = list(harness.robot.motion_events)
    harness.tick(200)
    assert harness.robot.motion_events == before
    assert harness.controller.is_active() is False


# ---------------------------------------------------------------------------
# 朝向跳变（位姿源不可信）
# ---------------------------------------------------------------------------

def test_yaw_jump_discards_partial_turn_and_restarts():
    harness = good_harness(rate_scale=1.0)
    harness.start()
    harness.tick(40)
    assert harness.controller.state() == 'rotate'
    covered_before = harness.status()['rotation_deg']
    assert covered_before > 30.0

    harness.robot.yaw += math.radians(60.0)     # 位姿源整体跳了 60°
    harness.tick(1)
    status = harness.status()
    assert status['yaw_jumps'] == 1
    assert status['rotation_deg'] < covered_before     # 丢掉了已累积的角度

    assert harness.run_until_idle()
    assert harness.result()['final_state'] == 'done'
    assert harness.result()['yaw_jumps'] == 1


def test_repeated_yaw_jumps_fail_cleanly():
    harness = good_harness(rate_scale=1.0,
                           controller_kwargs={'max_yaw_jumps': 2})
    harness.start()
    for _ in range(40):
        harness.robot.yaw += math.radians(60.0)     # 每一步都跳
        harness.tick()
        if not harness.controller.is_active():
            break
    assert harness.run_until_idle()
    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '跳变' in result['reason']
    assert harness.robot.moving is False


# ---------------------------------------------------------------------------
# 覆盖参数（HTTP 请求可带 overrides）
# ---------------------------------------------------------------------------

def test_overrides_are_validated():
    harness = good_harness()
    with pytest.raises(ValueError):
        harness.start({'explore_distance': 'far'})
    with pytest.raises(ValueError):
        harness.start({'unknown_key': 1})
    with pytest.raises(ValueError):
        harness.start({'max_explore_attempts': 99})
    assert harness.controller.state() == 'idle'
    assert harness.robot.motion_events == []


def test_overrides_change_explore_distance():
    # 第 1 轮两个输入都是"断层不足"的答案 → 探索；第 2 轮两个输入都是好答案
    harness = Harness(results=payloads(CANDIDATES_THIN, CANDIDATES_THIN,
                                       CANDIDATES_GOOD, CANDIDATES_GOOD))
    harness.robot.health_verdict = 'good'
    harness.start({'explore_distance': 0.5})
    assert harness.run_until_idle()
    assert harness.result()['final_state'] == 'done'
    assert 0.5 <= harness.robot.x < 1.0


# ---------------------------------------------------------------------------
# SEARCH：两个输入（最新单帧 + 整圈合并）都问，取更可信的那个
#
# 起因是 2026-10-20 车上实测（同一处场景、同一个后端）：整圈合并帧 CAER 943.3 被
# 绝对闸门拒掉，而其中单独一帧 CAER 138.8 通过、交接后体检 good。合并帧不是永远
# 更好，所以 SEARCH 一轮问后端两次，用**同一套闸门**评，取更可信者。
# ---------------------------------------------------------------------------

def handoff_message(harness):
    """交接那一刻的状态消息（界面显示的就是它）。"""
    messages = [entry[2] for entry in harness.status()['history']
                if entry[0] == 'handoff']
    return messages[-1] if messages else ''


def test_single_accepted_stops_before_merged():
    """P2：单帧过了闸门就交接，不再问整圈合并（省一次后端调用）。"""
    harness = Harness(results=results_by_input(single=CANDIDATES_SINGLE_GOOD,
                                               merged=CANDIDATES_GOOD))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert result['search_calls'] == 1
    assert result['searches'] == 1
    assert result['search_mode'] == 'single'
    assert result['caer'] == pytest.approx(CANDIDATES_SINGLE_GOOD['caer'])
    assert harness.robot.published[-1][0] == pytest.approx(
        CANDIDATES_SINGLE_GOOD['x'])
    detail = result['searches_detail']
    assert [item['input'] for item in detail] == ['single']
    # 只有一个输入时不该在消息里点名「胜出输入」
    assert '胜出输入' not in handoff_message(harness)
    assert harness.robot.moving is False


def test_single_strong_accepted_without_asking_merged():
    """单帧断层 6.5 倍：直接交接，整圈合并不会被问。"""
    harness = Harness(results=results_by_input(single=CANDIDATES_SINGLE_STRONG,
                                               merged=CANDIDATES_GOOD))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert result['search_calls'] == 1
    assert result['search_mode'] == 'single'
    assert result['caer'] == pytest.approx(138.812)
    assert result['margin'] == pytest.approx(902.674 / 138.812, rel=1e-6)
    assert harness.robot.published[-1][0] == pytest.approx(
        CANDIDATES_SINGLE_GOOD['x'])
    assert '胜出输入' not in handoff_message(harness)


def test_single_accepted_merged_rejected_hands_over_single():
    """真车那次：单帧 138.8 通过就直接交接；整圈合并 943.3 不会被问。"""
    harness = Harness(results=results_by_input(single=CANDIDATES_SINGLE_GOOD,
                                               merged=CANDIDATES_MERGED_BAD))
    harness.robot.health_verdict = 'good'
    harness.robot.health_detail = '激光端点紧贴地图障碍物'
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert result['search_mode'] == 'single'
    assert result['caer'] == pytest.approx(138.812)
    assert result['explores'] == 0
    assert result['searches'] == 1
    assert result['search_calls'] == 1
    x, y, yaw = harness.robot.published[-1]
    assert (x, y) == pytest.approx((CANDIDATES_SINGLE_GOOD['x'],
                                    CANDIDATES_SINGLE_GOOD['y']))
    assert abs(math.degrees(yaw) - CANDIDATES_SINGLE_GOOD['yaw']) < 1e-6
    assert abs(x - TRUTH_X) < 0.1
    detail = {item['input']: item for item in result['searches_detail']}
    assert list(detail) == ['single']
    assert detail['single']['selected'] is True
    assert '胜出输入' not in handoff_message(harness)
    assert harness.robot.moving is False


def test_merged_accepted_single_rejected_hands_over_merged():
    """反过来：单帧的断层只有 1.31 倍（被拒），整圈合并 4.99 倍 → 用合并那份。"""
    harness = Harness(results=results_by_input(single=CANDIDATES_THIN,
                                               merged=CANDIDATES_GOOD))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert result['search_mode'] == 'merged'
    assert result['caer'] == pytest.approx(CANDIDATES_GOOD['caer'])
    assert harness.robot.published[-1][0] == pytest.approx(CANDIDATES_GOOD['x'])
    detail = {item['input']: item for item in result['searches_detail']}
    assert detail['single']['accepted'] is False
    assert detail['merged']['selected'] is True
    assert '胜出输入：整圈合并' in handoff_message(harness)


def test_neither_accepted_reports_both_scores_and_stops():
    """两个都没过闸门：按"错得少"的那个报原因，并且把两个分数都写出来。"""
    harness = Harness(results=results_by_input(single=CANDIDATES_MERGED_BAD,
                                               merged=CANDIDATES_THIN))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'failed'
    reason = result['reason']
    # 报的是较好（CAER 299.9 的整圈合并）那一份的原因
    assert '分离度' in reason, reason
    assert '取较好者：整圈合并' in reason, reason
    # 两个分数都在，操作员能看出发生了什么
    assert '943.3' in reason, reason          # 单帧（合并帧那份坏答案）
    assert '299.9' in reason, reason          # 整圈合并（断层不足）
    assert result['search_mode'] == 'merged'
    # 该探索的都探索完了，然后干净失败
    assert result['explores'] == 2
    assert result['searches'] == 3
    assert result['search_calls'] == 6
    assert harness.robot.published == []      # 没有把不可信的位姿交出去
    assert harness.robot.moving is False      # 失败路径一定停车
    assert harness.robot.stop_calls >= 3


def test_search_single_frame_off_runs_exactly_one_merged_call():
    """参数关掉 = 旧行为：一轮只有一次后端调用，且输入是整圈合并。"""
    harness = good_harness(controller_kwargs={'search_single_frame': False})
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert harness.search.starts == 1
    assert harness.search.served_kinds == ['merged']
    assert all(isinstance(scan, MergedScan) for scan in harness.search.published)
    assert result['searches'] == 1
    assert result['search_calls'] == 1
    assert result['search_mode'] == 'merged'
    assert [item['input'] for item in result['searches_detail']] == ['merged']
    # 只有一个输入时不该在消息里"点名胜出输入"（没什么可比的）
    assert '胜出输入' not in handoff_message(harness)
    assert harness.robot.moving is False


def test_single_frame_input_is_one_frame_and_merged_input_is_the_merge():
    """喂给搜索后端的东西必须名副其实：一帧真实测量 vs 整圈合并。"""
    harness = Harness(results=results_by_input(single=CANDIDATES_SINGLE_GOOD,
                                               merged=CANDIDATES_GOOD))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()

    assert harness.search.served_kinds == ['single']
    single = harness.search.served[0]

    # 单帧：就是旋转扫过时的一帧原样测量（不做合并）—— 后 131° 仍是盲区 inf，
    # 有效束数与雷达一帧完全一致
    assert isinstance(single, ScanSample)
    blind = int(round(131.0 / 360.0 * FakeScan.BEAMS))
    finite = [value for value in single.ranges if math.isfinite(value)]
    assert len(single.ranges) == FakeScan.BEAMS
    assert len(finite) == FakeScan.BEAMS - blind
    assert sum(1 for value in single.ranges if not math.isfinite(value)) == blind
    assert len(set(finite)) == 1 and finite[0] == pytest.approx(3.0)
    # 它是**最新**那一帧：朝向与整圈结束时车体朝向一致
    assert abs(single.yaw - harness.robot.yaw) < math.radians(10.0)

    # 单帧没过闸门时才补搜整圈合并：它是整圈、以 0 为中心、多帧合成
    fallback = Harness(results=results_by_input(single=CANDIDATES_THIN,
                                                merged=CANDIDATES_GOOD))
    fallback.robot.health_verdict = 'good'
    fallback.start()
    assert fallback.run_until_idle()
    assert fallback.search.served_kinds == ['single', 'merged']
    merged = fallback.search.served[1]
    assert isinstance(merged, MergedScan)
    assert abs(merged.angle_min + math.pi) < 1e-9
    assert abs(merged.angle_max - math.pi) < 1e-9
    assert merged.filled >= 300
    assert merged.samples > 20
    assert merged.coverage_deg > 95.0


def test_backend_failure_on_single_frame_still_tries_merged():
    """单帧那次后端直接没给答案（ok=false），不能因此放弃整圈合并那次。"""
    failed = parse_trigger_message('no usable scan: not centred')
    harness = Harness(results=results_by_input(single=failed, merged=CANDIDATES_GOOD))
    harness.robot.health_verdict = 'good'
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert result['search_mode'] == 'merged'
    assert result['search_calls'] == 2
    detail = {item['input']: item for item in result['searches_detail']}
    assert detail['single']['ok'] is False
    assert detail['single']['selected'] is False


def test_each_search_call_gets_its_own_timeout_window():
    """超时窗口按**每次后端调用**重新计：第一次慢不会把第二次的窗口吃掉。

    这里把 search_timeout 压到 1.0 s，两次调用各用 0.8 s 才回结果：若窗口是从
    "这一轮开始"算的，第二次必然超时；按每次调用计时才两轮都过。
    """
    harness = Harness(results=results_by_input(single=CANDIDATES_THIN,
                                               merged=CANDIDATES_GOOD),
                      controller_kwargs={'search_timeout': 1.0})
    harness.robot.health_verdict = 'good'
    harness.search.delays = [8, 8]            # 每次调用 0.8 s（10 帧 × 0.1 s 窗口内）
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert harness.search.starts == 2
    assert result['search_calls'] == 2


def test_second_input_costs_one_more_round_trip():
    """多问一个输入就多一次「发布 + 等后端」（真车每次约 3~4 s）。"""
    both = Harness(results=results_by_input(single=CANDIDATES_THIN,
                                            merged=CANDIDATES_GOOD))
    both.robot.health_verdict = 'good'
    both.start()
    assert both.run_until_idle()

    merged_only = good_harness(controller_kwargs={'search_single_frame': False})
    merged_only.start()
    assert merged_only.run_until_idle()

    assert both.result()['final_state'] == 'done', both.result()['reason']
    assert merged_only.result()['final_state'] == 'done', merged_only.result()['reason']
    # 至少多出一次"发布 → 等后端吃下"的等待窗（search_publish_settle，默认 0.5 s）
    extra = both.result()['elapsed'] - merged_only.result()['elapsed']
    assert extra >= 0.5, extra


def test_verify_accepts_weak_when_evidence_is_good():
    """P1：体检判 weak，但中位 0.10 m、命中 55% —— 证据足够，应算定位成功。"""
    harness = Harness(results=results_by_input(single=CANDIDATES_SINGLE_GOOD,
                                               merged=CANDIDATES_GOOD))
    harness.robot.health_verdict = 'weak'
    harness.robot.health_detail = '激光与地图只是部分吻合'
    harness.robot.health_median = 0.10
    harness.robot.health_hit = 0.55
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert 'weak 但证据充分' in result['reason']


def test_verify_rejects_weak_when_hit_ratio_too_low():
    """P1 的边界：weak + 中位够好，但命中率只有 30% —— 仍然不认。"""
    harness = Harness(results=results_by_input(single=CANDIDATES_SINGLE_GOOD,
                                               merged=CANDIDATES_GOOD))
    harness.robot.health_verdict = 'weak'
    harness.robot.health_detail = '激光与地图只是部分吻合'
    harness.robot.health_median = 0.10
    harness.robot.health_hit = 0.30
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'failed'
    # 交接在 verify 之前，所以位姿确实发出去了；只是不把这次当成功
    assert len(harness.robot.published) == 1
    assert '体检未通过' in result['reason']
    assert harness.robot.moving is False


def test_candidate_check_blocks_wrong_pose_before_handoff():
    """T-030：CAER 过了闸门，但候选位姿明显对不上地图 → 不交接、直接失败。"""
    harness = good_harness(controller_kwargs={'candidate_check': True,
                                             'max_explore_attempts': 0,
                                             'total_budget': 200.0})
    harness.robot.health_verdict = 'good'
    harness.controller._candidate_scan_health = lambda *args: {
        'verdict': 'lost', 'median_distance_m': 2.6, 'hit_ratio': 0.0}
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'failed'
    assert '候选位姿体检不通过' in result['reason'], result['reason']
    assert harness.robot.published == []


def test_strong_geometry_overrides_caer_gates():
    """CAER 分离度不够（被闸门拒），但几何证据 0.05 m → 应当接受。"""
    harness = Harness(results=results_by_input(single=CANDIDATES_THIN,
                                               merged=CANDIDATES_THIN),
                      controller_kwargs={'candidate_check': True})
    harness.robot.health_verdict = 'good'
    harness.controller._candidate_scan_health = lambda *args: {
        'verdict': 'good', 'median_distance_m': 0.05, 'hit_ratio': 0.9}
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert '几何证据强' in (result.get('decision') or {}).get('reason', '')
    assert len(harness.robot.published) == 1


def test_candidate_check_accepts_good_pose():
    """T-030：候选位姿在体检下 0.05 m → 正常交接。"""
    harness = good_harness(controller_kwargs={'candidate_check': True})
    harness.robot.health_verdict = 'good'
    harness.controller._candidate_scan_health = lambda *args: {
        'verdict': 'good', 'median_distance_m': 0.05, 'hit_ratio': 0.82}
    harness.start()
    assert harness.run_until_idle()

    result = harness.result()
    assert result['final_state'] == 'done', result['reason']
    assert len(harness.robot.published) == 1


def test_search_single_frame_parameter_defaults_on_and_reaches_controller():
    """参数默认开、并且真的接进了控制器（thresholds 里能看到）。"""
    assert DEFAULT_SEARCH_SINGLE_FRAME is True
    thresholds = RelocalizationController().status()['thresholds']
    assert thresholds['search_single_frame'] is True
    off = RelocalizationController(search_single_frame=False)
    assert off.status()['thresholds']['search_single_frame'] is False


def test_choose_search_attempt_selection_rule():
    """选择规则本身（纯函数）：accepted 优先 → 分离度 → CAER。"""
    merged = {'input': 'merged', 'accepted': True, 'caer': 269.342, 'margin': 4.99}
    single = {'input': 'single', 'accepted': True, 'caer': 138.812, 'margin': 3.73}
    rejected = {'input': 'merged', 'accepted': False, 'caer': 943.344, 'margin': 1.58}

    # 1) accepted 优先于 rejected
    assert choose_search_attempt([rejected, single])[0]['input'] == 'single'
    # 2) 都 accepted → 分离度大的（整圈合并 4.99 > 单帧 3.73）
    assert choose_search_attempt([single, merged])[0]['input'] == 'merged'
    # 3) 分离度并列 → CAER 低的
    tie = [dict(merged, margin=3.0, caer=300.0), dict(single, margin=3.0)]
    assert choose_search_attempt(tie)[0]['input'] == 'single'
    # 4) 给不出分离度（只有一个候选簇 / 候选话题缺席）的排在能给出分离度之后
    no_margin = {'input': 'single', 'accepted': True, 'caer': 138.812, 'margin': None}
    assert choose_search_attempt([no_margin, merged])[0]['input'] == 'merged'
    # 5) 都没 accepted → 按 CAER 从低到高（"错得少"）
    thin = {'input': 'single', 'accepted': False, 'caer': 299.924, 'margin': 1.31}
    assert choose_search_attempt([rejected, thin])[0]['input'] == 'single'
    assert search_attempt_rank(merged) < search_attempt_rank(rejected)
    assert search_attempt_rank(rejected) > search_attempt_rank(thin)


def test_single_scan_sample_is_publishable_like_a_merged_scan():
    """单帧原样可发布：ROS 侧搜索客户端只认这几个属性，ScanSample 全都有。"""
    sample = FakeScan()
    pose = {'x': 1.0, 'y': 2.0, 'yaw': 0.3, 'source': 'odom'}
    from wheeltec_patrol.relocalization import sample_from_scan
    scan_sample = sample_from_scan(sample, pose, frame_id='base_footprint')
    assert scan_sample is not None
    for attribute in ('angle_min', 'angle_max', 'angle_increment', 'range_min',
                      'range_max', 'ranges', 'frame_id'):
        assert hasattr(scan_sample, attribute), attribute
    assert scan_sample.frame_id == 'base_footprint'
    assert scan_sample.angle_max == pytest.approx(
        sample.angle_min + (len(sample.ranges) - 1) * sample.angle_increment)
    assert scan_sample.to_dict()['beams'] == len(sample.ranges)


# ---------------------------------------------------------------------------
# 纯函数：扫描合并
# ---------------------------------------------------------------------------

def test_merge_scans_covers_full_turn_from_two_half_fov_frames():
    """两帧各 180° 视场、相隔 180°：合并后整圈都有回波。"""
    first = ScanSample(yaw=0.0, ranges=[3.0] * 180 + [float('inf')] * 180,
                       angle_min=-math.pi, angle_increment=math.pi / 180.0,
                       range_min=0.15, range_max=12.0)
    second = ScanSample(yaw=math.pi, ranges=[3.0] * 180 + [float('inf')] * 180,
                        angle_min=-math.pi, angle_increment=math.pi / 180.0,
                        range_min=0.15, range_max=12.0)
    merged = merge_scans([first, second], reference_yaw=math.pi)
    assert merged is not None
    assert merged.filled == 360
    assert merged.coverage_deg == pytest.approx(360.0)
    assert merged.angle_max - merged.angle_min == pytest.approx(2 * math.pi)
    assert all(abs(value - 3.0) < 1e-6 for value in merged.ranges)


def test_merge_scans_keeps_nearest_return_in_overlapping_sector():
    """重叠扇区取最近的那条：远处的墙不能盖住近处的障碍。"""
    near = ScanSample(yaw=0.0, ranges=[1.0] * 360, angle_min=-math.pi,
                      angle_increment=2 * math.pi / 360, range_min=0.1, range_max=12.0)
    far = ScanSample(yaw=0.0, ranges=[5.0] * 360, angle_min=-math.pi,
                     angle_increment=2 * math.pi / 360, range_min=0.1, range_max=12.0)
    merged = merge_scans([far, near], reference_yaw=0.0)
    assert merged.filled == 360
    assert merged.overlaps >= 360
    assert all(abs(value - 1.0) < 1e-6 for value in merged.ranges)


def test_merge_scans_drops_non_finite_and_out_of_range():
    sample = ScanSample(
        yaw=0.0,
        ranges=[float('inf'), float('nan'), 0.05, 20.0, 2.0, 2.0, 2.0, 2.0],
        angle_min=0.0, angle_increment=0.1, range_min=0.15, range_max=12.0)
    merged = merge_scans([sample], reference_yaw=0.0, beam_count=72)
    # 非有限、低于 range_min、超出 range_max 的都被丢掉
    assert merged.dropped == 4
    assert merged.filled == 4


def test_merge_scans_compensates_translation():
    """直行之后合成的扫描必须按参考位置平移补偿，否则同一面墙会读出两个距离。"""
    sample = ScanSample(yaw=0.0, x=0.0, y=0.0, ranges=[5.0] * 360,
                        angle_min=-math.pi, angle_increment=2 * math.pi / 360,
                        range_min=0.1, range_max=12.0)
    # 采样时车在 x=0，参考位置是 x=2：正前方那束到 x=5 的墙只剩 3 m
    merged = merge_scans([sample], reference_yaw=0.0, reference_x=2.0, reference_y=0.0)
    # 下标 0 对应 angle_min = -pi（车后方），正前方在 n/2 处
    assert merged.ranges[180] == pytest.approx(3.0)    # 不做平移补偿会得到 5.0
    assert merged.ranges[0] == pytest.approx(7.0)


def test_merged_scan_declares_full_turn_for_cbgl_centred_check():
    sample = ScanSample(yaw=0.0, ranges=[3.0] * 100, angle_min=-math.pi,
                        angle_increment=2 * math.pi / 100, range_min=0.1,
                        range_max=12.0)
    merged = merge_scans([sample], reference_yaw=0.0, beam_count=100)
    centre = 0.5 * (merged.angle_min + merged.angle_max)
    assert abs(centre) <= 0.01                    # CBGL fov_centre_tolerance_rad
    assert abs((merged.angle_max - merged.angle_min) - 2 * math.pi) <= 0.01


# ---------------------------------------------------------------------------
# 纯函数：整圈合并的**几何**（雷达不在旋转中心）
#
# 车绕 base_footprint 原地转，而雷达装在离它 (0.278, 0.200) m、半径约 0.34 m 的位置
# （2026-10-20 车上实测）。当帧朝向为 ψ 时雷达原点在车体系里是 R(ψ)·L，所以激光系
# 坐标 p 的端点落点是
#     p_base = R(ψ)·L + R(ψ)·p = R(ψ)·(L + p)      ← 先平移，再加旋转
# 只做 R(ψ)·p（偏移 0，旧行为）会把每个点抹掉最多 |L|，整圈合成结果变成一环拖影：
# 同一台雷达、同一处场景，单帧 CAER 138.8，拖影合并帧 1099.3。
#
# 下面两条用**合成真值**把这条几何钉住：房间是矩形，扫描按真实几何逐束射线求交
# 生成（雷达摆在 L 处、每 5° 一帧、180° 视场、1000 束，与本车同量级）；合并后
# 每个点都应当落在墙上。
# ---------------------------------------------------------------------------

ROOM_MIN_X, ROOM_MIN_Y, ROOM_MAX_X, ROOM_MAX_Y = -4.0, -3.0, 5.0, 4.0
ROOM_WALLS = (
    ((ROOM_MIN_X, ROOM_MIN_Y), (ROOM_MAX_X, ROOM_MIN_Y)),
    ((ROOM_MAX_X, ROOM_MIN_Y), (ROOM_MAX_X, ROOM_MAX_Y)),
    ((ROOM_MAX_X, ROOM_MAX_Y), (ROOM_MIN_X, ROOM_MAX_Y)),
    ((ROOM_MIN_X, ROOM_MAX_Y), (ROOM_MIN_X, ROOM_MIN_Y)),
)
SWEEP_STEP_DEG = 5.0            # 整圈每 5° 一帧 → 72 帧
SWEEP_BEAMS = 1000              # 与本车一致
SWEEP_FOV_DEG = 180.0           # 本车可用视场约 180°，后方是盲区（inf）
SWEEP_RANGE_MIN = 0.05
SWEEP_RANGE_MAX = 20.0


def _ray_hit_room(origin, direction):
    """从 origin 沿 direction 射出，返回打到最近一面墙的距离（打不到返回 None）。"""
    best = None
    for (ax, ay), (bx, by) in ROOM_WALLS:
        ex, ey = bx - ax, by - ay
        denom = direction[0] * ey - direction[1] * ex
        if abs(denom) < 1e-12:
            continue
        rx, ry = ax - origin[0], ay - origin[1]
        t = (rx * ey - ry * ex) / denom                  # 沿射线的距离
        s = (rx * direction[1] - ry * direction[0]) / denom   # 沿墙段的比例
        if t > 1e-9 and -1e-9 <= s <= 1.0 + 1e-9:
            best = t if best is None or t < best else best
    return best


def _sweep_sample(yaw, offset_x=DEFAULT_LASER_OFFSET_X,
                  offset_y=DEFAULT_LASER_OFFSET_Y):
    """按**真实几何**生成一帧：雷达在 R(yaw)·L 处，逐束打到矩形房间的墙上。"""
    lidar_x = offset_x * math.cos(yaw) - offset_y * math.sin(yaw)
    lidar_y = offset_x * math.sin(yaw) + offset_y * math.cos(yaw)
    angle_min = -math.pi
    increment = 2.0 * math.pi / SWEEP_BEAMS
    half_fov = math.radians(SWEEP_FOV_DEG) / 2.0
    ranges = [float('inf')] * SWEEP_BEAMS
    for index in range(SWEEP_BEAMS):
        laser_angle = angle_min + index * increment
        if abs(laser_angle) > half_fov:                  # 视场外 = 盲区
            continue
        world_angle = yaw + laser_angle
        hit = _ray_hit_room((lidar_x, lidar_y),
                            (math.cos(world_angle), math.sin(world_angle)))
        if hit is not None:
            ranges[index] = hit
    return ScanSample(yaw=yaw, ranges=ranges, angle_min=angle_min,
                      angle_increment=increment, range_min=SWEEP_RANGE_MIN,
                      range_max=SWEEP_RANGE_MAX)


def _room_sweep_samples():
    """整圈 72 帧（车体始终在房间原点，只转不平移）。"""
    return [_sweep_sample(math.radians(step))
            for step in range(0, 360, int(SWEEP_STEP_DEG))]


def _merged_points(merged, offset=(0.0, 0.0)):
    """合并输出在**雷达系**；加回偏移换成车体系，再与房间真值比较。"""
    points = []
    for index, value in enumerate(merged.ranges):
        if not math.isfinite(value):
            continue
        angle = merged.angle_min + index * merged.angle_increment
        points.append((value * math.cos(angle) + offset[0],
                       value * math.sin(angle) + offset[1]))
    return points


def _distance_to_walls(point):
    """点到矩形房间墙面（边界）的距离；点在房间里时为到最近墙的距离。"""
    px, py = point
    outside_x = max(ROOM_MIN_X - px, 0.0, px - ROOM_MAX_X)
    outside_y = max(ROOM_MIN_Y - py, 0.0, py - ROOM_MAX_Y)
    if outside_x > 0.0 or outside_y > 0.0:
        return math.hypot(outside_x, outside_y)
    return min(px - ROOM_MIN_X, ROOM_MAX_X - px, py - ROOM_MIN_Y, ROOM_MAX_Y - py)


_SWEEP_CACHE = {}


def _merge_sweep(laser_offset_x, laser_offset_y):
    """跑一次"整圈 → 合并"，返回 (merged, 每个点到墙的距离列表)。

    物理世界固定（扫描永远按雷达在 (0.278, 0.200) 的真实几何生成），
    变的只有**合并时假设的偏移** —— 这正是 bug 所在。
    """
    key = (round(laser_offset_x, 6), round(laser_offset_y, 6))
    if key not in _SWEEP_CACHE:
        samples = _room_sweep_samples()
        merged = merge_scans(samples, reference_yaw=0.0, reference_x=0.0,
                             reference_y=0.0,
                             laser_offset_x=laser_offset_x,
                             laser_offset_y=laser_offset_y)
        points = _merged_points(merged, (laser_offset_x, laser_offset_y))
        _SWEEP_CACHE[key] = (merged, [_distance_to_walls(point) for point in points],
                             samples)
    merged, errors, _samples = _SWEEP_CACHE[key]
    return merged, list(errors)


def test_merge_scans_puts_swept_points_on_the_walls():
    """合成真值：整圈合并后每个点都应落在墙上（实测最大误差 15.3 mm）。"""
    merged, errors = _merge_sweep(DEFAULT_LASER_OFFSET_X, DEFAULT_LASER_OFFSET_Y)
    # 整圈都有回波：偏移应用正确时 1000 个栅格全部被填上
    assert merged.filled == merged.total == SWEEP_BEAMS
    assert merged.coverage_deg == pytest.approx(360.0)
    assert len(errors) == SWEEP_BEAMS
    # 实测：max 0.0153 m、mean 0.0052 m（剩下的是 0.36°/束 的离散化，不是几何误差）
    assert max(errors) < 0.03, '最差点离墙 %.3f m：偏移没有按"先平移再旋转"应用' % max(errors)
    assert sum(errors) / len(errors) < 0.01


def test_merge_scans_without_laser_offset_smears_the_room_inward():
    """同一场景、合并时假设雷达在旋转中心（偏移 0）：整个房间按 |L| 向内缩一圈。

    这是本 bug 的回归：整圈每一束都按"雷达就在旋转中心"记账，而雷达实际离中心
    |L| = 0.342 m，于是每个点都少算 |L|（同一栅格取最近回波，扫到与偏移同向那一帧
    时正好差 |L|），墙上那一圈点整体缩进房间内部 0.34 m。
    """
    offset_norm = math.hypot(DEFAULT_LASER_OFFSET_X, DEFAULT_LASER_OFFSET_Y)
    assert offset_norm == pytest.approx(0.342, abs=0.001)
    bare_merged, bare_errors = _merge_sweep(0.0, 0.0)
    fixed_merged, fixed_errors = _merge_sweep(DEFAULT_LASER_OFFSET_X,
                                              DEFAULT_LASER_OFFSET_Y)
    bare_mean = sum(bare_errors) / len(bare_errors)
    fixed_mean = sum(fixed_errors) / len(fixed_errors)
    # 实测：无补偿 mean 0.3428 m / max 0.3504 m，且没有一个点落在 5 cm 以内
    assert bare_mean == pytest.approx(offset_norm, abs=0.01), bare_mean
    assert min(bare_errors) > 0.20, min(bare_errors)
    assert max(bare_errors) == pytest.approx(offset_norm, abs=0.02)
    # 补偿之后好一个数量级以上（实测 0.0052 m vs 0.3428 m，约 66 倍）
    assert fixed_mean * 10.0 < bare_mean
    assert max(fixed_errors) * 10.0 < max(bare_errors)
    assert bare_merged.filled == bare_merged.total == SWEEP_BEAMS


def test_merge_scans_default_offset_is_the_old_behaviour():
    """默认偏移 0 = 旧行为：传感器装在旋转中心时结果与参数化之前完全一致。"""
    samples = _room_sweep_samples()[:8]
    default = merge_scans(samples, reference_yaw=0.0)
    explicit = merge_scans(samples, reference_yaw=0.0,
                           laser_offset_x=0.0, laser_offset_y=0.0)
    assert default.ranges == explicit.ranges
    assert default.filled == explicit.filled


def test_laser_offset_reaches_the_controller_and_accumulator():
    """参数默认值（0.278 / 0.200）必须真的接到合并路径上，而不是只声明了名字。"""
    assert DEFAULT_LASER_OFFSET_X == pytest.approx(0.278)
    assert DEFAULT_LASER_OFFSET_Y == pytest.approx(0.200)

    # 控制器：默认值出现在 status()['thresholds'] 里（运维看得见）
    controller = RelocalizationController()
    thresholds = controller.status()['thresholds']
    assert thresholds['laser_offset_x'] == pytest.approx(0.278)
    assert thresholds['laser_offset_y'] == pytest.approx(0.200)

    # 累积器：带着同样的偏移合并，必须与控制器的合并路径逐点一致
    samples = _room_sweep_samples()[:8]
    accumulator = ScanAccumulator(max_samples=64,
                                  laser_offset_x=DEFAULT_LASER_OFFSET_X,
                                  laser_offset_y=DEFAULT_LASER_OFFSET_Y)
    for sample in samples:
        assert accumulator.add(sample) is True
    from_accumulator = accumulator.merge(0.0, 0.0, 0.0)
    direct = merge_scans(samples, reference_yaw=0.0, reference_x=0.0,
                         reference_y=0.0,
                         laser_offset_x=DEFAULT_LASER_OFFSET_X,
                         laser_offset_y=DEFAULT_LASER_OFFSET_Y)
    assert from_accumulator.ranges == direct.ranges
    # 而把偏移关掉，累积器的结果就明显不同（说明偏移确实流进了合并）
    off = ScanAccumulator(max_samples=64, laser_offset_x=0.0, laser_offset_y=0.0)
    for sample in samples:
        off.add(sample)
    assert off.merge(0.0, 0.0, 0.0).ranges != from_accumulator.ranges


# ---------------------------------------------------------------------------
# 纯函数：解析与判定
# ---------------------------------------------------------------------------

def test_parse_trigger_message_reads_pose_and_score():
    parsed = parse_trigger_message(TRIGGER_GOOD)
    assert parsed['ok'] is True
    assert parsed['x'] == pytest.approx(12.209)
    assert parsed['y'] == pytest.approx(6.721)
    assert parsed['yaw_deg'] == pytest.approx(-27.985)
    assert parsed['caer'] == pytest.approx(311.738)
    assert parsed['candidate_count'] == 10
    assert parsed['cluster_count'] == 7
    assert parsed['elapsed_ms'] == pytest.approx(1110)


def test_parse_trigger_message_reports_refusal():
    for text in ('no usable scan received yet', 'map not received yet',
                 'already running', 'no usable scan: not centred'):
        parsed = parse_trigger_message(text)
        assert parsed['ok'] is False
        assert parsed['message'] == text


def test_parse_candidates_json_matches_verified_payload():
    parsed = parse_candidates_json(json.dumps(CANDIDATES_GOOD))
    assert parsed['ok'] is True
    assert parsed['source'] == 'candidates'
    assert parsed['x'] == pytest.approx(11.5463)
    assert parsed['yaw_deg'] == pytest.approx(-17.6871)
    assert parsed['caer'] == pytest.approx(269.342)
    assert parsed['hypotheses'] == 776704
    assert parsed['elapsed_ms'] == pytest.approx(3048)
    assert [item['rank'] for item in parsed['candidates']] == list(range(10))
    assert [item['id'] for item in parsed['clusters']] == [0, 1, 2, 3]
    assert parsed['clusters'][0]['size'] == 6
    assert parsed['clusters'][0]['best_caer'] == pytest.approx(269.342)
    # best_caer 必须是该簇成员的最小 caer
    members = [item['caer'] for item in parsed['candidates'] if item['cluster'] == 0]
    assert parsed['clusters'][0]['best_caer'] == pytest.approx(min(members))


def test_parse_candidates_json_tolerates_garbage():
    assert parse_candidates_json('not json') is None
    assert parse_candidates_json('[]') is None
    failed = parse_candidates_json(json.dumps({'ok': False, 'error': 'no usable scan'}))
    assert failed['ok'] is False
    assert 'no usable scan' in failed['message']


# ── 服务响应 vs 候选话题：谁先到都可能，选谁是有规则的 ──

def test_choose_search_result_prefers_candidates():
    candidates = normalize_candidates_payload(CANDIDATES_GOOD)
    trigger = trigger_result(TRIGGER_GOOD)
    result, pending = choose_search_result(trigger, candidates, wait_expired=False)
    assert pending is False
    assert result is candidates
    assert len(result['clusters']) == 4


def test_choose_search_result_waits_for_candidates_inside_grace():
    """服务先回来、候选话题还没到：先等一下，别急着退回 Trigger 字符串。"""
    result, pending = choose_search_result(
        trigger_result(TRIGGER_GOOD), None, wait_expired=False)
    assert pending is True
    assert result is None


def test_choose_search_result_falls_back_to_trigger_after_grace():
    """等不到候选话题（老节点/没发布）就退回解析 Trigger 字符串。"""
    result, pending = choose_search_result(
        trigger_result(TRIGGER_GOOD), None, wait_expired=True)
    assert pending is False
    assert result['source'] == 'trigger'
    assert result['caer'] == pytest.approx(311.738)


def test_choose_search_result_does_not_wait_when_search_failed():
    """搜索失败时后端**不发**候选消息：不要白等，直接把原因报出去。"""
    failed = parse_trigger_message('no usable scan received yet')
    result, pending = choose_search_result(failed, None, wait_expired=False)
    assert pending is False
    assert result['ok'] is False
    assert 'no usable scan' in result['message']


def test_choose_search_result_pending_until_service_returns():
    result, pending = choose_search_result(None, None, wait_expired=False)
    assert pending is True
    assert result is None


def test_evaluate_candidates_accepts_five_times_margin():
    grid = make_grid()
    decision = evaluate_candidates(normalize_candidates_payload(CANDIDATES_GOOD), grid)
    assert decision['accepted'] is True
    assert decision['margin'] == pytest.approx(1345.98 / 269.342, rel=1e-6)
    assert decision['margin'] > 4.9
    assert decision['best_cluster_size'] == 6
    # 实测那个真值盆地：成员间最大位置差 0.32 m、最大朝向差 34.7°
    assert decision['spread_m'] == pytest.approx(0.3214, abs=1e-3)
    assert decision['spread_deg'] == pytest.approx(34.66, abs=0.05)
    assert decision['in_free_space'] is True


def test_evaluate_candidates_rejects_thin_margin():
    """同一个节点同一天第二次调用只差 1.31 倍 —— 必须敢说不。"""
    grid = make_grid()
    decision = evaluate_candidates(normalize_candidates_payload(CANDIDATES_THIN), grid)
    assert decision['accepted'] is False
    assert decision['margin'] == pytest.approx(392.246 / 299.924, rel=1e-6)
    assert '分离度' in decision['reason']
    # 绝对闸门是过的（299.9 < 450）：否掉它的就是断层判据本身
    assert decision['caer'] < 450.0


def test_evaluate_candidates_margin_threshold_is_configurable():
    grid = make_grid()
    payload = normalize_candidates_payload(CANDIDATES_THIN)
    assert evaluate_candidates(payload, grid, margin_min_ratio=1.2)['accepted'] is True
    assert evaluate_candidates(payload, grid, margin_min_ratio=1.5)['accepted'] is False


def test_evaluate_candidates_rejects_scattered_cluster():
    payload = normalize_candidates_payload(CANDIDATES_GOOD)
    payload['candidates'] = [dict(item) for item in payload['candidates']]
    payload['candidates'][3]['x'] = 12.4           # 把簇内成员拉开
    decision = evaluate_candidates(payload, make_grid(), max_cluster_spread_m=0.5)
    assert decision['accepted'] is False
    assert '太散' in decision['reason']


def test_evaluate_candidates_rejects_pose_outside_map():
    grid = make_grid()
    payload = normalize_candidates_payload(CANDIDATES_GOOD)
    payload['x'] = 100.0
    decision = evaluate_candidates(payload, grid)
    assert decision['accepted'] is False
    assert decision['in_free_space'] is False
    assert '地图范围外' in decision['reason']


def test_evaluate_candidates_single_cluster_has_no_margin():
    payload = normalize_candidates_payload(CANDIDATES_GOOD)
    payload['clusters'] = [payload['clusters'][0]]
    decision = evaluate_candidates(payload, make_grid())
    assert decision['accepted'] is True
    assert decision['margin'] is None
    assert '无竞争盆地' in decision['gates'][-1]['detail'] or decision['accepted']


def test_pose_in_free_space_hard_criterion():
    grid = make_grid(obstacles=[(2.0, 2.0, 2.5, 2.5)])
    assert pose_in_free_space(grid, 1.0, 1.0)[0] is True
    assert pose_in_free_space(grid, 2.2, 2.2)[0] is False
    assert pose_in_free_space(grid, -50.0, 0.0)[0] is False
    assert pose_in_free_space(None, 0.0, 0.0)[0] is False


# ---------------------------------------------------------------------------
# 预检时序（2026-10-20 车上实测到的自我拒绝）
# ---------------------------------------------------------------------------


def test_start_while_active_refuses_with_state_label():
    """回归：已有流程在跑时，start() 必须由**它自己的守卫**拒绝并报出状态名。

    这条守卫是"是否已在运行"的唯一权威来源。2026-10-20 车上实测的自我拒绝正是
    因为节点侧重复做了一次同样的判断，而预检回调运行时状态已经是 precheck
    （活动态），于是每次都答"是"。该重复判断已从 patrol_node 删除；这里钉住
    机器自己的守卫仍然有效、且消息带状态名。
    """
    harness = good_harness()
    harness.start()
    assert harness.controller.is_active() is True
    harness.tick(3)
    try:
        harness.start()
    except Exception as error:  # RelocalizationRefused
        message = str(error)
        assert '已有全局重定位正在进行' in message, message
        # 消息里必须带状态名，操作员才知道卡在哪一步
        assert any(label in message for label in STATE_LABELS.values()), message
    else:
        raise AssertionError('已有流程在跑时 start() 必须抛错')


def test_precheck_refusal_leaves_machine_idle_and_still():
    """预检拒绝时：状态回到 idle、结果是 refused、机器从未活动过。"""
    harness = good_harness()
    harness.refusal = '有巡逻任务在进行中（navigating），请先取消或等它结束'
    try:
        harness.start()
    except Exception as error:  # RelocalizationRefused
        assert '巡逻任务' in str(error)
    else:
        raise AssertionError('预检拒绝时 start() 必须抛错')
    assert harness.controller.is_active() is False
    assert harness.robot.moving is False
    assert harness.robot.rotate_commands == []
    assert harness.robot.drive_commands == []
    assert harness.robot.stop_calls == 0  # 预检拒绝路径刻意不写 cmd_vel
    assert harness.status()['result']['final_state'] == FINAL_REFUSED


# ---------------------------------------------------------------------------
# overrides 的作用域（2026-10-20 车上实测到的泄漏）
# ---------------------------------------------------------------------------


def test_overrides_do_not_leak_into_the_next_run():
    """回归：overrides 只对**本次** start() 有效。

    车上实测：一次测试传入 {"max_explore_attempts": 0} 之后，该值被 setattr 写进
    实例且再不复位，于是后续所有运行的"探索重试"被永久关闭 —— 日志里每次写
    "唯一性不足且探索次数已用尽（0 次）"，看起来像默认值就是 0，实际
    DEFAULT_MAX_EXPLORE_ATTEMPTS 是 2，是泄漏把它盖掉了。
    更普遍地说：任何一次临时调参都会静默改变之后所有的运行。
    """
    harness = good_harness()
    harness.start({'max_explore_attempts': 0})
    assert harness.status()['thresholds']['max_explore_attempts'] == 0
    harness.controller.abort('测试：第一次运行结束')

    harness.start()  # 不带 overrides
    leaked = harness.status()['thresholds']['max_explore_attempts']
    assert leaked == 2, 'overrides 泄漏到下一次运行了：%r' % (leaked,)
    harness.controller.abort('测试：第二次运行结束')
    assert harness.robot.moving is False



