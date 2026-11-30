"""全局重定位流程（ROS 无关）：原地整圈 → 搜索 → 判唯一性 → 探索 → 交接 → 体检复核。

为什么单独一个模块
------------------
流程里每一步都要能在没有 ROS 的机器上跑测试：整圈的角度闭环、扫描合并、CAER
断层判定、探索次数上限、各段超时、"失败时必须停车" —— 这些都不需要 rclpy。
所有与机器人/ROS 的交互都通过**注入的可调用对象**完成（旋转、直行、停车、实测位姿、
激光、搜索后端、位姿发布、体检读取、时钟），因此本模块可以脱离 ROS 单元测试，
与 `station_scheduler.py` 的做法一致。

流程（与现场约定的顺序一致）
--------------------------
    PRECHECK  预检：任务空闲、导航栈在线、有地图、激光新鲜、没有正在进行的重定位；
              不满足就**明确拒绝并给出原因**，绝不在预检没过时动车
    ROTATE    原地整圈：闭环实测角度（本车速度平滑器会把角速度砍掉一截，按
              "命令角速度 × 时间"记账一定转不够），过程中累积扫描；停稳后合成
              一帧 360° 扫描（机器人坐标系），把 180° 视场补成整圈
    SEARCH    把输入交给搜索后端（CBGL，`std_srvs/Trigger`），读回位姿与候选。默认
              一轮问两次：**最新单帧** → **整圈合并扫描**（见下方"为什么要问两次"）
    DECIDE    判唯一性：最佳候选簇与次佳候选簇的 CAER 比值（默认 ≥2.0）、最佳簇
              离散度、位姿落在地图自由空间内；两次结果用**同一套闸门**评，取更
              可信的那个；都不满足则**不把位姿交出去**
    EXPLORE   直行一小段（闭环实测距离）后重新整圈再搜：只靠旋转无法区分平移型歧义
    HANDOFF   以小协方差把位姿发到 `/initialpose`（AMCL 接管跟踪；**不**自己发
              map->odom，那是 AMCL 的职责）
    VERIFY    看现有定位体检是否在给定时间内给出 good（连续 3 次一致才发布结论）
    DONE/FAILED  无论成败都停车、清状态、给出结构化结果

为什么要问两次（2026-10-20 车上实测，同一处场景、同一个后端）
------------------------------------------------------------
- 整圈合并扫描（351° 覆盖、976/1000 束有回波）：CAER **943.3** → 被绝对闸门拒掉
  （上限 450，好答案实测 269~312）；
- 其中**单独一帧**（285 束有效）：CAER **138.8** → 闸门放行，交给 AMCL 后体检判定
  `good`（中位 0.00 m、命中率 99%）。

合并帧不是永远更好：把很多帧拼成整圈时，每帧的噪声被摊到整圈上、局部细节被"抹平"，
CAER 反而涨上去（"到处都像"也是高分）。所以 SEARCH 不再只赌一个输入，而是两个都问，
用同一套闸门评，**通过闸门且分离度更高**的那个胜出；两个都没过时，按"错得少"的那个
报原因，并把两个分数都写进消息里，操作员一眼能看出发生了什么。

线程模型
--------
- `tick()` / `start()` / `abort()` 都由 ROS 线程调用（`PatrolNode._tick()` 与命令队列），
  内部用 RLock 串行化；HTTP 线程只调用 `status()`，它不调用任何注入回调。
- 状态机**不会**自己触发：没有任何定时器、没有从体检结论自动发起的路径，
  只有显式 `start()` 才会动车（这是本模块的硬约束，有单元测试守着）。

CAER 判定依据（本车实测，见 log_entry_2026-10-15_backend_evaluation.md）
--------------------------------------------------------------------
- CAER **越低越好**；细网格下真值盆地占住前 4 名：269 / 365 / 460 / 536，
  次佳盆地 1346 —— 断层 **5.0 倍**；
- 默认（粗）网格下：答案正确时 CAER 311.7，答案错误时 ~700（差 2.2 倍）；
- 所以既用**簇间比值**（主判据，默认 ≥2.0），也用**绝对上限**（`max_caer`，默认 450，
  0 表示关闭）兜底：候选话题缺席、只有 Trigger 字符串时，绝对上限是唯一的证据。

搜索后端接口（2026-10-15 现场核对）
----------------------------------
- 服务：`std_srvs/Trigger`，默认 `/global_localization`（阻塞 1~4 秒，细网格约 3.05 秒）；
- 候选话题：`std_msgs/String`（JSON），节点参数 `candidates_topic` 默认 `~/candidates`，
  而 `~` 展开成节点全名，所以实际话题是 **`/cbgl_node/candidates`**；
- **搜索失败时该话题不发任何消息**（实测），所以必须保留"解析 Trigger 字符串"的退路。
"""
import json
import math
import re
import threading
import time
from copy import deepcopy
from dataclasses import dataclass

# 体检结论的取值来自既有模块，避免两处各写一份字符串
from .localization_check import (
    VERDICT_GOOD, VERDICT_LOST, VERDICT_WEAK, VERDICT_WRONG,
    evaluate_localization, scan_endpoints)

# ---------------------------------------------------------------------------
# 状态
# ---------------------------------------------------------------------------

STATE_IDLE = 'idle'
STATE_PRECHECK = 'precheck'
STATE_ROTATE = 'rotate'
STATE_SEARCH = 'search'
STATE_DECIDE = 'decide'
STATE_EXPLORE = 'explore'
STATE_HANDOFF = 'handoff'
STATE_VERIFY = 'verify'
STATE_DONE = 'done'
STATE_FAILED = 'failed'

STATE_LABELS = {
    STATE_IDLE: '空闲',
    STATE_PRECHECK: '预检',
    STATE_ROTATE: '原地整圈',
    STATE_SEARCH: '搜索位姿',
    STATE_DECIDE: '判定唯一性',
    STATE_EXPLORE: '直行探索',
    STATE_HANDOFF: '交接 AMCL',
    STATE_VERIFY: '体检复核',
    STATE_DONE: '完成',
    STATE_FAILED: '失败',
}

# 正在跑（会动车）的状态
ACTIVE_STATES = frozenset({
    STATE_PRECHECK, STATE_ROTATE, STATE_SEARCH, STATE_DECIDE,
    STATE_EXPLORE, STATE_HANDOFF, STATE_VERIFY,
})
# 终态：没有动作在跑，可以再次 start()
TERMINAL_STATES = frozenset({STATE_IDLE, STATE_DONE, STATE_FAILED})

# 结构化结果里的 final_state（比 state 多一个"被拒绝"）
FINAL_DONE = 'done'
FINAL_FAILED = 'failed'
FINAL_ABORTED = 'aborted'
FINAL_REFUSED = 'refused'

# ---------------------------------------------------------------------------
# 默认参数（现场可改；README 里有同一张表）
# ---------------------------------------------------------------------------

# 整圈：角速度取"慢速"，配合闭环实测角度；超时按最坏情况（角速度被砍到 1/3）留足
DEFAULT_ROTATION_RATE = 0.6            # rad/s，约 34°/s
DEFAULT_ROTATION_TARGET_DEG = 360.0    # 目标转过角度
DEFAULT_ROTATION_TIMEOUT = 60.0        # 秒；0.6 rad/s 理想 10.5s，砍半 21s，砍到 1/3 也要 31s
DEFAULT_ROTATION_SETTLE = 0.5          # 秒；停下后再等一会儿才合成扫描（等车真停稳）
DEFAULT_POSE_TIMEOUT = 3.0             # 秒；拿不到实测位姿多久就放弃（闭环不能瞎转）
DEFAULT_SCAN_TIMEOUT = 3.0             # 秒；旋转期间多久没有**新的一帧**激光就放弃
DEFAULT_MAX_YAW_JUMPS = 3              # 实测朝向跳变（位姿源不可信）允许的重来次数

DEFAULT_SEARCH_TIMEOUT = 25.0          # 秒；CBGL 实测 1.1~3.2s，留足余量（**每次调用**各一份）
DEFAULT_SEARCH_PUBLISH_SETTLE = 0.5    # 秒；先把本轮输入发出去，再调服务（避免后端还用旧帧）
DEFAULT_SEARCH_SINGLE_FRAME = True     # 一轮 SEARCH 里除整圈合并外，再用最新单帧问一次

# 搜索输入标识（结果/状态/日志里都用这两个字符串）
SEARCH_INPUT_SINGLE = 'single'         # 最新单帧：旋转过程中的**一次真实测量**
# verify 的「成交式接受」：weak 但证据足够也算通过（2026-11-13 P1）
DEFAULT_VERIFY_WEAK_MEDIAN_M = 0.20
DEFAULT_VERIFY_WEAK_HIT_RATIO = 0.5

# 交接前体检：候选位姿在 map 里的端点中位距离上限（T-030）
DEFAULT_CANDIDATE_MEDIAN_MAX_M = 0.25

SEARCH_INPUT_MERGED = 'merged'         # 整圈合并扫描（原来的唯一输入；现在只作后备）
SEARCH_INPUT_LABELS = {
    SEARCH_INPUT_SINGLE: '单帧',
    SEARCH_INPUT_MERGED: '整圈合并',
}

DEFAULT_EXPLORE_DISTANCE = 1.5         # m
DEFAULT_EXPLORE_SPEED = 0.15           # m/s
DEFAULT_EXPLORE_TIMEOUT = 25.0         # 秒
DEFAULT_EXPLORE_MIN_PROGRESS = 0.30    # m；前进不足这么多就认为被挡住，直接失败
DEFAULT_MAX_EXPLORE_ATTEMPTS = 2

DEFAULT_MARGIN_MIN_RATIO = 2.0         # 最佳簇 / 次佳簇 的 CAER 比值下限
DEFAULT_MAX_CAER = 450.0               # 绝对上限（越低越好）；0 = 关闭
DEFAULT_MIN_CLUSTER_SIZE = 1           # 最佳簇成员数下限（实测真值盆地 4 个）
DEFAULT_MAX_CLUSTER_SPREAD_M = 1.0     # 最佳簇位置离散度上限（CBGL 聚类半径 0.5m 的 2 倍）
DEFAULT_MAX_CLUSTER_SPREAD_DEG = 60.0  # 最佳簇朝向离散度上限（CBGL 聚类 30° 的 2 倍）
DEFAULT_POSE_CLEARANCE_M = 0.10        # 位姿离障碍物多近就认定"车在墙里"
DEFAULT_REQUIRE_FREE_SPACE = True

DEFAULT_VERIFY_TIMEOUT = 12.0          # 秒；体检的"settle"窗口
DEFAULT_VERIFY_MIN_UPDATES = 3         # 至少要看到几次**新的**体检更新（迟滞需要 3 次）
DEFAULT_HANDOFF_SETTLE = 1.0           # 秒；发完 /initialpose 再开始计时体检窗口

DEFAULT_TOTAL_BUDGET = 240.0           # 秒；整个流程的总预算（兜底，任何状态超了都停车）
DEFAULT_MERGE_BEAMS = 0                # 0 = 用源扫描的光束数（本车 1000）
DEFAULT_MIN_MERGED_BINS = 32           # 合并后有回波的栅格下限（CBGL 自己要求 ≥16）
DEFAULT_MAX_RANGE = 0.0                # 0 = 用 LaserScan 自带量程
DEFAULT_HISTORY_LIMIT = 64

# 雷达不在旋转中心（2026-10-20 车上实测）：整圈是绕 base_footprint 转的，而雷达装在
# 离它 (0.278, 0.200) m、半径约 0.34 m 的位置。合并时必须先把每束点按这个偏移平移
# 到车体原点（再按当帧朝向旋转），否则每个点会被抹出最多 ±0.34 m 的位移，整圈合成
# 结果变成一圈拖影：同一个雷达、同一处场景，单帧 CAER 138.8，拖影合并帧 1099.3。
# 装在旋转中心的传感器把这两个参数设成 0，即回到旧行为（见 merge_scans 的默认值）。
DEFAULT_LASER_OFFSET_X = 0.278         # m，base_footprint 坐标系下的固定偏移
DEFAULT_LASER_OFFSET_Y = 0.200         # m；两者一起构成偏移量 L

MERGE_MIN_BEAMS = 72
MERGE_MAX_BEAMS = 8192
DEFAULT_MAX_SAMPLES = 400              # 旋转期间最多保留多少帧（约 20~40 秒 @10~20Hz）

# 允许按次覆盖的参数（HTTP 请求里带 overrides）：名字 -> (属性名, 类型, 下限, 上限)
OVERRIDABLE = {
    'rotation_rate': ('_rotation_rate', float, 0.05, 3.0),
    'rotation_target_deg': ('_rotation_target_deg', float, 30.0, 720.0),
    'rotation_timeout': ('_rotation_timeout', float, 1.0, 300.0),
    'explore_distance': ('_explore_distance', float, 0.0, 10.0),
    'explore_speed': ('_explore_speed', float, 0.02, 1.0),
    'max_explore_attempts': ('_max_explore_attempts', int, 0, 10),
    'margin_min_ratio': ('_margin_min_ratio', float, 1.0, 100.0),
    'max_caer': ('_max_caer', float, 0.0, 1.0e9),
    'verify_timeout': ('_verify_timeout', float, 1.0, 120.0),
    'total_budget': ('_total_budget', float, 5.0, 3600.0),
}


class RelocalizationRefused(RuntimeError):
    """预检没过 / 已有重定位在跑。

    继承 RuntimeError：Web 层把 RuntimeError 映射成 409（冲突），
    这样"车忙着/栈没起"这类拒绝会带着明确原因回到操作员面前。
    """


# ---------------------------------------------------------------------------
# 纯函数：角度
# ---------------------------------------------------------------------------

def normalize_angle(angle):
    """归一化到 [-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_difference(a, b):
    """a - b 归一化到 [-pi, pi]。"""
    return normalize_angle(float(a) - float(b))


def _finite(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


# ---------------------------------------------------------------------------
# 扫描样本 / 合并扫描
# ---------------------------------------------------------------------------

@dataclass
class ScanSample:
    """一帧激光 + 该帧时刻机器人在同一坐标系下的位姿。

    `angle_max` 是按光束数与角增量**推导**出来的（不是字段）：ROS 侧的搜索客户端
    只认 `angle_min/angle_max/angle_increment/ranges/...` 这几个属性，有了它，
    "最新单帧"可以原样当成一个扫描发布出去（与 `MergedScan` 鸭子类型一致），
    不需要在 ROS 侧再写一遍转换。
    """

    yaw: float
    ranges: list
    angle_min: float
    angle_increment: float
    range_min: float = 0.0
    range_max: float = 0.0
    x: float = 0.0
    y: float = 0.0
    frame_id: str = ''
    pose_source: str = ''

    @property
    def angle_max(self):
        """最后一束的角度（驱动声明的量程按 beams-1 步进）。"""
        return float(self.angle_min) + max(0, len(self.ranges) - 1) * float(
            self.angle_increment)

    def to_dict(self):
        """给状态/日志用的摘要（不带整条 ranges）。"""
        return {
            'frame_id': self.frame_id,
            'beams': len(self.ranges),
            'angle_min': self.angle_min,
            'angle_max': self.angle_max,
            'range_min': self.range_min,
            'range_max': self.range_max,
            'pose_source': self.pose_source,
        }


@dataclass
class MergedScan:
    """整圈合成后的扫描（机器人坐标系，整圈、以 0 为中心）。

    角度声明成 `[-pi, pi]` 的**整圈**是刻意的：CBGL 的 `check_scan()` 只按声明的
    angle_min/angle_max 判"是否以传感器朝向为中心"，声明成整圈才一定通过；
    若按"最后一束"推导，光束数少时中心会偏出它的 0.01 rad 容差。
    """

    angle_min: float
    angle_increment: float
    angle_max: float
    range_min: float
    range_max: float
    ranges: list
    frame_id: str = ''
    filled: int = 0
    total: int = 0
    samples: int = 0
    dropped: int = 0
    overlaps: int = 0
    coverage_deg: float = 0.0

    def to_dict(self):
        """给状态/日志用的摘要（不带整条 ranges）。"""
        return {
            'frame_id': self.frame_id,
            'beams': self.total,
            'filled': self.filled,
            'coverage_deg': round(self.coverage_deg, 1),
            'samples': self.samples,
            'dropped': self.dropped,
            'overlaps': self.overlaps,
            'range_min': self.range_min,
            'range_max': self.range_max,
        }


# 光束角度三角函数表缓存：同一台雷达每帧的 (angle_min, angle_increment) 都一样，
# 缓存下来可以把"合并 300 帧 × 1000 束"从几十万次三角函数降到几万次。
_TRIG_CACHE = {}
_TRIG_CACHE_LIMIT = 16


def _beam_tables(angle_min, angle_increment, count):
    key = (round(float(angle_min), 9), round(float(angle_increment), 12), int(count))
    table = _TRIG_CACHE.get(key)
    if table is None:
        cosines = [0.0] * count
        sines = [0.0] * count
        for index in range(count):
            angle = float(angle_min) + index * float(angle_increment)
            cosines[index] = math.cos(angle)
            sines[index] = math.sin(angle)
        if len(_TRIG_CACHE) >= _TRIG_CACHE_LIMIT:
            _TRIG_CACHE.clear()
        _TRIG_CACHE[key] = (cosines, sines)
        table = (cosines, sines)
    return table


def sample_from_scan(scan, pose, frame_id='', pose_source=''):
    """把 LaserScan（鸭子类型）与位姿合成一个 ScanSample；拿不到就返回 None。"""
    if scan is None or pose is None:
        return None
    ranges = getattr(scan, 'ranges', None)
    if ranges is None or len(ranges) == 0:
        return None
    yaw = _finite(pose.get('yaw'))
    if yaw is None:
        return None
    increment = _finite(getattr(scan, 'angle_increment', None))
    angle_min = _finite(getattr(scan, 'angle_min', None))
    if increment is None or angle_min is None or increment == 0.0:
        return None
    return ScanSample(
        yaw=yaw,
        ranges=list(ranges),
        angle_min=angle_min,
        angle_increment=increment,
        range_min=_finite(getattr(scan, 'range_min', None)) or 0.0,
        range_max=_finite(getattr(scan, 'range_max', None)) or 0.0,
        x=_finite(pose.get('x')) or 0.0,
        y=_finite(pose.get('y')) or 0.0,
        frame_id=frame_id or str(getattr(scan, 'frame_id', '') or ''),
        pose_source=pose_source,
    )


def merge_scans(samples, reference_yaw=None, reference_x=None, reference_y=None,
                beam_count=0, range_min=0.0, range_max=0.0, frame_id='',
                max_samples=DEFAULT_MAX_SAMPLES,
                laser_offset_x=0.0, laser_offset_y=0.0):
    """把旋转期间累积的扫描合成一帧 360° 扫描（纯函数）。

    参考系是**参考姿态下的机体坐标系**（默认取最后一帧样本的姿态，也就是"车现在
    朝哪边"）：每一帧的端点先按它自己当时的姿态投到世界方向，再转到参考姿态下。
    这样转完一圈后合成出来的扫描与车当前朝向一致，CBGL 返回的位姿可以直接当
    `base_footprint` 在 map 下的位姿用。

    雷达偏移（`laser_offset_x/_y`，车体系下的固定偏移 L）
    --------------------------------------------------
    车是绕 `base_footprint` 转的，雷达不在那个点上。当帧朝向 ψ 时雷达原点在车体系
    里是 `R(ψ)·L`，所以激光系坐标 p 的端点落到

        p_base = R(ψ)·L + R(ψ)·p = R(ψ)·(L + p)

    —— **先平移再加旋转**，不是"只转不挪"。原来的实现漏掉了 L，于是每个点被抹出
    最多 |L|（本车约 0.34 m）的位移，整圈合成结果变成一圈拖影。
    默认 0.0 = 传感器就装在旋转中心（纯函数自身的几何默认，等价于旧行为）；
    本车的实测偏移由控制器（`DEFAULT_LASER_OFFSET_X/_Y`）与 ROS 参数传入。

    合并规则：
    - 非有限值（本车盲区填的就是 `inf`）、超出量程的光束一律丢弃；
    - 同一角度栅格有多帧命中时取**最近**的那条（对障碍物更保守，也避免把同一面墙
      按不同距离叠成两道）；
    - 没有回波的栅格填 `inf`（与驱动对盲区的表示一致）。

    返回 MergedScan；没有可用样本时返回 None。
    """
    samples = [sample for sample in (samples or []) if sample is not None]
    if not samples:
        return None
    if max_samples and len(samples) > max_samples:
        samples = samples[-int(max_samples):]
    last = samples[-1]
    if reference_yaw is None:
        reference_yaw = last.yaw
    if reference_x is None:
        reference_x = last.x
    if reference_y is None:
        reference_y = last.y
    return _merge_impl(samples, reference_yaw, reference_x, reference_y,
                       beam_count, range_min, range_max, frame_id,
                       laser_offset_x, laser_offset_y)


def _merge_impl(samples, reference_yaw, reference_x, reference_y, beam_count,
                range_min, range_max, frame_id,
                laser_offset_x=0.0, laser_offset_y=0.0):
    reference_yaw = float(reference_yaw)
    reference_x = float(reference_x)
    reference_y = float(reference_y)
    offset_x = float(laser_offset_x or 0.0)
    offset_y = float(laser_offset_y or 0.0)
    total = int(beam_count) if beam_count and int(beam_count) > 0 else max(
        len(sample.ranges) for sample in samples)
    total = max(MERGE_MIN_BEAMS, min(MERGE_MAX_BEAMS, total))
    increment = 2.0 * math.pi / total
    angle_min = -math.pi
    ranges = [float('inf')] * total
    filled = 0
    dropped = 0
    overlaps = 0
    cos_reference = math.cos(-reference_yaw)
    sin_reference = math.sin(-reference_yaw)
    # 输出坐标系 = 参考时刻的**雷达**坐标系（不是车体原点）：
    # 单帧扫描本来就是雷达系，CBGL 按雷达系理解输入；合并若留在车体系，
    # 会整体偏一个 |L|（实测约 0.34 m）。
    laser_reference_x = (reference_x + offset_x * math.cos(reference_yaw)
                         - offset_y * math.sin(reference_yaw))
    laser_reference_y = (reference_y + offset_x * math.sin(reference_yaw)
                         + offset_y * math.cos(reference_yaw))
    for sample in samples:
        sample_min = max(float(range_min or 0.0), float(sample.range_min or 0.0))
        sample_max = float(sample.range_max or 0.0)
        if range_max and float(range_max) > 0.0:
            sample_max = (min(sample_max, float(range_max))
                          if sample_max > 0.0 else float(range_max))
        increment_in = float(sample.angle_increment)
        if not math.isfinite(increment_in) or increment_in == 0.0:
            dropped += len(sample.ranges)
            continue
        cosines, sines = _beam_tables(sample.angle_min, increment_in,
                                      len(sample.ranges))
        cos_yaw = math.cos(float(sample.yaw))
        sin_yaw = math.sin(float(sample.yaw))
        # 雷达偏移 L 在同一帧里是常量：先把 R(ψ)·L 算出来，逐点再加上去
        shift_x = offset_x * cos_yaw - offset_y * sin_yaw
        shift_y = offset_x * sin_yaw + offset_y * cos_yaw
        for index, raw in enumerate(sample.ranges):
            distance = _finite(raw)
            if distance is None or distance < sample_min or (
                    sample_max > 0.0 and distance > sample_max):
                dropped += 1
                continue
            # 激光系的点先加上偏移 L（= 先平移到车体原点），再按当帧朝向旋转：
            #   p_base = R(ψ)·(L + p)
            # 旧的实现只做 R(ψ)·p，漏了 L，于是整圈合成被抹成 ±|L| 的拖影。
            beam_x = distance * cosines[index]
            beam_y = distance * sines[index]
            # 端点先投到世界方向，再转到参考姿态的机体坐标系
            world_x = float(sample.x) + shift_x + cos_yaw * beam_x - sin_yaw * beam_y
            world_y = float(sample.y) + shift_y + sin_yaw * beam_x + cos_yaw * beam_y
            delta_x = world_x - laser_reference_x
            delta_y = world_y - laser_reference_y
            local_x = cos_reference * delta_x - sin_reference * delta_y
            local_y = sin_reference * delta_x + cos_reference * delta_y
            local_distance = math.hypot(local_x, local_y)
            local_angle = math.atan2(local_y, local_x)
            slot = int(round((local_angle - angle_min) / increment)) % total
            if local_distance < ranges[slot]:
                if ranges[slot] == float('inf'):
                    filled += 1
                else:
                    overlaps += 1
                ranges[slot] = local_distance
            else:
                overlaps += 1
    # 实际用到的量程范围：报给上游/日志，避免"合并后量程"与源不一致时看不出来
    low = max([float(range_min or 0.0)] + [float(s.range_min or 0.0) for s in samples])
    high = min([float(s.range_max or 0.0) for s in samples if float(s.range_max or 0.0) > 0.0]
               or [0.0])
    if range_max and float(range_max) > 0.0:
        high = min(high, float(range_max)) if high > 0.0 else float(range_max)
    return MergedScan(
        angle_min=angle_min,
        angle_increment=increment,
        angle_max=angle_min + 2.0 * math.pi,
        range_min=low,
        range_max=high,
        ranges=ranges,
        frame_id=str(frame_id or ''),
        filled=filled,
        total=total,
        samples=len(samples),
        dropped=dropped,
        overlaps=overlaps,
        coverage_deg=360.0 * filled / total,
    )


class ScanAccumulator(object):
    """旋转期间累积扫描；`merge()` 时按参考姿态合成整圈扫描。"""

    def __init__(self, max_samples=DEFAULT_MAX_SAMPLES, beam_count=DEFAULT_MERGE_BEAMS,
                 range_min=0.0, range_max=DEFAULT_MAX_RANGE, frame_id='',
                 laser_offset_x=0.0, laser_offset_y=0.0):
        self._max_samples = int(max_samples)
        self._beam_count = int(beam_count)
        self._range_min = float(range_min or 0.0)
        self._range_max = float(range_max or 0.0)
        self._frame_id = str(frame_id or '')
        # 雷达相对旋转中心（base_footprint）的固定偏移，见 merge_scans
        self._laser_offset_x = float(laser_offset_x or 0.0)
        self._laser_offset_y = float(laser_offset_y or 0.0)
        self._samples = []

    def clear(self):
        self._samples = []

    def add(self, sample):
        if sample is None:
            return False
        self._samples.append(sample)
        if self._max_samples and len(self._samples) > self._max_samples:
            del self._samples[:len(self._samples) - self._max_samples]
        return True

    def count(self):
        return len(self._samples)

    def samples(self):
        """全部样本（诊断转储用，返回副本）。"""
        return list(self._samples)

    def latest(self):
        """最新一帧样本（整圈融合之前的**一次真实测量**），没有则 None。

        SEARCH 用它作为"单帧输入"：不做任何合并/插值，就是旋转扫过时最后收到的那帧。
        """
        return self._samples[-1] if self._samples else None

    def merge(self, reference_yaw, reference_x=0.0, reference_y=0.0):
        return merge_scans(
            self._samples,
            reference_yaw=reference_yaw,
            reference_x=reference_x,
            reference_y=reference_y,
            beam_count=self._beam_count,
            range_min=self._range_min,
            range_max=self._range_max,
            frame_id=self._frame_id,
            max_samples=self._max_samples,
            laser_offset_x=self._laser_offset_x,
            laser_offset_y=self._laser_offset_y,
        )


# ---------------------------------------------------------------------------
# 搜索后端结果：解析 + 归一化
# ---------------------------------------------------------------------------

_TRIGGER_RE = re.compile(
    r'x\s*(?P<x>[-+]?\d+(?:\.\d+)?)\s*,\s*'
    r'y\s*(?P<y>[-+]?\d+(?:\.\d+)?)\s*,\s*'
    r'yaw\s*(?P<yaw>[-+]?\d+(?:\.\d+)?)\s*deg\s*,\s*'
    r'caer\s*(?P<caer>[-+]?\d+(?:\.\d+)?)'
    r'(?:\s*,\s*(?P<candidates>\d+)\s+candidates?\s+in\s+'
    r'(?P<clusters>\d+)\s+clusters?)?'
    r'(?:\s*,\s*(?P<ms>[-+]?\d+(?:\.\d+)?)\s*ms)?',
    re.IGNORECASE)


def parse_trigger_message(text):
    """从 `std_srvs/Trigger` 的 message 里抠出位姿与分数（纯函数）。

    节点返回的字符串形如：
        "sift only (do_fsm false): best hypothesis by CAER (x 12.209, y 6.721,
         yaw -27.985 deg, caer 311.738, 10 candidates in 7 clusters, 1110 ms)"

    失败时（"no usable scan received yet" / "map not received yet"）返回
    `{'ok': False, 'message': <原文>}` —— 调用方据此报出明确原因。
    """
    text = str(text or '')
    match = _TRIGGER_RE.search(text)
    if match is None:
        return {'ok': False, 'message': text.strip() or '搜索后端未返回可用结果',
                'source': 'trigger'}
    groups = match.groupdict()

    def _number(name):
        return _finite(groups.get(name))

    def _count(name):
        value = groups.get(name)
        return int(value) if value is not None else None

    return {
        'ok': True,
        'source': 'trigger',
        'x': _number('x'),
        'y': _number('y'),
        'yaw_deg': _number('yaw'),
        'caer': _number('caer'),
        'refined': None,
        'elapsed_ms': _number('ms'),
        'hypotheses': None,
        'candidates': [],
        'clusters': [],
        'candidate_count': _count('candidates'),
        'cluster_count': _count('clusters'),
        'message': text.strip(),
    }


def normalize_candidates_payload(payload):
    """把 `/candidates` 的 JSON 归一化成与 `parse_trigger_message` 相同的形状。

    话题 schema（另一个 agent 正在加）：
        {"ok": true, "x":.., "y":.., "yaw":..(度), "caer":.., "refined":..,
         "elapsed_ms":.., "hypotheses":..,
         "candidates": [{"rank":0,"cluster":0,"x":..,"y":..,"yaw":..,"caer":..}, ...],
         "clusters":   [{"id":0,"size":4,"x":..,"y":..,"yaw":..,"best_caer":..}, ...]}
    """
    if not isinstance(payload, dict):
        return None
    if not payload.get('ok'):
        return {
            'ok': False,
            'source': 'candidates',
            'message': str(payload.get('error') or payload.get('message')
                           or '搜索后端返回 ok=false'),
        }
    candidates = []
    for item in payload.get('candidates') or []:
        if not isinstance(item, dict):
            continue
        candidates.append({
            'rank': item.get('rank'),
            'cluster': item.get('cluster'),
            'x': _finite(item.get('x')),
            'y': _finite(item.get('y')),
            'yaw_deg': _finite(item.get('yaw')),
            'caer': _finite(item.get('caer')),
        })
    clusters = []
    for item in payload.get('clusters') or []:
        if not isinstance(item, dict):
            continue
        best = _finite(item.get('best_caer'))
        if best is None:
            best = _finite(item.get('caer'))
        clusters.append({
            'id': item.get('id'),
            'size': item.get('size'),
            'x': _finite(item.get('x')),
            'y': _finite(item.get('y')),
            'yaw_deg': _finite(item.get('yaw')),
            'best_caer': best,
        })
    return {
        'ok': True,
        'source': 'candidates',
        'x': _finite(payload.get('x')),
        'y': _finite(payload.get('y')),
        'yaw_deg': _finite(payload.get('yaw')),
        'caer': _finite(payload.get('caer')),
        'refined': bool(payload.get('refined')) if payload.get('refined') is not None else None,
        'elapsed_ms': _finite(payload.get('elapsed_ms')),
        'hypotheses': payload.get('hypotheses'),
        'candidates': candidates,
        'clusters': clusters,
        'candidate_count': len(candidates),
        'cluster_count': len(clusters),
        'message': str(payload.get('message') or ''),
    }


def parse_candidates_json(text):
    """解析 `/candidates` 的 `std_msgs/String` 内容；坏 JSON 返回 None。"""
    try:
        payload = json.loads(text)
    except (TypeError, ValueError):
        return None
    return normalize_candidates_payload(payload)


def choose_search_result(trigger, candidates, wait_expired):
    """在"Trigger 响应"和"候选话题报文"之间挑一个（纯函数）。

    为什么需要它：服务是阻塞的（1~4 秒），而候选话题是**另发**的一条消息，
    DDS 不保证它先于服务响应到达；反过来，搜索失败时后端**根本不会**发候选消息
    （实测）。所以规则是：

    - 有本轮候选报文 → 用它（只有它带簇结构，才能算 CAER 断层）；
    - 没有候选报文，且服务成功、等待窗口还没用完 → 再等一轮（pending）；
    - 等待窗口用完，或服务本身失败 → 用 Trigger 字符串（失败时它带原因）。

    返回 (result, pending)：pending=True 表示"还没有结论，下一轮再问"。
    """
    if candidates is not None:
        return candidates, False
    if trigger is None:
        return None, True
    if trigger.get('ok') and not wait_expired:
        return None, True
    return trigger, False


# ---------------------------------------------------------------------------
# 判唯一性
# ---------------------------------------------------------------------------

def pose_in_free_space(grid, x, y, clearance_m=DEFAULT_POSE_CLEARANCE_M):
    """位姿是否落在地图的自由空间里（与定位体检的硬判据同一套规则）。

    返回 (ok, reason)。grid 为 None 时返回 (False, '没有地图栅格')。
    """
    if grid is None:
        return False, '拿不到地图栅格，无法校验位姿'
    try:
        cell = grid.cell_of(x, y)
    except Exception as error:                      # 地图对象不可用
        return False, '地图栅格不可用: %s' % error
    if cell is None:
        return False, '位姿落在地图范围外'
    radius = max(1, int(math.ceil(float(clearance_m) / float(grid.resolution))))
    if grid.occupied_within(cell[0], cell[1], radius):
        return False, '位姿周围 %.2f m 内有障碍物' % float(clearance_m)
    return True, ''


def _cluster_spread(members):
    """候选簇的离散度（最大两两距离 / 最大两两朝向差，度）。"""
    if not members:
        return None, None
    spread_m = 0.0
    spread_deg = 0.0
    points = [(item.get('x'), item.get('y'), item.get('yaw_deg')) for item in members]
    for index, first in enumerate(points):
        for second in points[index + 1:]:
            if None not in (first[0], first[1], second[0], second[1]):
                spread_m = max(spread_m, math.hypot(first[0] - second[0],
                                                    first[1] - second[1]))
            if first[2] is not None and second[2] is not None:
                spread_deg = max(spread_deg, abs(math.degrees(
                    angle_difference(math.radians(first[2]),
                                     math.radians(second[2])))))
    return spread_m, spread_deg


def evaluate_candidates(result, grid=None,
                        margin_min_ratio=DEFAULT_MARGIN_MIN_RATIO,
                        max_caer=DEFAULT_MAX_CAER,
                        min_cluster_size=DEFAULT_MIN_CLUSTER_SIZE,
                        max_cluster_spread_m=DEFAULT_MAX_CLUSTER_SPREAD_M,
                        max_cluster_spread_deg=DEFAULT_MAX_CLUSTER_SPREAD_DEG,
                        pose_clearance_m=DEFAULT_POSE_CLEARANCE_M,
                        require_free_space=DEFAULT_REQUIRE_FREE_SPACE):
    """判"这个位姿敢不敢交出去"（纯函数）。

    闸门（全部通过才 accepted）：
      1. 位姿是有限值；
      2. 位姿在地图自由空间内（`require_free_space`）；
      3. 绝对闸门：`caer <= max_caer`（`max_caer=0` 关闭）；
      4. 断层闸门：`次佳簇 best_caer / 最佳簇 best_caer >= margin_min_ratio`
         （只有一个候选簇时没有"次佳"，视为无竞争，记 margin=None 放行）；
      5. 最佳簇成员数 >= `min_cluster_size`；
      6. 最佳簇离散度 <= 上限（成员都在同一盆地才叫"簇"）。

    返回 dict，含 accepted / reason / margin / 各项闸门明细（界面与日志直接用）。
    """
    gates = []

    def gate(name, ok, detail=''):
        gates.append({'name': name, 'ok': bool(ok), 'detail': detail})
        return bool(ok)

    decision = {
        'accepted': False,
        'reason': '',
        'x': None, 'y': None, 'yaw': None, 'yaw_deg': None,
        'caer': None, 'margin': None, 'best_caer': None, 'next_caer': None,
        'cluster_count': 0, 'best_cluster_size': None,
        'spread_m': None, 'spread_deg': None,
        'in_free_space': None, 'free_space_reason': '',
        'pose_source': None,
        'gates': gates,
    }
    if not isinstance(result, dict) or not result.get('ok'):
        decision['reason'] = '搜索后端没有给出结果'
        gate('result', False, decision['reason'])
        return decision

    decision['pose_source'] = result.get('source')
    x = _finite(result.get('x'))
    y = _finite(result.get('y'))
    yaw_deg = _finite(result.get('yaw_deg'))
    caer = _finite(result.get('caer'))
    decision['x'] = x
    decision['y'] = y
    decision['yaw_deg'] = yaw_deg
    decision['yaw'] = normalize_angle(math.radians(yaw_deg)) if yaw_deg is not None else None
    decision['caer'] = caer
    if not gate('pose_finite', x is not None and y is not None and yaw_deg is not None,
                '位姿不是有限值'):
        decision['reason'] = '搜索返回的位姿不是有限值'
        return decision

    if require_free_space:
        ok, reason = pose_in_free_space(grid, x, y, pose_clearance_m)
        decision['in_free_space'] = ok
        decision['free_space_reason'] = reason
        if not gate('free_space', ok, reason or '位姿在地图自由空间内'):
            decision['reason'] = '位姿不在自由空间: ' + reason
            return decision

    if caer is None:
        if not gate('caer', False, '搜索没有返回 CAER 分数'):
            decision['reason'] = '搜索没有返回 CAER 分数，无法判唯一性'
            return decision
    elif max_caer and float(max_caer) > 0.0 and caer > float(max_caer):
        if not gate('caer', False, 'CAER %.1f > 上限 %.1f' % (caer, float(max_caer))):
            decision['reason'] = ('CAER %.1f 超过上限 %.1f（越低越好：实测好答案 269~312、'
                                  '坏答案 684~715）' % (caer, float(max_caer)))
            return decision
    else:
        gate('caer', True, 'CAER %.1f' % caer)

    clusters = [item for item in (result.get('clusters') or [])
                if _finite(item.get('best_caer')) is not None]
    clusters.sort(key=lambda item: item['best_caer'])
    decision['cluster_count'] = len(clusters)
    if clusters:
        decision['best_caer'] = clusters[0]['best_caer']
        if len(clusters) > 1:
            decision['next_caer'] = clusters[1]['best_caer']
            best = float(clusters[0]['best_caer'])
            following = float(clusters[1]['best_caer'])
            if best <= 0.0:
                margin = float('inf')
            else:
                margin = following / best
            decision['margin'] = margin
            if not gate('margin', margin >= float(margin_min_ratio),
                        '分离度 %.2f（次佳 %.1f / 最佳 %.1f，下限 %.2f）'
                        % (margin, following, best, float(margin_min_ratio))):
                decision['reason'] = ('候选簇分离度不足：次佳簇 CAER %.1f / 最佳簇 %.1f '
                                      '= %.2f 倍，低于 %.2f 倍 —— 位姿可能落在错误的盆地'
                                      % (following, best, margin, float(margin_min_ratio)))
                return decision
        else:
            gate('margin', True, '只有一个候选簇，无竞争盆地（不计算分离度）')

        best_cluster = clusters[0]
        size = best_cluster.get('size')
        decision['best_cluster_size'] = size
        if size is not None and int(size) < int(min_cluster_size):
            if not gate('cluster_size', False,
                        '最佳簇只有 %s 个候选，少于 %d 个' % (size, int(min_cluster_size))):
                decision['reason'] = ('最佳候选簇只有 %s 个候选，少于下限 %d'
                                      % (size, int(min_cluster_size)))
                return decision
        else:
            gate('cluster_size', True, '最佳簇 %s 个候选' % size)

        members = [item for item in (result.get('candidates') or [])
                   if item.get('cluster') == best_cluster.get('id')]
        spread_m, spread_deg = _cluster_spread(members)
        decision['spread_m'] = spread_m
        decision['spread_deg'] = spread_deg
        if spread_m is None:
            gate('cluster_spread', True, '候选话题没有给出簇成员，跳过离散度检查')
        else:
            ok = (spread_m <= float(max_cluster_spread_m)
                  and spread_deg <= float(max_cluster_spread_deg))
            if not gate('cluster_spread', ok,
                        '离散度 %.2f m / %.1f°（上限 %.2f m / %.1f°）'
                        % (spread_m, spread_deg, float(max_cluster_spread_m),
                           float(max_cluster_spread_deg))):
                decision['reason'] = ('最佳候选簇太散（%.2f m / %.1f°），不是一个盆地'
                                      % (spread_m, spread_deg))
                return decision
    else:
        # 候选话题缺席：只有 Trigger 字符串，簇结构未知，只能靠绝对闸门兜底
        gate('margin', True, '没有候选簇数据（话题 /candidates 缺席），只用 CAER 绝对闸门')

    decision['accepted'] = True
    decision['reason'] = '通过全部闸门'
    return decision


# ---------------------------------------------------------------------------
# 多个搜索输入之间挑一个（纯函数）
# ---------------------------------------------------------------------------

def _score(value):
    return '未知' if value is None else '%.1f' % float(value)


def search_attempt_rank(attempt):
    """一次搜索答案的排序键（**越小越好**，纯函数）。

    选择规则（与 2026-10-20 现场结论一致）：
      1. **过了闸门（accepted）的优先**于没过的 —— 位姿可不可信比分数漂亮更重要；
      2. 两个都过闸门时，**分离度（次佳簇 CAER / 最佳簇 CAER）大的优先**：那才是
         置信度信号（断层越深，位姿越不可能落在错误的盆地）；给不出分离度的
         （只有一个候选簇，或候选话题缺席只有 Trigger 字符串）排在能给出分离度
         的**后面** —— 未知不等于最好；
      3. 分离度相同或都给不出时，**CAER 低的优先**（越低越好）；
      4. 都没过闸门时反过来看"错得少"：**CAER 低的优先**，其次才是分离度。

    attempt 需要含 accepted / caer / margin 三个键（见 `evaluate_candidates` 的输出）。
    """
    accepted = bool(attempt.get('accepted'))
    margin = _finite(attempt.get('margin'))
    caer = _finite(attempt.get('caer'))
    if accepted:
        return (0,
                0 if margin is not None else 1,
                -margin if margin is not None else float('inf'),
                caer if caer is not None else float('inf'))
    return (1,
            0 if caer is not None else 1,
            caer if caer is not None else float('inf'),
            -margin if margin is not None else float('inf'))


def choose_search_attempt(attempts):
    """按 `search_attempt_rank` 排好序（纯函数）；第一个就是胜出的那个。

    稳定排序：完全并列（两个 accepted、分离度与 CAER 都一样）时**先试的输入胜出**
    —— 也就是单帧先于整圈合并（见控制器里"为什么单帧先问"）。
    空输入返回空列表，调用方自己决定怎么报。
    """
    items = [item for item in (attempts or []) if isinstance(item, dict)]
    return sorted(items, key=search_attempt_rank)


# ---------------------------------------------------------------------------
# 状态机
# ---------------------------------------------------------------------------

class RelocalizationController(object):
    """全局重定位状态机（ROS 无关）。

    注入接口（全部可选，缺省即"这一步做不了"，会明确失败而不是瞎猜）：

    - ``precheck()``            返回 None 表示可以开始；返回字符串 = 拒绝原因（中文）
    - ``rotate_start(rate)``    开始以 rate rad/s 原地旋转（连续发布，直到 stop）
    - ``drive_start(speed)``    开始以 speed m/s 直行
    - ``stop_motion()``         立刻停车（旋转/直行都停）——**所有失败路径都会调用**
    - ``measured_pose()``       返回 {'x','y','yaw'}（yaw 弧度）或 None
    - ``scan_provider()``       返回最新 LaserScan（鸭子类型），或 (scan, pose) 二元组
    - ``search``                搜索后端对象：publish_scan(merged) / start() / poll()
    - ``pose_publisher(x,y,yaw)`` 把小协方差位姿发到 /initialpose
    - ``health()``              读定位体检（`LocalizationMonitor.status()` 的形状）
    - ``map_grid()``            返回地图栅格视图（MapGrid 形状），用于自由空间校验
    - ``clock()``               单调时钟（秒），测试可注入假时钟
    """

    def __init__(self, clock=None, precheck=None, rotate_start=None, drive_start=None,
                 stop_motion=None, measured_pose=None, scan_provider=None, search=None,
                 pose_publisher=None, health=None, map_grid=None, logger=None,
                 rotation_rate=DEFAULT_ROTATION_RATE,
                 rotation_target_deg=DEFAULT_ROTATION_TARGET_DEG,
                 rotation_timeout=DEFAULT_ROTATION_TIMEOUT,
                 rotation_settle=DEFAULT_ROTATION_SETTLE,
                 pose_timeout=DEFAULT_POSE_TIMEOUT,
                 scan_timeout=DEFAULT_SCAN_TIMEOUT,
                 max_yaw_jumps=DEFAULT_MAX_YAW_JUMPS,
                 search_timeout=DEFAULT_SEARCH_TIMEOUT,
                 search_publish_settle=DEFAULT_SEARCH_PUBLISH_SETTLE,
                 search_single_frame=DEFAULT_SEARCH_SINGLE_FRAME,
                 explore_distance=DEFAULT_EXPLORE_DISTANCE,
                 explore_speed=DEFAULT_EXPLORE_SPEED,
                 explore_timeout=DEFAULT_EXPLORE_TIMEOUT,
                 explore_min_progress=DEFAULT_EXPLORE_MIN_PROGRESS,
                 max_explore_attempts=DEFAULT_MAX_EXPLORE_ATTEMPTS,
                 margin_min_ratio=DEFAULT_MARGIN_MIN_RATIO,
                 max_caer=DEFAULT_MAX_CAER,
                 min_cluster_size=DEFAULT_MIN_CLUSTER_SIZE,
                 max_cluster_spread_m=DEFAULT_MAX_CLUSTER_SPREAD_M,
                 max_cluster_spread_deg=DEFAULT_MAX_CLUSTER_SPREAD_DEG,
                 pose_clearance_m=DEFAULT_POSE_CLEARANCE_M,
                 require_free_space=DEFAULT_REQUIRE_FREE_SPACE,
                 verify_timeout=DEFAULT_VERIFY_TIMEOUT,
                 verify_min_updates=DEFAULT_VERIFY_MIN_UPDATES,
                 candidate_check=False,
                 candidate_median_max=DEFAULT_CANDIDATE_MEDIAN_MAX_M,
                 candidate_accept_median=0.12,
                 candidate_accept_hit_ratio=0.5,
                 dump_dir='',
                 map_pose=None,
                 handoff_settle=DEFAULT_HANDOFF_SETTLE,
                 total_budget=DEFAULT_TOTAL_BUDGET,
                 merge_beams=DEFAULT_MERGE_BEAMS,
                 min_merged_bins=DEFAULT_MIN_MERGED_BINS,
                 max_range=DEFAULT_MAX_RANGE,
                 scan_frame='base_footprint',
                 max_samples=DEFAULT_MAX_SAMPLES,
                 laser_offset_x=DEFAULT_LASER_OFFSET_X,
                 laser_offset_y=DEFAULT_LASER_OFFSET_Y,
                 history_limit=DEFAULT_HISTORY_LIMIT):
        self._clock = clock or time.monotonic
        self._precheck = precheck
        self._rotate_start = rotate_start
        self._drive_start = drive_start
        self._stop_motion = stop_motion
        self._measured_pose = measured_pose
        self._scan_provider = scan_provider
        self._search = search
        self._pose_publisher = pose_publisher
        self._health = health
        self._map_grid = map_grid
        self._logger = logger

        self._rotation_rate = float(rotation_rate)
        self._rotation_target_deg = float(rotation_target_deg)
        self._rotation_timeout = float(rotation_timeout)
        self._rotation_settle = float(rotation_settle)
        self._pose_timeout = float(pose_timeout)
        self._scan_timeout = float(scan_timeout)
        self._max_yaw_jumps = int(max_yaw_jumps)
        self._search_timeout = float(search_timeout)
        self._search_publish_settle = float(search_publish_settle)
        # True = 一轮 SEARCH 问两次（最新单帧 + 整圈合并），False = 只问整圈合并（旧行为）
        self._search_single_frame = bool(search_single_frame)
        self._explore_distance = float(explore_distance)
        self._explore_speed = float(explore_speed)
        self._explore_timeout = float(explore_timeout)
        self._explore_min_progress = float(explore_min_progress)
        self._max_explore_attempts = int(max_explore_attempts)
        self._margin_min_ratio = float(margin_min_ratio)
        self._max_caer = float(max_caer)
        self._min_cluster_size = int(min_cluster_size)
        self._max_cluster_spread_m = float(max_cluster_spread_m)
        self._max_cluster_spread_deg = float(max_cluster_spread_deg)
        self._pose_clearance_m = float(pose_clearance_m)
        self._require_free_space = bool(require_free_space)
        self._verify_timeout = float(verify_timeout)
        self._candidate_check = bool(candidate_check)
        self._candidate_median_max = float(candidate_median_max)
        self._candidate_accept_median = float(candidate_accept_median)
        self._candidate_accept_hit_ratio = float(candidate_accept_hit_ratio)
        self._dump_dir = str(dump_dir or '')
        self._map_pose = map_pose
        self._verify_min_updates = int(verify_min_updates)
        self._handoff_settle = float(handoff_settle)
        self._total_budget = float(total_budget)
        self._merge_beams = int(merge_beams)
        self._min_merged_bins = int(min_merged_bins)
        self._max_range = float(max_range or 0.0)
        # 记录构造时的默认值：overrides 只对**本次** start() 有效。
        # 2026-10-20 在车上实测到 overrides 跨运行泄漏：一次测试传入
        # {"max_explore_attempts": 0} 之后，该值被 setattr 写进实例且再不复位，
        # 于是后续所有运行的"探索重试"被永久关闭 —— 日志里每次都写
        # "唯一性不足且探索次数已用尽（0 次）"，看起来像默认值就是 0，
        # 实际上 DEFAULT_MAX_EXPLORE_ATTEMPTS 是 2，是泄漏把它盖掉了。
        self._override_defaults = {
            _key: getattr(self, _spec[0]) for _key, _spec in OVERRIDABLE.items()}
        self._scan_frame = str(scan_frame or '')
        self._max_samples = int(max_samples)
        # 雷达相对旋转中心的固定偏移（车体系）：整圈合并要先把点平移到旋转中心
        self._laser_offset_x = float(laser_offset_x or 0.0)
        self._laser_offset_y = float(laser_offset_y or 0.0)
        self._history_limit = int(history_limit)

        self._lock = threading.RLock()
        self._state = STATE_IDLE
        self._state_at = None
        self._history = []
        self._started_at = None
        self._deadline = None
        self._message = '等待显式触发'
        self._refusal = ''
        self._result = None
        self._accumulator = ScanAccumulator(
            max_samples=self._max_samples, beam_count=self._merge_beams,
            range_max=self._max_range, frame_id=self._scan_frame,
            laser_offset_x=self._laser_offset_x,
            laser_offset_y=self._laser_offset_y)
        self._reset_run_state()

    # ---------------- 内部工具 ----------------

    def _log(self, message, warning=False):
        if self._logger is None:
            return
        try:
            if warning:
                self._logger.warning(message)
            else:
                self._logger.info(message)
        except Exception:
            pass

    def _now(self):
        return self._clock()

    def _reset_run_state(self):
        self._rotation_started_at = None
        self._rotation_covered = 0.0
        self._rotation_samples = 0
        self._rotation_stop_at = None
        self._rotate_commanded = False
        self._last_pose = None
        self._last_pose_at = None
        self._last_scan_object = None
        self._last_scan_at = None
        self._yaw_jumps = 0
        self._pose_source = ''
        self._merged = None
        # 搜索计数口径（两者含义不同，别混着用）：
        #   _search_visits = 走过几轮 SEARCH（一轮 = 一次整圈之后的那次搜索，
        #                    与 explores 对称：轮数 = 1 + 探索次数）；
        #   _search_calls  = 实际调用搜索后端几次（单帧输入打开时每轮 2 次）。
        self._search_visits = 0
        self._search_calls = 0
        # 本轮要问的输入 [(输入标识, 扫描载荷), ...]，以及问到第几个了
        self._search_inputs = []
        self._search_input_index = 0
        # 本轮每个输入的答案（DECIDE 用同一套闸门评它们，再挑一个）
        self._search_attempts = []
        # 胜出的输入（'single' / 'merged'）；还没判定时为 None
        self._search_mode = None
        self._explores = 0
        self._search_result = None
        self._searches_detail = []
        self._search_publish_at = None
        self._search_started_at = None
        self._decision = None
        self._accepted = None
        self._explore_started = False
        self._explore_started_at = None
        self._explore_origin = None
        self._handoff_published = False
        self._handoff_at = None
        self._handoff_health_updates = None
        self._verify_deadline = None
        self._last_health = {}

    def _set_state(self, state, message=''):
        now = self._now()
        self._state = state
        self._state_at = now
        self._message = message or STATE_LABELS.get(state, state)
        self._history.append((state, now, self._message))
        if len(self._history) > self._history_limit:
            del self._history[:len(self._history) - self._history_limit]
        self._log('全局重定位: %s（%s）' % (self._message, state))

    def _safe_stop(self):
        """停车。任何失败/结束路径都必须走到这里，且自己不能再抛异常。"""
        try:
            if self._stop_motion is not None:
                self._stop_motion()
        except Exception as error:                      # 停车失败只能记日志，不能再抛
            self._log('全局重定位停车失败: %s' % error, warning=True)

    def _measured_pose_safe(self):
        if self._measured_pose is None:
            return None
        try:
            pose = self._measured_pose()
        except Exception as error:
            self._log('读取实测位姿失败: %s' % error, warning=True)
            return None
        if not isinstance(pose, dict):
            return None
        yaw = _finite(pose.get('yaw'))
        if yaw is None:
            return None
        return {
            'x': _finite(pose.get('x')) or 0.0,
            'y': _finite(pose.get('y')) or 0.0,
            'yaw': yaw,
            'source': str(pose.get('source') or pose.get('frame') or ''),
        }

    def _scan_sample(self, pose):
        """取一帧**新的**激光样本。

        同一帧被反复拿到（雷达停摆/回调不再触发）时必须识别出来：把同一帧按不同
        朝向叠 N 次，合成出来的"整圈"是假的。ROS 侧每收到一帧就是一个新对象，
        所以用对象标识判重最直接。
        """
        if self._scan_provider is None:
            return None
        try:
            raw = self._scan_provider()
        except Exception as error:
            self._log('读取激光失败: %s' % error, warning=True)
            return None
        if raw is None:
            return None
        sample_pose = pose
        scan = raw
        if isinstance(raw, tuple):
            scan = raw[0]
            if len(raw) > 1 and isinstance(raw[1], dict):
                candidate = self._measured_pose_safe_from(raw[1])
                if candidate is not None:
                    sample_pose = candidate
        if scan is None or scan is self._last_scan_object:
            return None
        sample = sample_from_scan(scan, sample_pose, frame_id=self._scan_frame,
                                 pose_source=sample_pose.get('source', ''))
        if sample is not None:
            self._last_scan_object = scan
        return sample

    @staticmethod
    def _measured_pose_safe_from(pose):
        yaw = _finite(pose.get('yaw'))
        if yaw is None:
            return None
        return {
            'x': _finite(pose.get('x')) or 0.0,
            'y': _finite(pose.get('y')) or 0.0,
            'yaw': yaw,
            'source': str(pose.get('source') or ''),
        }

    def _health_safe(self):
        if self._health is None:
            return {}
        try:
            status = self._health()
        except Exception as error:
            self._log('读取定位体检失败: %s' % error, warning=True)
            return {}
        return dict(status) if isinstance(status, dict) else {}

    def _grid_safe(self):
        if self._map_grid is None:
            return None
        try:
            return self._map_grid()
        except Exception as error:
            self._log('读取地图栅格失败: %s' % error, warning=True)
            return None

    def _finish(self, state, reason, final_state, stop=True):
        # stop=False 只用于"预检拒绝"：那时车根本没动过，也不该去写 cmd_vel
        # （否则会在别人（Nav2）的控制话题上多发几帧 0 速度）
        if stop:
            self._safe_stop()
        self._set_state(state, reason)
        self._result = self._build_result(final_state, reason)
        self._log('全局重定位结束: %s（%s）' % (final_state, reason),
                  warning=(final_state != FINAL_DONE))

    def _fail(self, reason):
        if self._state not in ACTIVE_STATES:
            return
        self._finish(STATE_FAILED, reason, FINAL_FAILED)

    def _build_result(self, final_state, reason):
        now = self._now()
        pose = self._accepted
        return {
            'ok': final_state == FINAL_DONE,
            'final_state': final_state,
            'reason': reason,
            'pose': deepcopy(pose),
            'x': pose['x'] if pose else None,
            'y': pose['y'] if pose else None,
            'yaw': pose['yaw'] if pose else None,
            'yaw_deg': math.degrees(pose['yaw']) if pose else None,
            'caer': (self._decision or {}).get('caer'),
            'margin': (self._decision or {}).get('margin'),
            # 胜出的输入：'single'（最新单帧）/ 'merged'（整圈合并）
            'search_mode': self._search_mode,
            # searches = 搜索**轮次**（= 1 + explores）；search_calls = 后端**调用次数**
            'searches': self._search_visits,
            'search_visits': self._search_visits,
            'search_calls': self._search_calls,
            'explores': self._explores,
            'elapsed': None if self._started_at is None else round(now - self._started_at, 2),
            'rotation_deg': round(math.degrees(self._rotation_covered), 1),
            'rotation_samples': self._rotation_samples,
            'yaw_jumps': self._yaw_jumps,
            'merged': self._merged.to_dict() if self._merged else None,
            'decision': deepcopy(self._decision),
            'health': deepcopy(self._last_health),
            'searches_detail': deepcopy(self._searches_detail),
            'finished_at': now,
        }

    # ---------------- 对外：启动 / 中止 / 状态 ----------------

    def is_active(self):
        with self._lock:
            return self._state in ACTIVE_STATES

    def state(self):
        with self._lock:
            return self._state

    def start(self, overrides=None):
        """显式启动（唯一会动车的入口）。预检不过则抛 RelocalizationRefused。"""
        with self._lock:
            if self._state in ACTIVE_STATES:
                raise RelocalizationRefused(
                    '已有全局重定位正在进行（%s）' % STATE_LABELS.get(self._state, self._state))
            # overrides 只对本次运行有效：先恢复构造默认值，再叠加本次传入的。
            # 否则上一次调用传的 overrides 会一直生效（见 __init__ 里的实测说明）。
            self._restore_override_defaults()
            self._apply_overrides(overrides)
            now = self._now()
            self._reset_run_state()
            self._accumulator.clear()
            self._refusal = ''
            self._result = None
            self._started_at = now
            self._deadline = now + self._total_budget
            self._set_state(STATE_PRECHECK, '开始预检')
            # 注意：预检回调运行时，本机的状态**已经是 PRECHECK（活动态）**。
            # 因此预检回调里绝不能问"我现在是不是在运行"——这个问题由本方法
            # 开头的 `if self._state in ACTIVE_STATES` 守卫回答，它会给出带状态
            # 名的准确消息。2026-10-20 在车上就踩到这个：patrol_node 的预检里
            # 有一句 _relocalization_active()，于是每次 start() 都自我拒绝
            # （HTTP 409「已有全局重定位正在进行」），流程永远起不来。该判断已
            # 从节点侧删除，这里保留警告以防再次混用。
            reason = self._run_precheck()
            if reason:
                self._refusal = reason
                self._finish(STATE_IDLE, reason, FINAL_REFUSED, stop=False)
                raise RelocalizationRefused(reason)
            self._set_state(STATE_ROTATE, '预检通过，开始原地整圈')
            return self.status()

    def _run_precheck(self):
        if self._precheck is None:
            return ''
        try:
            reason = self._precheck()
        except Exception as error:
            return '预检异常: %s' % error
        if reason:
            return str(reason)
        return ''

    def _restore_override_defaults(self):
        """把可覆盖参数恢复成构造时的默认值（overrides 只对一次运行有效）。"""
        for key, value in self._override_defaults.items():
            setattr(self, OVERRIDABLE[key][0], value)

    def _apply_overrides(self, overrides):
        if not overrides:
            return
        if not isinstance(overrides, dict):
            raise ValueError('overrides 必须是 JSON 对象')
        for key, value in overrides.items():
            spec = OVERRIDABLE.get(key)
            if spec is None:
                raise ValueError('不支持的覆盖参数: %s' % key)
            attribute, caster, low, high = spec
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError('%s 必须是数字' % key)
            value = caster(value)
            if not math.isfinite(float(value)) or not low <= value <= high:
                raise ValueError('%s 超出范围 [%s, %s]' % (key, low, high))
            setattr(self, attribute, value)

    def abort(self, reason=''):
        """中止：从任何状态停车并回到 IDLE。空闲时**不碰** cmd_vel、也不覆盖结果。"""
        with self._lock:
            was_active = self._state in ACTIVE_STATES
            if not was_active:
                return self.status()
            self._safe_stop()
            self._finish(STATE_IDLE, reason or '已中止（管理员）', FINAL_ABORTED)
            return self.status()

    def tick(self):
        """推进一步；由 ROS 线程按 tick 周期调用。"""
        with self._lock:
            if self._state not in ACTIVE_STATES:
                return
            now = self._now()
            if self._deadline is not None and now > self._deadline:
                self._fail('总耗时超过 %.0f 秒（预算用尽）' % self._total_budget)
                return
            handler = {
                STATE_ROTATE: self._tick_rotate,
                STATE_SEARCH: self._tick_search,
                STATE_DECIDE: self._tick_decide,
                STATE_EXPLORE: self._tick_explore,
                STATE_HANDOFF: self._tick_handoff,
                STATE_VERIFY: self._tick_verify,
            }.get(self._state)
            if handler is None:
                return
            try:
                handler(now)
            except RelocalizationRefused as error:
                self._fail(str(error))
            except Exception as error:                  # 兜底：任何异常都停车并明确失败
                self._fail('流程内部错误: %s: %s' % (type(error).__name__, error))

    def status(self):
        with self._lock:
            return self._status_locked()

    def _status_locked(self):
        now = self._now()
        decision = self._decision or {}
        search = self._search_result or {}
        caer = decision.get('caer')
        if caer is None:
            caer = search.get('caer')
        return {
            'state': self._state,
            'label': STATE_LABELS.get(self._state, self._state),
            'active': self._state in ACTIVE_STATES,
            'message': self._message,
            'elapsed': None if self._started_at is None else round(now - self._started_at, 2),
            'budget_remaining': (None if self._deadline is None
                                 else round(max(0.0, self._deadline - now), 1)),
            'rotation_deg': round(math.degrees(self._rotation_covered), 1),
            'rotation_target_deg': self._rotation_target_deg,
            'rotation_samples': self._rotation_samples,
            'yaw_jumps': self._yaw_jumps,
            'pose_source': self._pose_source,
            # 顶层也放一份 CAER / 分离度：界面与运维脚本最常看的就是这两个数
            'caer': caer,
            'margin': decision.get('margin'),
            # 这次胜出的是哪个输入（'single' / 'merged'；未判定时 None）
            'search_mode': self._search_mode,
            'merged': self._merged.to_dict() if self._merged else None,
            'search': deepcopy(self._search_result),
            'decision': deepcopy(self._decision),
            'health': deepcopy(self._last_health),
            # searches = 搜索轮次；search_calls = 后端调用次数（单帧输入打开时每轮 2 次）
            'searches': self._search_visits,
            'search_visits': self._search_visits,
            'search_calls': self._search_calls,
            'searches_detail': deepcopy(self._searches_detail),
            'explores': self._explores,
            'refusal': self._refusal,
            'result': deepcopy(self._result),
            'history': [(state, round(at, 2), message)
                        for state, at, message in self._history],
            'thresholds': self._thresholds(),
        }

    def _thresholds(self):
        return {
            'rotation_rate': self._rotation_rate,
            'rotation_target_deg': self._rotation_target_deg,
            'rotation_timeout': self._rotation_timeout,
            'pose_timeout': self._pose_timeout,
            'scan_timeout': self._scan_timeout,
            'max_yaw_jumps': self._max_yaw_jumps,
            'search_timeout': self._search_timeout,
            'search_single_frame': self._search_single_frame,
            'explore_distance': self._explore_distance,
            'explore_speed': self._explore_speed,
            'explore_timeout': self._explore_timeout,
            'max_explore_attempts': self._max_explore_attempts,
            'margin_min_ratio': self._margin_min_ratio,
            'max_caer': self._max_caer,
            'min_cluster_size': self._min_cluster_size,
            'max_cluster_spread_m': self._max_cluster_spread_m,
            'max_cluster_spread_deg': self._max_cluster_spread_deg,
            'pose_clearance_m': self._pose_clearance_m,
            'verify_timeout': self._verify_timeout,
            'verify_min_updates': self._verify_min_updates,
            'total_budget': self._total_budget,
            'min_merged_bins': self._min_merged_bins,
            'laser_offset_x': self._laser_offset_x,
            'laser_offset_y': self._laser_offset_y,
        }

    # ---------------- ROTATE ----------------

    def _tick_rotate(self, now):
        if self._rotation_started_at is None:
            self._rotation_started_at = now
            self._rotation_covered = 0.0
            self._rotation_samples = 0
            self._rotation_stop_at = None
            self._last_pose = None
            self._last_pose_at = None
            self._last_scan_object = None
            self._last_scan_at = None
            self._accumulator.clear()
            if self._rotate_start is None:
                self._fail('没有可用的旋转通道（未注入 rotate_start）')
                return
            self._rotate_start(self._rotation_rate)
            self._rotate_commanded = True
            self._log('开始原地整圈：命令 %.2f rad/s（闭环按实测角度停止）'
                      % self._rotation_rate)
            return

        if self._rotation_stop_at is not None:
            # 已经停转，等车体停稳后合成扫描
            if now < self._rotation_stop_at:
                return
            self._build_merged_scan(now)
            return

        pose = self._measured_pose_safe()
        if pose is None:
            if now - self._rotation_started_at > self._pose_timeout:
                self._fail('旋转期间拿不到实测位姿（超过 %.0f 秒），无法闭环，已停车'
                           % self._pose_timeout)
            return

        if not self._accept_yaw(pose, now):
            return
        self._last_pose = pose
        self._last_pose_at = now
        self._pose_source = pose.get('source', '')

        sample = self._scan_sample(pose)
        if sample is not None and self._accumulator.add(sample):
            self._rotation_samples += 1
            self._last_scan_at = now

        if self._last_scan_at is None:
            if now - self._rotation_started_at > self._scan_timeout:
                self._fail('旋转期间一帧激光都没拿到（%.0f 秒），已停车'
                           % self._scan_timeout)
                return
        elif now - self._last_scan_at > self._scan_timeout:
            self._fail('旋转期间激光中断：%.0f 秒内没有新的一帧，已停车'
                       % self._scan_timeout)
            return

        target = math.radians(self._rotation_target_deg)
        if self._rotation_covered >= target:
            self._safe_stop()
            self._rotation_stop_at = now + self._rotation_settle
            self._log('整圈完成：实测累计 %.1f°（命令 %.2f rad/s），停车后 %.2f 秒合成扫描'
                      % (math.degrees(self._rotation_covered), self._rotation_rate,
                         self._rotation_settle))
            return

        if now - self._rotation_started_at > self._rotation_timeout:
            self._fail('旋转超时：%.0f 秒内只实测到 %.1f°（目标 %.0f°），已停车'
                       % (self._rotation_timeout,
                          math.degrees(self._rotation_covered), self._rotation_target_deg))

    def _accept_yaw(self, pose, now):
        """把实测朝向的增量计入整圈；跳变（位姿源不可信）则丢弃重来。"""
        previous = self._last_pose
        if previous is None or self._last_pose_at is None:
            return True
        delta = angle_difference(pose['yaw'], previous['yaw'])
        elapsed = max(1.0e-3, now - self._last_pose_at)
        # 合理角速度上限：命令速度的 4 倍 + 余量。AMCL 之类的位姿源在重定位过程中
        # 会整体跳变，把跳变当成"车转了"会让整圈记账彻底失真，所以宁可不认。
        plausible = (abs(self._rotation_rate) * 4.0 + 0.5) * elapsed
        if abs(delta) > plausible:
            self._yaw_jumps += 1
            self._log('实测朝向跳变 %.1f°（%.2f 秒内，上限 %.1f°）：丢掉已累积的 %.1f° 重来'
                      % (math.degrees(delta), elapsed, math.degrees(plausible),
                         math.degrees(self._rotation_covered)), warning=True)
            self._rotation_covered = 0.0
            self._accumulator.clear()
            self._rotation_samples = 0
            self._rotation_started_at = now
            if self._yaw_jumps > self._max_yaw_jumps:
                self._fail('实测朝向连续跳变 %d 次，位姿源不可信，已停车' % self._yaw_jumps)
                return False
            return True
        self._rotation_covered += abs(delta)
        return True

    def _build_merged_scan(self, now):
        pose = self._last_pose or self._measured_pose_safe()
        if pose is None:
            self._fail('旋转结束后拿不到实测位姿，无法合成扫描')
            return
        merged = self._accumulator.merge(pose['yaw'], pose['x'], pose['y'])
        self._merged = merged
        self._dump_samples(pose)
        if merged is None or merged.filled < self._min_merged_bins:
            filled = 0 if merged is None else merged.filled
            self._fail('整圈合并扫描回波太少（%d 条有效，需 ≥ %d），已停车'
                       % (filled, self._min_merged_bins))
            return
        # 每轮进入 SEARCH 都要重新走"发布输入 → 等后端吃下 → 调服务"，
        # 否则探索后第二次搜索会直接用上一次的相位、poll 到空结果
        self._search_publish_at = None
        self._search_started_at = None
        self._search_inputs = []
        self._search_input_index = 0
        self._search_attempts = []
        self._search_visits += 1
        labels = ' + '.join(SEARCH_INPUT_LABELS[name]
                            for name in self._planned_search_inputs())
        self._set_state(STATE_SEARCH, '合并扫描就绪：%d 束中 %d 束有回波（实测覆盖 %.0f°），'
                        '本轮依次用 %s 搜索'
                        % (merged.total, merged.filled, merged.coverage_deg, labels))

    # ---------------- SEARCH ----------------
    #
    # 计数口径（两者含义不同，别混着用）：
    #   `searches` / `search_visits` = **搜索轮次**：转完一圈之后的那个 SEARCH，
    #       与 `explores` 对称（轮次 = 1 + 探索次数）。web UI 的"搜索 / 探索（上限）"
    #       用的就是它，含义没变。
    #   `search_calls` = **后端调用次数**：单帧输入打开时每轮 2 次（单帧 + 整圈合并），
    #       关掉时每轮 1 次。想知道"后端到底被问了几次"就看这个。

    def _planned_search_inputs(self):
        """本轮打算问哪些输入（只用于消息/日志，真正的载荷在 `_prepare_search_inputs`）。"""
        names = []
        if self._search_single_frame and self._accumulator.latest() is not None:
            names.append(SEARCH_INPUT_SINGLE)
            if self._merged is not None:
                names.append(SEARCH_INPUT_MERGED)   # P2：只作后备
        else:
            names.append(SEARCH_INPUT_MERGED)
        return names

    def _prepare_search_inputs(self):
        """把本轮要问的输入排好序：**单帧在前、整圈合并在后**。

        为什么单帧先问：
        1. 它一次真实测量，不经过合并 —— 合并几何本身出问题（拖影/拼接噪声）时它
           不受影响，而这正是这次改动的起因（合并帧 CAER 943.3 被拒，单帧 138.8 通过）；
        2. 发布它最便宜（一帧的原样 ranges，不需要任何合成），而且它是最可能在闸门
           里通过的答案：万一时序/预算出问题，日志与结果里留下的也是更有用的那个；
        3. 每次调用各有独立的超时窗口（见 `_tick_search`），所以顺序不影响"会不会被
           饿死"，只影响"先看到谁"。
        """
        inputs = []
        if self._search_single_frame:
            latest = self._accumulator.latest()
            if latest is not None:
                inputs.append((SEARCH_INPUT_SINGLE, latest))
            else:
                self._log('累积器里没有可用的单帧样本，本轮只问整圈合并扫描')
        # P2：整圈合并默认只作后备（实测 CAER 比单帧差 4~10 倍），
        # 单帧在闸门里没过时才补搜，见 `_tick_decide`。
        if not inputs and self._merged is not None:
            inputs.append((SEARCH_INPUT_MERGED, self._merged))
        if not inputs:
            self._fail('没有可交给搜索后端的输入（既没有单帧也没有合并扫描）')
            return
        self._search_inputs = inputs
        self._search_input_index = 0
        self._search_publish_at = None
        self._search_started_at = None

    def _merged_fallback_available(self):
        """P2：单帧已问过、整圈合并还没问过时，才允许补搜合并。"""
        if self._merged is None or not self._search_single_frame:
            return False
        return not any(item['input'] == SEARCH_INPUT_MERGED
                       for item in self._search_attempts)

    def _start_merged_fallback(self, message):
        self._search_inputs.append((SEARCH_INPUT_MERGED, self._merged))
        self._search_input_index = len(self._search_inputs) - 1
        self._search_publish_at = None
        self._search_started_at = None
        self._set_state(STATE_SEARCH, message)

    def _current_search_input(self):
        if 0 <= self._search_input_index < len(self._search_inputs):
            return self._search_inputs[self._search_input_index][0]
        return SEARCH_INPUT_MERGED

    def _current_input_label(self):
        name = self._current_search_input()
        return SEARCH_INPUT_LABELS.get(name, name)

    def _publish_current_input(self):
        if not (0 <= self._search_input_index < len(self._search_inputs)):
            self._fail('搜索输入状态错乱：没有当前输入')
            return
        payload = self._search_inputs[self._search_input_index][1]
        try:
            self._search.publish_scan(payload)
        except Exception as error:
            self._fail('搜索失败：把%s交给后端时出错（%s）'
                       % (self._current_input_label(), error))

    def _dump_samples(self, reference):
        """诊断：把整圈样本（含每帧位姿）落盘，供离线分析合并误差。"""
        if not self._dump_dir or self._accumulator is None:
            return
        try:
            import os
            samples = []
            for sample in self._accumulator.samples():
                step = max(1, len(sample.ranges) // 250)
                samples.append({
                    'x': float(sample.x), 'y': float(sample.y),
                    'yaw': float(sample.yaw),
                    'angle_min': float(sample.angle_min),
                    'angle_increment': float(sample.angle_increment),
                    'range_min': float(sample.range_min),
                    'range_max': float(sample.range_max),
                    'ranges': [None if not math.isfinite(float(v)) else float(v)
                               for v in sample.ranges[::step]],
                    'step': step,
                })
            os.makedirs(self._dump_dir, exist_ok=True)
            path = os.path.join(self._dump_dir, 'rotation-%d.json' % int(time.time()))
            map_reference = None
            try:
                map_reference = self._map_pose() if self._map_pose else None
            except Exception:
                map_reference = None
            with open(path, 'w', encoding='utf-8') as handle:
                json.dump({'reference': reference,
                           'map_reference': map_reference,
                           'offset': [self._laser_offset_x, self._laser_offset_y],
                           'samples': samples}, handle)
            self._log('已转储整圈样本：%s（%d 帧）' % (path, len(samples)))
        except Exception as error:
            self._log('转储样本失败: %s' % error, warning=True)

    def _tick_search(self, now):
        if self._search is None:
            self._fail('没有可用的搜索后端（未注入 search）')
            return
        if not self._search_inputs:
            self._prepare_search_inputs()
            if not self._search_inputs:
                return
        if self._search_publish_at is None:
            self._search_publish_at = now
            self._publish_current_input()
            return
        if self._search_started_at is None:
            if now - self._search_publish_at < self._search_publish_settle:
                # 反复发布：后端存的是"最新一帧"，多刷几帧确保它拿到的是本次输入
                self._publish_current_input()
                return
            try:
                self._search.start()
            except Exception as error:
                self._fail('搜索失败：调用后端出错（%s）' % error)
                return
            self._search_started_at = now
            self._search_calls += 1
            self._log('已调用搜索后端（第 %d 次，输入 %s），等待结果'
                      % (self._search_calls, self._current_input_label()))
            return
        try:
            result = self._search.poll()
        except Exception as error:
            self._fail('搜索失败：读取后端结果出错（%s）' % error)
            return
        if result is None:
            if now - self._search_started_at > self._search_timeout:
                self._fail('搜索超时：%.0f 秒内后端没有返回结果（输入 %s）'
                           % (self._search_timeout, self._current_input_label()))
            return
        self._record_search_result(result)
        if self._search_input_index + 1 < len(self._search_inputs):
            # 还有下一个输入：换输入再问一次。每轮输入各自重新计超时窗口，
            # 所以第一次慢不会把第二次（或总预算）吃掉。
            self._search_input_index += 1
            self._search_publish_at = now
            self._search_started_at = None
            self._publish_current_input()
            return
        self._set_state(STATE_DECIDE, '搜索返回：%s' % self._scores_text())

    def _record_search_result(self, result):
        """记下一次后端调用拿到的答案（逐调用一条 `searches_detail`）。"""
        result = self._normalize_search_result(result)
        self._search_result = result
        detail = {
            'index': self._search_calls,               # 第几次后端调用（全流程累计）
            'visit': self._search_visits,              # 第几轮搜索（= searches）
            'input': self._current_search_input(),
            'input_label': self._current_input_label(),
            'ok': bool(result.get('ok')),
            'source': result.get('source'),
            'x': result.get('x'),
            'y': result.get('y'),
            'yaw_deg': result.get('yaw_deg'),
            'caer': result.get('caer'),
            'clusters': len(result.get('clusters') or []),
            'candidates': len(result.get('candidates') or []),
            'elapsed_ms': result.get('elapsed_ms'),
            'message': result.get('message'),
            # 下面三个由 DECIDE 填：闸门结论、分离度、是不是胜出者
            'accepted': None,
            'margin': None,
            'selected': False,
        }
        self._searches_detail.append(detail)
        self._search_attempts.append({
            'input': detail['input'],
            'call': self._search_calls,
            'result': result,
            'detail': detail,
        })

    @staticmethod
    def _normalize_search_result(result):
        if not isinstance(result, dict):
            return {'ok': False, 'message': '后端返回了无法识别的结果'}
        if 'yaw_deg' in result:
            return result
        # 后端/ROS 侧可以直接把 /candidates 的原始 JSON 交上来（schema 里 yaw 是
        # 度、键名是 yaw），这里统一归一化，调用方不必自己转
        normalized = normalize_candidates_payload(result)
        return normalized if normalized is not None else result

    def _scores_text(self):
        """一轮里每个输入的分数摘要（给状态消息/日志用）。"""
        parts = []
        for item in self._search_attempts:
            result = item.get('result') or {}
            label = SEARCH_INPUT_LABELS.get(item['input'], item['input'])
            if not result.get('ok'):
                parts.append('%s 无结果' % label)
            else:
                parts.append('%s CAER %s' % (label, _score(result.get('caer'))))
        return '，'.join(parts) or '没有结果'

    @staticmethod
    def _inputs_text(attempts):
        """两个输入的分数（含分离度），按问的顺序列出。"""
        parts = []
        for item in attempts:
            label = SEARCH_INPUT_LABELS.get(item['input'], item['input'])
            caer = item.get('caer')
            margin = item.get('margin')
            if caer is None:
                parts.append('%s 无 CAER' % label)
            elif margin is None:
                parts.append('%s CAER %s' % (label, _score(caer)))
            else:
                parts.append('%s CAER %s（分离度 %.2f）'
                             % (label, _score(caer), float(margin)))
        return '；'.join(parts)

    @staticmethod
    def _no_answer_text(attempts):
        """后端**根本没给出答案**时的原因（保留旧的单输入措辞）。"""
        parts = []
        for item in attempts:
            label = SEARCH_INPUT_LABELS.get(item['input'], item['input'])
            message = (item['result'].get('message') or '后端未给出原因')
            parts.append('%s %s' % (label, message))
        if len(parts) <= 1:
            return parts[0] if parts else '后端未给出原因'
        return '后端对两个输入都没给出结果（%s）' % '；'.join(parts)

    # ---------------- DECIDE ----------------

    def _evaluate_attempts(self):
        """用**同一套闸门**评本轮每个输入的答案（阈值一个都没改）。"""
        grid = self._grid_safe()
        evaluated = []
        for item in self._search_attempts:
            decision = evaluate_candidates(
                item['result'], grid,
                margin_min_ratio=self._margin_min_ratio,
                max_caer=self._max_caer,
                min_cluster_size=self._min_cluster_size,
                max_cluster_spread_m=self._max_cluster_spread_m,
                max_cluster_spread_deg=self._max_cluster_spread_deg,
                pose_clearance_m=self._pose_clearance_m,
                require_free_space=self._require_free_space,
            )
            evaluated.append({
                'input': item['input'],
                'call': item['call'],
                'result': item['result'],
                'detail': item.get('detail'),
                'decision': decision,
                'accepted': bool(decision.get('accepted')),
                'caer': decision.get('caer'),
                'margin': decision.get('margin'),
            })
        return evaluated

    def _candidate_scan_health(self, x, y, yaw, sample):
        """用同一帧激光给候选位姿打分（体检口径），用于诊断合并扫描几何。"""
        grid = self._grid_safe()
        if grid is None or sample is None:
            return None
        try:
            laser_x = (x + self._laser_offset_x * math.cos(yaw)
                       - self._laser_offset_y * math.sin(yaw))
            laser_y = (y + self._laser_offset_x * math.sin(yaw)
                       + self._laser_offset_y * math.cos(yaw))
            step = max(1, len(sample.ranges) // 800)
            endpoints, _ = scan_endpoints(
                (laser_x, laser_y, yaw), sample.ranges, sample.angle_min,
                sample.angle_increment, sample.range_min, sample.range_max,
                beam_step=step)
            cell = grid.cell_of(x, y)
            pose_clear = bool(cell is not None
                              and not grid.is_occupied(cell[0], cell[1]))
            return evaluate_localization(grid, endpoints, pose_clear)
        except Exception as error:
            self._log('候选位姿体检失败: %s' % error, warning=True)
            return None

    def _merged_yaw_sweep(self, x, y, yaw):
        """诊断：整圈合并按不同角度补偿后，哪个角度最贴地图（T-029）。"""
        grid = self._grid_safe()
        merged = self._merged
        if grid is None or merged is None:
            return None
        try:
            laser_x = (x + self._laser_offset_x * math.cos(yaw)
                       - self._laser_offset_y * math.sin(yaw))
            laser_y = (y + self._laser_offset_x * math.sin(yaw)
                       + self._laser_offset_y * math.cos(yaw))
            cell = grid.cell_of(x, y)
            pose_clear = bool(cell is not None
                              and not grid.is_occupied(cell[0], cell[1]))
            step = max(1, len(merged.ranges) // 800)
            best = None
            for deg in range(-12, 13, 2):
                delta = math.radians(deg)
                endpoints, _ = scan_endpoints(
                    (laser_x, laser_y, yaw), merged.ranges,
                    merged.angle_min - delta, merged.angle_increment,
                    merged.range_min, merged.range_max, beam_step=step)
                health = evaluate_localization(grid, endpoints, pose_clear)
                median = health.get('median_distance_m')
                if median is None:
                    continue
                if best is None or median < best[1]:
                    best = (deg, median)
            return best
        except Exception as error:
            self._log('合并角度扫描失败: %s' % error, warning=True)
            return None

    def _log_candidate_health(self, decision):
        """诊断：同一候选位姿下，单帧与合并扫描各自的中位/命中。"""
        x, y, yaw = decision.get('x'), decision.get('y'), decision.get('yaw')
        if x is None or y is None or yaw is None:
            return
        latest = self._accumulator.latest() if self._accumulator is not None else None
        parts = []
        for label, sample in (('单帧', latest), ('合并', self._merged)):
            health = self._candidate_scan_health(x, y, yaw, sample)
            if health is None:
                parts.append('%s:无数据' % label)
                continue
            parts.append('%s:中位%.2fm 命中%.0f%% %s' % (
                label, float(health.get('median_distance_m') or 0.0),
                float(health.get('hit_ratio') or 0.0) * 100.0,
                health.get('verdict')))
        sweep = self._merged_yaw_sweep(x, y, yaw)
        if sweep:
            parts.append('合并补偿最优：%+d°→%.2fm' % sweep)
        self._log('候选体检（%.2f, %.2f, %.1f°）：%s'
                  % (x, y, math.degrees(yaw), ' | '.join(parts)))

    def _candidate_health_for(self, decision, chosen):
        if chosen['input'] == SEARCH_INPUT_MERGED:
            sample = self._merged
        else:
            sample = self._accumulator.latest() if self._accumulator is not None else None
        return self._candidate_scan_health(
            decision['x'], decision['y'], decision['yaw'], sample)

    def _best_candidate_health(self, decision):
        """用单帧/合并两路输入各给候选打分，取中位更小的那一路。

        CAER 在部分场景会明显失真（实测候选几何 0.10~0.12 m 但 CAER 675），
        因此几何证据足够强时允许覆盖 CAER 闸门；命中率作为第二道门槛。
        """
        best = None
        samples = (
            (SEARCH_INPUT_SINGLE,
             self._accumulator.latest() if self._accumulator is not None else None),
            (SEARCH_INPUT_MERGED, self._merged),
        )
        for source, sample in samples:
            health = self._candidate_scan_health(
                decision['x'], decision['y'], decision['yaw'], sample)
            if health is None:
                continue
            try:
                median = float(health.get('median_distance_m'))
            except (TypeError, ValueError):
                continue
            hit = float(health.get('hit_ratio') or 0.0)
            if best is None or median < best[0]:
                best = (median, hit, source, health)
        return best

    def _candidate_reject_reason(self, decision, chosen):
        """T-030：交接前用同一帧激光给候选位姿打分，明显对不上就拒绝。"""
        if not self._candidate_check:
            return None
        health = self._candidate_health_for(decision, chosen)
        if health is None:
            return None
        verdict = str(health.get('verdict') or 'unknown')
        try:
            median = float(health.get('median_distance_m'))
        except (TypeError, ValueError):
            return None
        if verdict in (VERDICT_LOST, VERDICT_WRONG):
            return ('候选位姿体检不通过（%s，中位 %.2f m）' % (verdict, median))
        if median > self._candidate_median_max:
            return ('候选位姿端点离障碍太远（中位 %.2f m，上限 %.2f m）'
                    % (median, self._candidate_median_max))
        return None

    def _tick_decide(self, now):
        attempts = self._evaluate_attempts()
        if not attempts:
            self._fail('没有可判定的搜索结果')
            return
        usable = [item for item in attempts if item['result'].get('ok')]
        if not usable:
            # P2：单帧这次没有可用答案时，仍给整圈合并一次机会（它是后备输入）
            if self._merged_fallback_available():
                self._start_merged_fallback('单帧没有可用答案，补搜整圈合并（后备输入）')
                return
            # 后端一次答案都没给（"no usable scan" / 服务失败）：这不是"判定不通过"，
            # 探索再多次也没用，直接按旧行为干净失败。
            self._fail('搜索失败：%s' % self._no_answer_text(attempts))
            return
        ordered = choose_search_attempt(attempts)
        chosen = ordered[0]
        self._search_mode = chosen['input']
        self._search_result = chosen['result']
        decision = dict(chosen['decision'])
        decision['input'] = chosen['input']
        decision['input_label'] = SEARCH_INPUT_LABELS.get(chosen['input'], chosen['input'])
        self._decision = decision
        self._log_candidate_health(decision)
        if not decision['accepted'] and self._candidate_check:
            best = self._best_candidate_health(decision)
            if best is not None:
                median, hit, source, _health = best
                if (median <= self._candidate_accept_median
                        and hit >= self._candidate_accept_hit_ratio):
                    decision['accepted'] = True
                    decision['reason'] = ('几何证据强（%s 端点中位 %.2f m、命中 %.0f%%），覆盖 CAER 闸门'
                                          % (source, median, hit * 100.0))
        for item in attempts:
            detail = item.get('detail')
            if detail is None:
                continue
            detail['accepted'] = item['accepted']
            detail['margin'] = item['margin']
            detail['selected'] = item is chosen
        multiple = len(attempts) > 1
        if decision['accepted']:
            blocked = self._candidate_reject_reason(decision, chosen)
            if blocked is not None:
                self._log('候选位姿未通过交接前体检：%s' % blocked, warning=True)
                decision['accepted'] = False
                decision['reason'] = blocked
            if decision['accepted']:
                self._accepted = {
                    'x': decision['x'],
                    'y': decision['y'],
                    'yaw': decision['yaw'],
                    'yaw_deg': decision['yaw_deg'],
                    'caer': decision['caer'],
                    'margin': decision['margin'],
                }
                margin = decision.get('margin')
                message = ('接受位姿 (%.3f, %.3f, %.1f°)：CAER %s，分离度 %s'
                           % (decision['x'], decision['y'], decision['yaw_deg'],
                              _score(decision['caer']),
                              '无竞争簇' if margin is None else '%.2f 倍' % margin))
                if multiple:
                    # 操作员要能看出这个位姿是哪个输入给的（两个输入的分数差很多）
                    message += '（胜出输入：%s，CAER %s）' % (
                        decision['input_label'], _score(decision['caer']))
                self._set_state(STATE_HANDOFF, message)
                return
        # P2：单帧没过闸门时，补搜一次整圈合并（本轮只补一次）
        if self._merged_fallback_available():
            self._start_merged_fallback('单帧未通过唯一性判定，补搜整圈合并（后备输入）')
            return
        reason = decision.get('reason') or '未通过唯一性判定'
        self._log('唯一性判定不通过（%s）：%s' % (decision['input_label'], reason),
                  warning=True)
        if multiple:
            # 两个都没过：报"错得少"的那个，同时把两个分数都亮出来
            reason = '%s；两个输入：%s（取较好者：%s）' % (
                reason, self._inputs_text(attempts), decision['input_label'])
        if self._explores < self._max_explore_attempts:
            self._set_state(STATE_EXPLORE, '判定不唯一（%s），直行探索第 %d/%d 次'
                            % (reason, self._explores + 1, self._max_explore_attempts))
            return
        self._fail('唯一性不足且探索次数已用尽（%d 次）：%s'
                   % (self._explores, reason))

    # ---------------- EXPLORE ----------------

    def _tick_explore(self, now):
        if not self._explore_started:
            if self._drive_start is None:
                self._fail('没有可用的直行通道（未注入 drive_start）')
                return
            self._explore_started = True
            self._explores += 1
            self._explore_started_at = now
            self._explore_origin = None
            self._drive_start(self._explore_speed)
            self._log('开始直行探索 %.2f m（%.2f m/s，闭环实测距离）'
                      % (self._explore_distance, self._explore_speed))
            return

        pose = self._measured_pose_safe()
        if pose is not None:
            if self._explore_origin is None:
                self._explore_origin = (pose['x'], pose['y'])
                return
            travelled = math.hypot(pose['x'] - self._explore_origin[0],
                                   pose['y'] - self._explore_origin[1])
        else:
            travelled = 0.0

        if pose is not None and travelled >= self._explore_distance:
            self._safe_stop()
            self._reset_explore()
            self._set_state(STATE_ROTATE, '探索完成：实测前进 %.2f m，重新整圈搜索'
                            % travelled)
            return

        if now - self._explore_started_at > self._explore_timeout:
            self._safe_stop()
            self._reset_explore()
            if travelled < self._explore_min_progress:
                self._fail('探索没能前进（%.2f m < %.2f m，可能被挡住），已停车'
                           % (travelled, self._explore_min_progress))
                return
            self._set_state(STATE_ROTATE, '探索超时，但已实测前进 %.2f m，重新整圈搜索'
                            % travelled)

    def _reset_explore(self):
        self._explore_started = False
        self._explore_started_at = None
        self._explore_origin = None

    # ---------------- HANDOFF ----------------

    def _tick_handoff(self, now):
        if not self._handoff_published:
            pose = self._accepted
            if pose is None:
                self._fail('没有可交接的位姿')
                return
            if self._pose_publisher is None:
                self._fail('没有可用的位姿发布通道（未注入 pose_publisher）')
                return
            try:
                self._pose_publisher(pose['x'], pose['y'], pose['yaw'])
            except Exception as error:
                self._fail('发布初始位姿失败（%s）' % error)
                return
            self._handoff_published = True
            self._handoff_at = now
            health = self._health_safe()
            updates = health.get('updates')
            self._handoff_health_updates = updates if isinstance(updates, int) else None
            self._last_health = health
            self._log('已把小协方差位姿发到 /initialpose：(%.3f, %.3f, %.1f°)'
                      % (pose['x'], pose['y'], pose['yaw_deg']))
            return
        if now - self._handoff_at < self._handoff_settle:
            return
        self._verify_deadline = now + self._verify_timeout
        self._set_state(STATE_VERIFY, '等待定位体检给出 good（最多 %.0f 秒）'
                        % self._verify_timeout)

    # ---------------- VERIFY ----------------

    def _verify_accepts(self, health):
        """体检是否足以确认定位（P1：weak 但中位/命中都够时也接受）。"""
        verdict = str(health.get('verdict') or 'unknown')
        sample = str(health.get('sample_verdict') or verdict)
        # 稳定判定说 lost，就不能因为某一次采样好而放行
        if verdict == 'lost' or sample == 'lost':
            return False, ''
        if sample == VERDICT_GOOD and verdict in (VERDICT_GOOD, VERDICT_WEAK):
            return True, ''
        if sample != VERDICT_WEAK and verdict != VERDICT_WEAK:
            return False, ''
        try:
            median = float(health.get('median_distance_m'))
            hit = float(health.get('hit_ratio'))
        except (TypeError, ValueError):
            return False, ''
        if (median <= DEFAULT_VERIFY_WEAK_MEDIAN_M
                and hit >= DEFAULT_VERIFY_WEAK_HIT_RATIO):
            return True, ('weak 但证据充分：中位 %.2f m、命中 %.0f%%'
                          % (median, hit * 100.0))
        return False, ''

    def _tick_verify(self, now):
        health = self._health_safe()
        self._last_health = health
        verdict = str(health.get('verdict') or 'unknown')
        updates = health.get('updates')
        enough = True
        if isinstance(updates, int) and self._handoff_health_updates is not None:
            enough = (updates - self._handoff_health_updates) >= self._verify_min_updates
        passed, extra = self._verify_accepts(health)
        if passed and enough:
            reason = '体检复核通过（%s）' % (health.get('detail') or '激光与地图一致')
            if extra:
                reason += '；' + extra
            self._finish(STATE_DONE, reason, FINAL_DONE)
            return
        if self._verify_deadline is not None and now > self._verify_deadline:
            detail = health.get('detail') or ''
            if passed and not enough:
                self._fail('体检判定 good 但复核窗口内更新次数不足（%s 次 < %d 次），'
                           '不敢确认，已停车'
                           % (updates, self._verify_min_updates))
                return
            self._fail('体检未通过：%.0f 秒内最后判定 %s（%s）'
                       % (self._verify_timeout, verdict, detail))
