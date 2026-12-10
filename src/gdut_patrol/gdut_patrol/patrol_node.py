import json
import math
import os
import queue
import signal
import threading
import time
from copy import deepcopy
from dataclasses import dataclass, field
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time as RclTime
from tf2_ros import Buffer as TfBuffer, TransformListener
from tf2_ros import ExtrapolationException, LookupException

from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger

from .auth import (
    LOGIN_BASE_LOCK_SECONDS, LOGIN_IP_MAX_FAILURES, LOGIN_MAX_FAILURES,
    LOGIN_MAX_LOCK_SECONDS, MIN_PASSWORD_LENGTH, ROLE_STATION,
    AuthEventLog, AuthenticationFailed, LoginThrottle, LoginThrottled,
    SessionStore,
)
from .localization_check import LocalizationMonitor, MapGrid
from .gap import choose_gap, ramp_value
from .alignment import needs_alignment, spin_delta
from .escape import choose_escape_pose
from .map_store import MapStore, validate_mission
from .panel_auth import PanelAuth
from .pickup_qr import CAMERA_DEVICE, PickupQrScanner, PickupQrSettings
from .stack_manager import StackManager
from .map_saver import save_map_from_grid
from .relocalization import (
    RelocalizationController, RelocalizationRefused, choose_search_result,
    parse_candidates_json, parse_trigger_message,
)
from .runtime import TERMINAL_STATES, PatrolRuntime
from .station_scheduler import StationScheduler
from .stations import StationStore, public_station
from .web_server import PatrolHttpServer, PatrolRequestHandler

# RViz2-like initial pose covariance (6x6 row-major)
_INITIAL_POSE_COVARIANCE = [
    0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.06853891945200942,
]

def _normalize_yaw(yaw: float) -> float:
    """Normalize yaw to [-pi, pi]."""
    return math.atan2(math.sin(yaw), math.cos(yaw))


def _amcl_status(last_monotonic: float | None, stale_seconds: float = 3.0,
                 moving: bool | None = None):
    """Pure function: compute pose-source status from monotonic time.

    Returns (status: str, age_seconds: float | None).
    Works for both AMCL (/amcl_pose) and slam_toolbox (map->base_footprint TF):
    a source that has never published is 'disconnected', one whose last
    update is older than stale_seconds is 'stale', otherwise 'online'.

    AMCL is motion-gated (update_min_d/update_min_a): a static robot simply
    does not publish /amcl_pose, so a long pose age while `moving` is False
    reports 'idle' instead of 'stale'.  moving=None keeps the legacy
    two-state behaviour (used when motion sensing is unavailable).
    """
    if last_monotonic is None:
        return 'disconnected', None
    age = time.monotonic() - last_monotonic
    if age > stale_seconds:
        status = 'stale' if moving is None or moving else 'idle'
    else:
        status = 'online'
    return status, age


class CbglSearchClient(object):
    """搜索后端（CBGL）的 ROS 侧适配：发布合并扫描 → 调服务 → 取回结构化结果。

    为什么要"先发布、等一会儿、再调服务"：CBGL 节点保存的是它订阅到的最新一帧
    激光，服务调用时用的就是那一帧。整圈合并出来的 360° 扫描必须先成为它的
    "最新一帧"，否则它会拿旧的单帧（本车只有约 180° 视场）去搜，白转一圈。
    等待时长由状态机的 `relocalization_search_publish_settle` 控制（默认 0.5 秒），
    期间每个 tick 都重复发布一次。

    结果有两个来源，优先用候选话题（只有它带簇结构，才能算 CAER 断层）：
      1. `candidates_topic`（默认 `/cbgl_node/candidates`，`std_msgs/String` 的 JSON）
      2. Trigger 响应的 message 字符串（候选话题缺席、或搜索失败时它不发消息）
    """

    def __init__(self, node, publisher, client, candidates_provider,
                 service_name='', candidates_topic='', clock=None,
                 candidates_grace=0.3, logger=None):
        self._node = node
        self._publisher = publisher
        self._client = client
        self._candidates_provider = candidates_provider
        self._service_name = str(service_name or '')
        self._candidates_topic = str(candidates_topic or '')
        self._clock = clock or time.monotonic
        self._candidates_grace = float(candidates_grace)
        self._logger = logger
        self._future = None
        self._started_at = None
        self._done_at = None
        self._trigger = None
        self._result = None
        self._published = 0
        self._subscribers = 0

    # ---- 内部 ----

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

    def _build_scan_message(self, merged):
        from sensor_msgs.msg import LaserScan
        message = LaserScan()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.header.frame_id = merged.frame_id or 'base_footprint'
        message.angle_min = float(merged.angle_min)
        message.angle_max = float(merged.angle_max)
        message.angle_increment = float(merged.angle_increment)
        message.time_increment = 0.0
        message.scan_time = 0.0
        message.range_min = float(merged.range_min)
        message.range_max = float(merged.range_max)
        message.ranges = [float(value) for value in merged.ranges]
        return message

    def _fresh_candidates(self):
        """取本轮搜索期间收到的候选报文（时间戳在本次 start 之后的才算）。"""
        if self._candidates_provider is None:
            return None
        try:
            entry = self._candidates_provider()
        except Exception:
            return None
        if not entry:
            return None
        payload, received_at = entry
        if self._started_at is not None and received_at < self._started_at:
            return None                     # 上一轮搜索的残留
        return payload

    # ---- 状态机看到的接口 ----

    def publish_scan(self, merged):
        if merged is None:
            raise RuntimeError('没有可发布的合并扫描')
        message = self._build_scan_message(merged)
        self._publisher.publish(message)
        self._published += 1
        try:
            self._subscribers = int(self._publisher.get_subscription_count())
        except Exception:
            self._subscribers = 0
        return self._subscribers

    def start(self):
        if self._client is None:
            raise RuntimeError('没有搜索后端服务客户端')
        if self._future is not None and not self._future.done():
            # 上一轮搜索还没回来（例如中途被中止、或后端卡住）：把它从待处理请求里
            # 摘掉再发新的，否则这一次永远开始不了（状态机会报"搜索失败"）。
            try:
                self._client.remove_pending_request(self._future)
                self._log('上一次搜索尚未返回，已丢弃它再重新发起', warning=True)
            except Exception as error:
                raise RuntimeError('上一次搜索还没结束（%s）' % error)
        self._started_at = self._clock()
        self._done_at = None
        self._trigger = None
        self._result = None
        self._log('调用搜索后端 %s（已发布 %d 次合并扫描）'
                  % (self._service_name, self._published))
        self._future = self._client.call_async(Trigger.Request())

    def poll(self):
        """None = 还在搜；否则返回归一化结果（含 ok / 原因）。"""
        if self._future is None:
            return {'ok': False, 'message': '搜索还没开始', 'source': 'client'}
        if not self._future.done():
            return None
        if self._done_at is None:
            self._done_at = self._clock()
        if self._result is not None:
            return self._result
        if self._trigger is None:
            self._trigger = self._read_trigger()
        candidates = self._fresh_candidates()
        wait_expired = self._clock() - self._done_at >= self._candidates_grace
        result, pending = choose_search_result(
            self._trigger, candidates, wait_expired)
        if pending:
            return None
        self._result = result
        self._log('搜索返回（来源 %s）：%s'
                  % (result.get('source'), self._summary(result)))
        return self._result

    def _read_trigger(self):
        try:
            response = self._future.result()
        except Exception as error:
            return {'ok': False, 'source': 'trigger',
                    'message': '调用 %s 失败: %s' % (self._service_name, error)}
        if response is None:
            return {'ok': False, 'source': 'trigger',
                    'message': '搜索后端没有返回响应'}
        if not response.success:
            return {'ok': False, 'source': 'trigger',
                    'message': str(response.message or '搜索后端返回 success=false')}
        parsed = parse_trigger_message(response.message)
        parsed['ok'] = True
        return parsed

    @staticmethod
    def _summary(result):
        if not result.get('ok'):
            return '失败：%s' % result.get('message')
        return '(%.3f, %.3f, %.1f°)，CAER %s，%s 个候选簇，%s ms' % (
            result.get('x') or 0.0, result.get('y') or 0.0, result.get('yaw_deg') or 0.0,
            result.get('caer'), len(result.get('clusters') or []),
            result.get('elapsed_ms'))

    def status(self):
        return {
            'service': self._service_name,
            'service_ready': bool(self._client.service_is_ready())
            if self._client is not None else False,
            'candidates_topic': self._candidates_topic,
            'scan_publishes': self._published,
            'scan_subscribers': self._subscribers,
        }


@dataclass
class QueuedCommand:
    name: str
    payload: object = None
    completed: threading.Event = field(default_factory=threading.Event)
    result: object = None
    error: Exception = None


class PatrolNode(Node):
    def __init__(self):
        super().__init__('gdut_patrol')
        self.declare_parameter('maps_directory', '/home/gdut/ros2_ws/maps')
        self.declare_parameter('mission_file', '')
        self.declare_parameter('web_host', '127.0.0.1')
        self.declare_parameter('web_port', 8080)
        self.declare_parameter('navigate_action', 'navigate_to_pose')
        # 仅作回退默认值：真实来源是栈环境文件里的 ACTIVE_MAP
        self.declare_parameter('active_map_id', 'my_map')
        self.declare_parameter(
            'stack_env_file', '/home/gdut/.config/gdut_stack.env')
        self.declare_parameter('robot_radius_m', 0.22)
        self.declare_parameter('enable_ble_goto', False)
        # 工位任务到站后等确认的超时（秒）：超时则放行并中止作业（计数不清零），
        # 避免工位一直不点“已完成”时把车永久占住。0 = 不超时（旧行为）。
        self.declare_parameter('station_hold_timeout_seconds', 900.0)
        self.declare_parameter('pickup_qr_camera_device', CAMERA_DEVICE)
        # 'amcl' (default, /amcl_pose) or 'slam_toolbox' (map->base_footprint TF)
        self.declare_parameter('localization_source', 'amcl')
        # Only used when localization_source == 'amcl'
        self.declare_parameter('pose_topic', '/amcl_pose')
        # Stack orchestration: mapping/navigation units + watchdog
        self.declare_parameter('stack_control', True)
        self.declare_parameter('stack_watchdog', True)
        # 工位配置文件；留空表示 <maps_directory>/stations.json
        self.declare_parameter('stations_file', '')
        # 定位体检：用激光与地图的一致性独立判断位姿是否可信
        self.declare_parameter('localization_check', True)
        self.declare_parameter('localization_check_scan_topic', '/scan_filtered')
        self.declare_parameter('localization_check_beam_step', 4)
        # 主指标：端点到最近障碍的中位距离（米）
        self.declare_parameter('localization_check_good_median_m', 0.12)
        self.declare_parameter('localization_check_good_hit_ratio', 0.60)
        self.declare_parameter('localization_check_weak_median_m', 0.30)
        self.declare_parameter('localization_check_weak_hit_ratio', 0.30)
        self.declare_parameter('localization_check_hit_tolerance_m', 0.15)
        # 参与打分的有效光束下限：视场窄/周围空旷时证据不足，宁可不判
        self.declare_parameter('localization_check_min_beams', 40)
        # 0 表示使用 LaserScan 消息自带的量程
        self.declare_parameter('localization_check_max_range', 0.0)
        # AMCL 的全局重定位 / 免运动更新服务（节点名 amcl，无命名空间）
        self.declare_parameter(
            'relocalize_service', '/amcl/reinitialize_global_localization')
        self.declare_parameter(
            'nomotion_update_service', '/amcl/request_nomotion_update')

        # ------------------------------------------------------------------
        # 全局重定位流程（整圈 → 搜索 → 判唯一性 → 探索 → 交接 → 体检复核）
        # 只在管理员显式触发时才会动车；详细说明见 README「全局重定位流程」。
        # ------------------------------------------------------------------
        self.declare_parameter('relocalization_enabled', True)
        # 搜索后端：CBGL 的 Trigger 服务
        self.declare_parameter('relocalization_service', '/global_localization')
        # 候选话题：节点的 candidates_topic 默认 ~/candidates，而 ~ 展开成节点全名，
        # 所以实际话题是 /cbgl_node/candidates（不是 /candidates）
        self.declare_parameter('relocalization_candidates_topic', '/cbgl_node/candidates')
        # 整圈合并扫描发布到哪里：必须与 CBGL 的 scan_topic 一致
        self.declare_parameter('relocalization_scan_topic', '/relocalization/scan')
        # 合并扫描的坐标系：合并结果表达在"车体"坐标系里，用 base_footprint 最直接
        self.declare_parameter('relocalization_scan_frame', 'base_footprint')
        # 预检要求该话题至少有一个订阅者（否则整圈合并没人用，等于白转）
        self.declare_parameter('relocalization_require_scan_subscriber', True)
        # 闭环用的位姿来源：'odom'（默认，连续、不受 AMCL 跳变影响）或 'map'
        self.declare_parameter('relocalization_pose_source', 'odom')
        # 运动通道：'cmd_vel' 发布 Twist（默认，直接、停车即时）
        self.declare_parameter('relocalization_rotation_backend', 'cmd_vel')
        # 必须发到速度平滑器的**输入**：/cmd_vel_smoothed 是平滑器的输出，
        # 平滑器空闲时以 20 Hz 发 0，会把重定位的旋转指令覆盖成“断断续续”。
        # 链路：/cmd_vel_nav → velocity_smoother → /cmd_vel_smoothed → collision_monitor → /cmd_vel。
        self.declare_parameter('relocalization_cmd_vel_topic', '/cmd_vel_nav')
        # 探索行为（ISSUE-001）：间隙跟随，会转弯、撞墙前停车；关掉则退回恒速直行
        self.declare_parameter('relocalization_explore_gap_enabled', True)
        self.declare_parameter('relocalization_explore_fov_deg', 160.0)
        self.declare_parameter('relocalization_explore_gap_min_width_m', 0.8)
        self.declare_parameter('relocalization_explore_gap_min_range_m', 1.0)
        self.declare_parameter('relocalization_explore_front_stop_m', 0.35)
        self.declare_parameter('relocalization_explore_turn_rate', 0.8)
        self.declare_parameter('relocalization_explore_max_reselect', 4)
        self.declare_parameter('relocalization_explore_scan_timeout', 0.6)
        self.declare_parameter('relocalization_rotation_rate', 0.6)
        self.declare_parameter('relocalization_rotation_target_deg', 360.0)
        self.declare_parameter('relocalization_rotation_timeout', 60.0)
        self.declare_parameter('relocalization_rotation_settle', 0.5)
        self.declare_parameter('relocalization_pose_timeout', 3.0)
        self.declare_parameter('relocalization_scan_timeout', 3.0)
        self.declare_parameter('relocalization_max_yaw_jumps', 3)
        self.declare_parameter('relocalization_search_timeout', 25.0)
        self.declare_parameter('relocalization_search_publish_settle', 0.5)
        # 一轮 SEARCH 里问后端**两次**：最新单帧 + 整圈合并扫描，取更可信的那个。
        # 2026-10-20 车上实测（同一处场景、同一个后端）：整圈合并帧 CAER 943.3 被
        # 绝对闸门拒掉，而其中单独一帧 CAER 138.8 通过、交接后体检 good —— 合并帧
        # 不是永远更好。关掉它就回到旧行为（只问整圈合并，一轮 1 次后端调用）。
        self.declare_parameter('relocalization_search_single_frame', True)
        self.declare_parameter('relocalization_candidates_grace', 0.3)
        self.declare_parameter('relocalization_explore_distance', 1.5)
        self.declare_parameter('relocalization_explore_speed', 0.15)
        self.declare_parameter('relocalization_explore_timeout', 25.0)
        self.declare_parameter('relocalization_explore_min_progress', 0.3)
        self.declare_parameter('relocalization_max_explore_attempts', 2)
        self.declare_parameter('relocalization_margin_min_ratio', 2.0)
        self.declare_parameter('relocalization_max_caer', 450.0)
        self.declare_parameter('relocalization_min_cluster_size', 1)
        self.declare_parameter('relocalization_max_cluster_spread_m', 1.0)
        self.declare_parameter('relocalization_max_cluster_spread_deg', 60.0)
        self.declare_parameter('relocalization_pose_clearance', 0.10)
        self.declare_parameter('relocalization_verify_timeout', 12.0)
        self.declare_parameter('relocalization_verify_min_updates', 3)
        self.declare_parameter('relocalization_candidate_check', True)
        self.declare_parameter('relocalization_candidate_median_max', 0.25)
        self.declare_parameter('relocalization_dump_dir', '')
        self.declare_parameter('relocalization_handoff_settle', 1.0)
        self.declare_parameter('relocalization_total_budget', 240.0)
        self.declare_parameter('relocalization_merge_beams', 0)
        self.declare_parameter('relocalization_min_merged_bins', 32)
        self.declare_parameter('relocalization_max_range', 0.0)
        # 雷达相对旋转中心（base_footprint）的固定偏移（m，车体系，2026-10-20 实测）。
        # 车是绕 base_footprint 转的，雷达装在离它约 0.34 m 的地方：整圈合并时必须先
        # 把每束点平移这个偏移再按当帧朝向旋转，否则合成结果会被抹成一圈拖影。
        # 传感器装在旋转中心时把这两个都设成 0.0（即旧行为）。
        self.declare_parameter('relocalization_laser_offset_x', 0.278)
        self.declare_parameter('relocalization_laser_offset_y', 0.200)
        self.declare_parameter('relocalization_scan_max_age', 2.0)
        self.declare_parameter('relocalization_handoff_cov_xy', 0.05)
        self.declare_parameter('relocalization_handoff_cov_yaw', 0.06854)

        maps_directory = self.get_parameter('maps_directory').value
        mission_file = self.get_parameter('mission_file').value or None
        web_host = str(self.get_parameter('web_host').value)
        web_token = os.environ.get('GDUT_PATROL_WEB_TOKEN', '')
        if web_host not in {'127.0.0.1', 'localhost', '::1'} and len(web_token) < 16:
            raise RuntimeError('web_token must contain at least 16 characters on LAN')

        self.map_store = MapStore(maps_directory, mission_file)
        self._panel_auth = PanelAuth()
        # 活动地图以栈环境文件为准：栈管理器换图后这里会自动跟随，
        # 不用再改 systemd 启动参数并重启（踩过"路线保存成功但一执行就报
        # map 不匹配"的坑）。参数 active_map_id 只作回退默认值。
        self._active_map_id = str(self.get_parameter('active_map_id').value)
        from_stack = self._read_stack_active_map()
        if from_stack and self.map_store.get_map(from_stack) is not None:
            self._active_map_id = from_stack
        if self.map_store.get_map(self._active_map_id) is None:
            raise RuntimeError(f'active_map_id {self._active_map_id!r} was not found')
        self._robot_radius_m = float(self.get_parameter('robot_radius_m').value)
        if not 0.0 <= self._robot_radius_m <= 2.0:
            raise RuntimeError('robot_radius_m must be between 0 and 2')
        self._runtime = PatrolRuntime()
        self._pickup_qr_settings = PickupQrSettings(
            Path.home() / '.config/gdut_patrol_pickup_qr.json')
        self._pickup_qr_scanner = PickupQrScanner(
            str(self.get_parameter('pickup_qr_camera_device').value))
        # 工位功能：配置/计数存储 + 登录会话 + 叫车调度（复用上面的导航链路）
        stations_file = self.get_parameter('stations_file').value or None
        self._station_store = StationStore(
            stations_file or os.path.join(maps_directory, 'stations.json'))
        self._sessions = SessionStore()
        # 登录限流与审计：失败次数按账号 + 来源 IP 两个维度累计
        self._login_throttle = LoginThrottle()
        self._auth_events = AuthEventLog()
        self._points_cache = None
        self._points_cache_at = 0.0
        self._station_scheduler = StationScheduler(
            self._station_store,
            self._active_map_id,
            self._station_points,
            logger=self.get_logger(),
            hold_timeout=float(
                self.get_parameter('station_hold_timeout_seconds').value),
        )
        # 定位体检：不依赖 AMCL 自身信心的外部校验
        self._tick_count = 0
        self._localization_monitor = None
        if bool(self.get_parameter('localization_check').value):
            max_range = float(
                self.get_parameter('localization_check_max_range').value)
            self._localization_monitor = LocalizationMonitor(
                self.map_store,
                self._active_map_id,
                robot_radius_m=self._robot_radius_m,
                hit_tolerance_m=float(
                    self.get_parameter('localization_check_hit_tolerance_m').value),
                good_median_m=float(
                    self.get_parameter('localization_check_good_median_m').value),
                good_hit_ratio=float(
                    self.get_parameter('localization_check_good_hit_ratio').value),
                weak_median_m=float(
                    self.get_parameter('localization_check_weak_median_m').value),
                weak_hit_ratio=float(
                    self.get_parameter('localization_check_weak_hit_ratio').value),
                beam_step=int(
                    self.get_parameter('localization_check_beam_step').value),
                min_beams=int(
                    self.get_parameter('localization_check_min_beams').value),
                max_usable_range=(None if max_range <= 0.0 else max_range),
                logger=self.get_logger(),
            )
        # 全局重定位 / 免运动更新：AMCL 未运行时服务不可用，调用时给出明确报错
        self._global_loc_service = str(
            self.get_parameter('relocalize_service').value)
        self._nomotion_service = str(
            self.get_parameter('nomotion_update_service').value)
        self._global_loc_client = self.create_client(Empty, self._global_loc_service)
        self._nomotion_client = self.create_client(Empty, self._nomotion_service)
        self._relocalize_updates_left = 0
        self._relocalize_next_at = 0.0
        self._stack_manager = None
        if bool(self.get_parameter('stack_control').value):
            self._stack_manager = StackManager(self.get_logger())
        self._state_lock = threading.RLock()
        self._commands = queue.Queue(maxsize=64)
        self._robot_pose = None
        self._nav2_available = False
        self._snapshot_cache = {}
        self._goal_handle = None
        self._goal_handle_token = None
        self._escape_active = False
        self._escape_token = None
        self._escape_status = None
        self._escape_point = None
        self._escape_handle = None
        self._home_attempt_at = 0.0
        self._home_armed = False
        self._reloc_was_active = False
        self._panel_manual_until = 0.0
        self._stop_burst_until = 0.0
        self._live_cache = None
        self._mapping_cmd_until = 0.0
        self._stopping = False
        self._released_for_shutdown = False
        self._last_map_msg = None

        self._localization_source = str(
            self.get_parameter('localization_source').value).lower()
        if self._localization_source not in {'amcl', 'slam_toolbox'}:
            raise RuntimeError(
                "localization_source must be 'amcl' or 'slam_toolbox'")
        self._last_pose_monotonic = None  # time.monotonic() of last pose update
        self._last_motion_monotonic = None  # time.monotonic() of last chassis motion

        self._action_client = ActionClient(
            self,
            NavigateToPose,
            self.get_parameter('navigate_action').value,
        )
        self.declare_parameter('spin_action', 'spin')
        self.declare_parameter('goal_alignment_enabled', True)
        self.declare_parameter('goal_alignment_tolerance_deg', 5.0)
        self.declare_parameter('goal_alignment_timeout', 15.0)
        self.declare_parameter('goal_use_travel_heading', True)
        self._spin_client = ActionClient(
            self,
            Spin,
            self.get_parameter('spin_action').value,
        )
        self._alignment_enabled = bool(self.get_parameter('goal_alignment_enabled').value)
        self._alignment_tolerance = math.radians(float(
            self.get_parameter('goal_alignment_tolerance_deg').value))
        self._alignment_timeout = float(self.get_parameter('goal_alignment_timeout').value)
        self._use_travel_heading = bool(self.get_parameter('goal_use_travel_heading').value)
        self._align_token = None
        self._spin_handle = None
        # TF 监听器两种模式都要：定位体检需要 map->激光坐标系 的变换
        self._tf_buffer = TfBuffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        if self._localization_source == 'amcl':
            self._pose_subscription = self.create_subscription(
                PoseWithCovarianceStamped,
                str(self.get_parameter('pose_topic').value),
                self._pose_callback,
                10,
            )
            self.get_logger().info(
                'Localization source: amcl (subscribing '
                f'{self.get_parameter("pose_topic").value})')
        else:
            # slam_toolbox localization publishes map->odom_combined TF and
            # /pose (PoseWithCovarianceStamped). Robot pose is read from TF so
            # the same code works no matter which backend provides the
            # transform. /pose is only used as a heartbeat here.
            self._pose_subscription = self.create_subscription(
                PoseWithCovarianceStamped,
                '/pose',
                self._pose_callback,
                10,
            )
            self.get_logger().info(
                'Localization source: slam_toolbox '
                '(pose from TF map->base_footprint, heartbeat on /pose)')
        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/initialpose',
            10,
        )
        # heartbeats for stack watchdog: /scan (sensors) and /map (slam)
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import OccupancyGrid
        self._last_scan = None          # (LaserScan, monotonic)
        self._last_check_scan = None    # (LaserScan, monotonic)
        self._scan_subscription = self.create_subscription(
            LaserScan, '/scan', self._scan_heartbeat, 5)
        check_topic = str(
            self.get_parameter('localization_check_scan_topic').value)
        if check_topic and check_topic != '/scan':
            self._check_scan_subscription = self.create_subscription(
                LaserScan, check_topic, self._check_scan_callback, 5)
        # /map 由 map_server 以 transient_local（latched）发布。用默认的 volatile
        # 订阅时，只要**本节点启动晚于地图发布**就永远收不到地图 —— 2026-10-20
        # 车上实测：重启 patrol 服务后，全局重定位预检一直报"还没收到地图（/map）"，
        # 只能靠重启导航栈让 map_server 重发一次才恢复。改成 transient_local 后
        # 迟滞消息会自动补发，重启 patrol 不再丢地图。
        from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                               ReliabilityPolicy)
        map_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._map_subscription = self.create_subscription(
            OccupancyGrid, '/map', self._map_heartbeat, map_qos)
        # Motion sensing for the AMCL motion-gate: EKF publishes
        # odom_combined at ~10 Hz even when the chassis is static, so a
        # moved-flag with a memory window tells "pose silence is normal".
        from nav_msgs.msg import Odometry
        self._last_odom_position = None
        self._motion_threshold_m = 0.05
        self._odom_subscription = self.create_subscription(
            Odometry, '/odom_combined', self._odom_callback, 10)
        self._timer = self.create_timer(0.1, self._tick)

        # ------------------------------------------------------------------
        # 全局重定位：ROS 侧接线（状态机在 relocalization.py，ROS 无关）
        # ------------------------------------------------------------------
        self._relocalization = None
        self._reloc_search = None
        self._motion_pub = None
        self._motion_command = None
        self._motion_zero_until = 0.0
        self._motion_zero_seconds = 0.5
        self._explore_active = False
        self._explore_speed = 0.12
        self._explore_reselects = 0
        self._explore_test_until = None
        self._explore_v = 0.0
        self._explore_w = 0.0
        self._explore_phase = "turn"
        self._explore_gap_angle = 0.0
        self._explore_turn_dir = 1
        self._explore_turn_hold_until = 0.0
        self._explore_reselect_at = 0.0
        self._explore_fov_deg = float(
            self.get_parameter('relocalization_explore_fov_deg').value)
        self._explore_gap_min_width = float(
            self.get_parameter('relocalization_explore_gap_min_width_m').value)
        self._explore_gap_min_range = float(
            self.get_parameter('relocalization_explore_gap_min_range_m').value)
        self._explore_front_stop = float(
            self.get_parameter('relocalization_explore_front_stop_m').value)
        self._explore_turn_rate = float(
            self.get_parameter('relocalization_explore_turn_rate').value)
        self._explore_max_reselect = int(
            self.get_parameter('relocalization_explore_max_reselect').value)
        self._explore_scan_timeout = float(
            self.get_parameter('relocalization_explore_scan_timeout').value)
        self._explore_gap_enabled = bool(
            self.get_parameter('relocalization_explore_gap_enabled').value)
        self._candidates_payload = None      # (归一化 dict, monotonic)
        self._reloc_grid = None
        self._reloc_grid_map_id = None
        self._reloc_handoff_cov_xy = float(
            self.get_parameter('relocalization_handoff_cov_xy').value)
        self._reloc_handoff_cov_yaw = float(
            self.get_parameter('relocalization_handoff_cov_yaw').value)
        if bool(self.get_parameter('relocalization_enabled').value):
            self._setup_relocalization()

        self._refresh_snapshot()

        web_directory = get_package_share_directory('gdut_patrol') + '/web'
        address = (web_host, int(self.get_parameter('web_port').value))
        self._http_server = PatrolHttpServer(
            address,
            PatrolRequestHandler,
            self,
            self.map_store,
            web_directory,
            token=web_token,
        )
        self._http_thread = threading.Thread(
            target=self._http_server.serve_forever,
            name='gdut-patrol-http',
            daemon=True,
        )
        self._http_thread.start()
        self.get_logger().info(
            f'Patrol web server listening on http://{address[0]}:{address[1]}'
        )

        # Optional: BLE GATT goto (write point index via nRF Connect etc.)
        self._ble_goto = None
        if bool(self.get_parameter('enable_ble_goto').value):
            from .ble_goto import BleGotoServer
            self._ble_goto = BleGotoServer(
                on_goto=self._ble_goto_handler,
                logger=self.get_logger(),
            )
            self._ble_goto.start()
            self.get_logger().info('BLE GOTO server started')

    def destroy_node(self):
        self._stopping = True
        scanner = getattr(self, '_pickup_qr_scanner', None)
        if scanner:
            scanner.clear()
        # 节点退出前先释放机器人：全局重定位可能正把车转着，不能让最后一条
        # cmd_vel 留在底盘上。destroy_node 由主线程调用（spin 之后），此时节点
        # 还活着，直接调用是安全的。
        machine = getattr(self, '_relocalization', None)
        if machine is not None:
            try:
                if machine.is_active():
                    machine.abort('节点退出')
                else:
                    self._reloc_stop_motion()
            except Exception as error:
                self.get_logger().error(f'退出前停止全局重定位失败: {error}')
        # Stop HTTP server first to prevent new requests
        self._http_server.shutdown()
        self._http_server.server_close()
        # Stop BLE (closes D-Bus connection)
        if self._ble_goto is not None:
            self._ble_goto.stop()
        # Finally call parent
        super().destroy_node()

    # ---- 退出时把机器人交还（2026-11-23）--------------------------------
    # 背景：网页、调度、看门狗都在本进程里。节点一挂，网页跟着没了，但 Nav2
    # 在另一个单元里继续按原目标走 —— 页面回来时显示"空闲"，车却还在动。
    # 所以退出前必须显式取消目标并钉停；取消请求要 spin 一下才真发出去，
    # 因此 main() 用自管的 spin_once 循环，而不是 rclpy.spin()。

    def release_robot_for_shutdown(self):
        """systemd stop/restart、Ctrl+C 都走这里：取消在跑的目标 + 钉停底盘。"""
        if self._released_for_shutdown:
            return
        self._released_for_shutdown = True
        self._stopping = True
        try:
            self.get_logger().warning('节点退出：取消进行中的目标并钉停底盘')
        except Exception:
            pass
        self._zero_burst(0.4)
        cancelled = []
        for name in ('_goal_handle', '_spin_handle', '_escape_handle'):
            handle = getattr(self, name, None)
            if handle is None:
                continue
            try:
                handle.cancel_goal_async()
                cancelled.append(name)
            except Exception as error:
                self.get_logger().error('退出前取消 %s 失败: %s' % (name, error))
        if cancelled:
            self._flush_actions(0.8)
        self._zero_burst(0.4)
        try:
            self.get_logger().warning(
                '节点退出：已请求取消 %s' % (cancelled or '无进行中的目标'))
        except Exception:
            pass

    def _zero_burst(self, seconds):
        """死循环式地重发零速：不依赖 tick、不需要 executor。"""
        deadline = time.monotonic() + float(seconds)
        while time.monotonic() < deadline:
            try:
                self._set_motion(0.0, 0.0)
            except Exception:
                return
            time.sleep(0.05)

    def _flush_actions(self, seconds):
        """短暂 spin，把刚发出的 cancel 请求真正送到 Nav2。"""
        deadline = time.monotonic() + float(seconds)
        while time.monotonic() < deadline and rclpy.ok():
            try:
                rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                return

    def _ble_goto_handler(self, point_index: int):
        """BLE 收到停车点编号，提交临时单点任务并复用巡逻的地图校验。

        先到先得调度：若当前有任务在执行，则新任务加入队列等待，不打断
        当前任务；/api/state 与 Web 页面实时显示任务队列。
        """
        self.get_logger().info(f'BLE goto point {point_index}')

        saved = self.map_store.load_missions()
        if not saved:
            self.get_logger().error(
                'BLE goto: no saved missions — 请先在 Web 界面添加停车点'
                '并点击“保存路线”，BLE 导航从第一个保存的路线取点')
            return
        points = saved[0].get('points', [])
        if not points:
            self.get_logger().error(
                'BLE goto: saved mission has no points — '
                '请先在 Web 界面添加停车点并保存路线')
            return
        # 蓝牙编号从 1 开始，与 Web 界面显示的停车点编号一致：
        # 发布 1 → 第 1 个停车点，发布 2 → 第 2 个停车点……
        target = point_index - 1
        if not 0 <= target < len(points):
            self.get_logger().error(
                f'BLE goto: point {point_index} out of range '
                f'(已保存路线共 {len(points)} 个停车点，编号 1..{len(points)})')
            return
        point = dict(points[target])
        mission = {
            'id': f'ble-{point_index}-{int(time.time() * 1000)}',
            'name': f'蓝牙任务-停车点{point_index}',
            'map_id': self._active_map_id,
            'repeat': 1,
            'points': [point],
        }
        try:
            result = self.start_mission(mission, patrol=False)
        except Exception as error:
            self.get_logger().error(f'BLE goto: start_mission 失败: {error}')
            return
        if result and result.get('queued'):
            self.get_logger().info(
                f'BLE goto: 停车点 {point_index} 已加入队列，等待当前任务完成'
                f' ({point.get("label") or point.get("name", "")})')
        else:
            self.get_logger().info(
                f'BLE goto: 开始前往停车点 {point_index} '
                f'({point.get("label") or point.get("name", "")})')

    def log_http(self, message):
        self.get_logger().debug(message)

    def _pose_callback(self, message):
        """Heartbeat for both AMCL (/amcl_pose) and slam_toolbox (/pose)."""
        pose = message.pose.pose
        quaternion = pose.orientation
        yaw = math.atan2(
            2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
            1.0 - 2.0 * (quaternion.y ** 2 + quaternion.z ** 2),
        )
        now_sec = self.get_clock().now().nanoseconds / 1e9
        mono_now = time.monotonic()
        if self._stack_manager is not None:
            self._stack_manager.touch_pose()
        with self._state_lock:
            self._last_pose_monotonic = mono_now
            self._robot_pose = {
                'x': pose.position.x,
                'y': pose.position.y,
                'yaw': yaw,
                'updated_at': now_sec,
            }
        self._refresh_snapshot()

    def _pose_from_tf(self):
        """Look up robot pose from the map->base_footprint TF (slam_toolbox).

        Returns (pose_dict | None, error_str | None).
        """
        try:
            trans = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', RclTime())
        except (LookupException, ExtrapolationException) as error:
            return None, str(error)
        q = trans.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y ** 2 + q.z ** 2),
        )
        return {
            'x': trans.transform.translation.x,
            'y': trans.transform.translation.y,
            'yaw': yaw,
            'updated_at': None,  # filled by caller from the node clock
        }, None

    def _refresh_snapshot(self):
        snapshot = self._runtime.snapshot()
        localization = self.localization_status()
        relocalization = self._relocalization_snapshot()
        source = getattr(self, '_localization_source', 'amcl')
        last_mono = getattr(
            self, '_last_pose_monotonic', None)
        if source == 'slam_toolbox' and getattr(self, '_tf_buffer', None) is not None:
            pose, error = self._pose_from_tf()
            with self._state_lock:
                if pose is not None:
                    pose['updated_at'] = self.get_clock().now().nanoseconds / 1e9
                    self._last_pose_monotonic = time.monotonic()
                    self._robot_pose = pose
                tf_status, tf_age = _amcl_status(self._last_pose_monotonic)
                snapshot['robot_pose'] = deepcopy(self._robot_pose)
                snapshot['nav2_available'] = self._nav2_available
                # keep the legacy 'amcl' key so the web UI keeps working
                snapshot['amcl'] = {
                    'status': tf_status,
                    'age_seconds': tf_age,
                    'source': 'slam_toolbox',
                    'error': error,
                }
                snapshot['localization'] = localization
                snapshot['relocalization'] = relocalization
                self._snapshot_cache = snapshot
            return
        with self._state_lock:
            snapshot['robot_pose'] = deepcopy(self._robot_pose)
            snapshot['nav2_available'] = self._nav2_available
            # AMCL three-state status using monotonic clock; while the
            # chassis is static a long pose age is 'idle' (motion-gated),
            # not 'stale'.
            amcl_status, amcl_age = _amcl_status(
                last_mono if last_mono is not None
                else getattr(self, '_last_amcl_monotonic', None),
                moving=self.robot_moving_recently())
            snapshot['amcl'] = {
                'status': amcl_status,
                'age_seconds': amcl_age,
                'source': 'amcl',
            }
            # 用 getattr：测试桩会在属性齐备前调用到这里
            snapshot['active_map_id'] = getattr(self, '_active_map_id', None)
            snapshot['localization'] = localization
            snapshot['relocalization'] = relocalization
            try:
                snapshot['special'] = self.map_store.load_special_points(self._active_map_id)
            except Exception:
                snapshot['special'] = {}
            self._snapshot_cache = snapshot

    def snapshot(self):
        with self._state_lock:
            return deepcopy(self._snapshot_cache)

    def _scan_heartbeat(self, message):
        self._last_scan = (message, time.monotonic())
        if self._stack_manager is not None:
            self._stack_manager.touch_scan()

    def _check_scan_callback(self, message):
        """体检专用扫描（默认 /scan_filtered，与 AMCL 用的是同一份数据）。"""
        self._last_check_scan = (message, time.monotonic())

    def _map_heartbeat(self, _message):
        with self._state_lock:
            self._last_map_msg = _message
        if self._stack_manager is not None:
            self._stack_manager.touch_map()

    def _odom_callback(self, message):
        """EKF odometry heartbeat: sense whether the chassis really moves.

        Uses the integrated position delta (twist can be zero on some
        firmware) with a small threshold to reject drift noise.  Feeds the
        stack watchdog so AMCL's motion-gated pose silence while static is
        not treated as a localization failure.
        """
        position = message.pose.pose.position
        now_mono = time.monotonic()
        quaternion = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
            1.0 - 2.0 * (quaternion.y ** 2 + quaternion.z ** 2),
        )
        with self._state_lock:
            last = self._last_odom_position
            self._last_odom_position = (position.x, position.y)
            # 全局重定位闭环用的里程计位姿（odom_combined -> base_footprint 的等效值）
            self._last_odom_pose = {
                'x': position.x, 'y': position.y, 'yaw': yaw,
                'source': 'odom_combined',
            }
            moved = (last is not None
                     and math.hypot(position.x - last[0],
                                    position.y - last[1]) > self._motion_threshold_m)
            if moved:
                self._last_motion_monotonic = now_mono
        if self._stack_manager is not None:
            self._stack_manager.touch_odom(moved)

    def robot_moving_recently(self, memory_seconds: float = 10.0):
        """True when the chassis moved within the last memory_seconds."""
        with self._state_lock:
            last = getattr(self, '_last_motion_monotonic', None)
        return (last is not None
                and time.monotonic() - last <= memory_seconds)

    # ------------------------------------------------------------------
    # 活动地图跟随栈环境文件
    # ------------------------------------------------------------------

    def _read_stack_active_map(self):
        """读栈环境文件里的 ACTIVE_MAP；读不到返回 None。

        与 stack_manager 写文件的格式保持一致（ACTIVE_MAP=<map_id>），
        解析上容忍注释、引号与空格。
        """
        path = str(self.get_parameter('stack_env_file').value or '').strip()
        if not path:
            return None
        try:
            text = Path(path).read_text(encoding='utf-8')
        except OSError:
            return None
        for line in text.splitlines():
            line = line.strip()
            if not line or line.startswith('#') or '=' not in line:
                continue
            key, _, value = line.partition('=')
            if key.strip() != 'ACTIVE_MAP':
                continue
            candidate = value.strip().strip('"').strip("'")
            if candidate:
                return candidate
        return None

    def _refresh_active_map(self):
        """对齐栈环境里的 ACTIVE_MAP；任务进行中不换图，等它结束。"""
        candidate = self._read_stack_active_map()
        if not candidate or candidate == self._active_map_id:
            return
        if self._runtime.status not in TERMINAL_STATES:
            return  # 任务进行中，等结束再切
        if self.map_store.get_map(candidate) is None:
            self.get_logger().warning(
                f'栈环境里的 ACTIVE_MAP={candidate!r} 找不到对应地图，'
                f'继续使用 {self._active_map_id!r}')
            return
        previous = self._active_map_id
        self._active_map_id = candidate
        self._points_cache = None
        self._points_cache_at = 0.0
        self._station_scheduler.set_active_map(candidate)
        if self._localization_monitor is not None:
            self._localization_monitor.set_active_map(candidate)
        self.get_logger().warning(
            f'活动地图已跟随栈环境切换: {previous} -> {candidate}')
        self._refresh_snapshot()

    # ------------------------------------------------------------------
    # 定位体检（ROS 线程）：独立判断当前位姿是否可信
    # ------------------------------------------------------------------

    def _freshest_scan(self):
        """取最新一帧激光：优先体检专用话题（默认 /scan_filtered），否则退回 /scan。"""
        entry = self._freshest_scan_entry()
        return None if entry is None else entry[0]

    def _freshest_scan_entry(self):
        """最新一帧激光及其到达时刻 (message, monotonic)。"""
        best = None
        best_at = -1.0
        for entry in (getattr(self, '_last_check_scan', None),
                      getattr(self, '_last_scan', None)):
            if entry is None:
                continue
            message, received_at = entry
            if received_at > best_at:
                best, best_at = message, received_at
        if best is None:
            return None
        return best, best_at

    def _lookup_frame_pose(self, frame_id, reference='map'):
        """查 TF 得到 frame_id 在 reference 下的 (x, y, yaw)；查不到返回 None。"""
        if not frame_id:
            return None
        try:
            transform = self._tf_buffer.lookup_transform(
                reference, frame_id, RclTime())
        except Exception:
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2))
        return (translation.x, translation.y, yaw)

    def _localization_tick(self):
        # 位姿优先取 TF（map->base_footprint）：AMCL 在车静止时不会更新 /amcl_pose
        # （update_min_d/a 门控），而 map->odom 变换是持续发布的，只有 TF 是当前值。
        # 实测踩过这个坑：/amcl_pose 会陈旧到几分钟。
        pose = self._lookup_frame_pose('base_footprint')
        if pose is None:
            with self._state_lock:
                robot = deepcopy(self._robot_pose)
            if robot:
                pose = (robot['x'], robot['y'], robot.get('yaw', 0.0))
        scan = self._freshest_scan()
        laser_pose = None
        if scan is not None:
            laser_pose = self._lookup_frame_pose(scan.header.frame_id)
        self._localization_monitor.update(pose, scan, laser_pose)

    def localization_status(self, _payload=None):
        # 用 getattr：__init__ 期间和测试桩都会在属性齐备前调用到这里
        monitor = getattr(self, '_localization_monitor', None)
        if monitor is None:
            return {'enabled': False}
        status = monitor.status()
        status['enabled'] = True
        status['relocalize_service'] = getattr(self, '_global_loc_service', '')
        client = getattr(self, '_global_loc_client', None)
        status['service_ready'] = bool(
            client.service_is_ready()) if client is not None else False
        status['pending_updates'] = getattr(self, '_relocalize_updates_left', 0)
        return status

    # ------------------------------------------------------------------
    # 全局重定位（显式恢复；绝不在导航途中自动触发）
    # ------------------------------------------------------------------

    def relocalize(self, payload):
        return self._submit_command('relocalize', payload or {})

    def _execute_relocalize(self, payload):
        """global: 让 AMCL 把粒子铺满整张地图；nomotion: 只强制更新当前扫描。"""
        payload = payload or {}
        mode = str(payload.get('mode') or 'global').strip().lower()
        if mode not in ('global', 'nomotion'):
            raise ValueError('mode 必须是 global 或 nomotion')
        try:
            updates = int(payload.get('updates', 8))
        except (TypeError, ValueError):
            raise ValueError('updates 必须是整数')
        updates = max(0, min(30, updates))
        result = {'mode': mode, 'requested_updates': updates}
        if mode == 'global':
            if not self._global_loc_client.service_is_ready():
                raise RuntimeError(
                    'AMCL 未就绪，找不到服务 ' + self._global_loc_service
                    + '（请确认导航栈已启动）')
            self._global_loc_client.call_async(Empty.Request())
            self.get_logger().warning(
                '管理员触发全局重定位：粒子已铺满地图，随后连续强制更新')
        self._relocalize_updates_left = updates
        self._relocalize_next_at = time.monotonic()
        return result

    def _pump_relocalize(self):
        """全局重定位后连续请求免运动更新，让 AMCL 在静止时也能收敛。"""
        if self._relocalize_updates_left <= 0:
            return
        if time.monotonic() < self._relocalize_next_at:
            return
        self._relocalize_updates_left -= 1
        self._relocalize_next_at = time.monotonic() + 0.5
        if self._nomotion_client.service_is_ready():
            self._nomotion_client.call_async(Empty.Request())
        else:
            self._relocalize_updates_left = 0
            self.get_logger().warning(
                '无法强制 AMCL 更新：服务不可用 ' + self._nomotion_service)

    # ------------------------------------------------------------------
    # 全局重定位流程（整圈 → 搜索 → 判唯一性 → 探索 → 交接 → 体检复核）
    #
    # 分工：状态机与判定规则全在 relocalization.py（ROS 无关、可单测），
    # 这里只做接线 —— 运动通道、实测位姿、激光、搜索后端、位姿发布、体检读取。
    # 状态机由 _tick() 推进（ROS 线程），HTTP 线程只读状态 / 投命令。
    # ------------------------------------------------------------------

    def _setup_relocalization(self):
        from sensor_msgs.msg import LaserScan
        self._reloc_service_name = str(
            self.get_parameter('relocalization_service').value)
        self._reloc_candidates_topic = str(
            self.get_parameter('relocalization_candidates_topic').value)
        self._reloc_scan_topic = str(
            self.get_parameter('relocalization_scan_topic').value)
        self._reloc_scan_frame = str(
            self.get_parameter('relocalization_scan_frame').value)
        self._reloc_require_scan_subscriber = bool(
            self.get_parameter('relocalization_require_scan_subscriber').value)
        self._reloc_scan_max_age = float(
            self.get_parameter('relocalization_scan_max_age').value)
        self._reloc_pose_source = str(
            self.get_parameter('relocalization_pose_source').value).lower()
        if self._reloc_pose_source not in {'odom', 'map'}:
            raise RuntimeError(
                "relocalization_pose_source must be 'odom' or 'map'")
        # Nav2 的 spin 动作在本车参数文件里是注释状态（max_rotational_vel /
        # accel 都没标定），所以运动通道只走 Twist：停车即时、不依赖行为服务器。
        backend = str(
            self.get_parameter('relocalization_rotation_backend').value).lower()
        if backend != 'cmd_vel':
            raise RuntimeError(
                "relocalization_rotation_backend only supports 'cmd_vel'")
        self._reloc_cmd_vel_topic = str(
            self.get_parameter('relocalization_cmd_vel_topic').value)
        # 一轮 SEARCH 是否问两次（单帧 + 整圈合并）；关掉 = 旧行为
        self._reloc_search_single_frame = bool(
            self.get_parameter('relocalization_search_single_frame').value)

        self._motion_pub = self.create_publisher(Twist, self._reloc_cmd_vel_topic, 10)
        self._mapping_cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # 诊断：单独跑 4 秒间隙跟随探索（不触发重定位），用于在障碍前验证不撞墙
        self._explore_test_service = self.create_service(
            Trigger, '/relocalization/explore_test', self._handle_explore_test)
        self._reloc_scan_pub = self.create_publisher(
            LaserScan, self._reloc_scan_topic, 5)
        self._reloc_client = self.create_client(Trigger, self._reloc_service_name)
        self._reloc_candidates_subscription = self.create_subscription(
            String, self._reloc_candidates_topic, self._candidates_callback, 10)
        self._reloc_search = CbglSearchClient(
            self,
            self._reloc_scan_pub,
            self._reloc_client,
            self._candidates_entry,
            service_name=self._reloc_service_name,
            candidates_topic=self._reloc_candidates_topic,
            candidates_grace=float(self.get_parameter(
                'relocalization_candidates_grace').value),
            logger=self.get_logger(),
        )
        self._relocalization = RelocalizationController(
            precheck=self._relocalization_precheck,
            rotate_start=self._reloc_rotate_start,
            drive_start=self._reloc_drive_start,
            stop_motion=self._reloc_stop_motion,
            measured_pose=self._reloc_measured_pose,
            scan_provider=self._reloc_scan_provider,
            search=self._reloc_search,
            pose_publisher=self._reloc_publish_pose,
            health=self.localization_status,
            map_grid=self._reloc_map_grid,
            logger=self.get_logger(),
            rotation_rate=float(self.get_parameter('relocalization_rotation_rate').value),
            rotation_target_deg=float(self.get_parameter(
                'relocalization_rotation_target_deg').value),
            rotation_timeout=float(self.get_parameter(
                'relocalization_rotation_timeout').value),
            rotation_settle=float(self.get_parameter(
                'relocalization_rotation_settle').value),
            pose_timeout=float(self.get_parameter('relocalization_pose_timeout').value),
            scan_timeout=float(self.get_parameter('relocalization_scan_timeout').value),
            max_yaw_jumps=int(self.get_parameter(
                'relocalization_max_yaw_jumps').value),
            search_timeout=float(self.get_parameter(
                'relocalization_search_timeout').value),
            search_publish_settle=float(self.get_parameter(
                'relocalization_search_publish_settle').value),
            search_single_frame=self._reloc_search_single_frame,
            explore_distance=float(self.get_parameter(
                'relocalization_explore_distance').value),
            explore_speed=float(self.get_parameter(
                'relocalization_explore_speed').value),
            explore_timeout=float(self.get_parameter(
                'relocalization_explore_timeout').value),
            explore_min_progress=float(self.get_parameter(
                'relocalization_explore_min_progress').value),
            max_explore_attempts=int(self.get_parameter(
                'relocalization_max_explore_attempts').value),
            margin_min_ratio=float(self.get_parameter(
                'relocalization_margin_min_ratio').value),
            max_caer=float(self.get_parameter('relocalization_max_caer').value),
            min_cluster_size=int(self.get_parameter(
                'relocalization_min_cluster_size').value),
            max_cluster_spread_m=float(self.get_parameter(
                'relocalization_max_cluster_spread_m').value),
            max_cluster_spread_deg=float(self.get_parameter(
                'relocalization_max_cluster_spread_deg').value),
            pose_clearance_m=float(self.get_parameter(
                'relocalization_pose_clearance').value),
            verify_timeout=float(self.get_parameter(
                'relocalization_verify_timeout').value),
            verify_min_updates=int(self.get_parameter(
                'relocalization_verify_min_updates').value),
            candidate_check=bool(self.get_parameter(
                'relocalization_candidate_check').value),
            candidate_median_max=float(self.get_parameter(
                'relocalization_candidate_median_max').value),
            dump_dir=str(self.get_parameter('relocalization_dump_dir').value),
            map_pose=self._reloc_map_pose,
            handoff_settle=float(self.get_parameter(
                'relocalization_handoff_settle').value),
            total_budget=float(self.get_parameter('relocalization_total_budget').value),
            merge_beams=int(self.get_parameter('relocalization_merge_beams').value),
            min_merged_bins=int(self.get_parameter(
                'relocalization_min_merged_bins').value),
            max_range=float(self.get_parameter('relocalization_max_range').value),
            scan_frame=self._reloc_scan_frame,
            laser_offset_x=float(self.get_parameter(
                'relocalization_laser_offset_x').value),
            laser_offset_y=float(self.get_parameter(
                'relocalization_laser_offset_y').value),
        )
        self.get_logger().info(
            '全局重定位已启用：搜索服务 %s，候选话题 %s，合并扫描 %s，运动话题 %s'
            % (self._reloc_service_name, self._reloc_candidates_topic,
               self._reloc_scan_topic, self._reloc_cmd_vel_topic))
        self.get_logger().info(
            '全局重定位搜索输入：%s'
            % ('单帧 + 整圈合并（一轮问后端两次，取更可信者）'
               if self._reloc_search_single_frame else '仅整圈合并（一轮问一次）'))

    def _relocalization_active(self):
        machine = getattr(self, '_relocalization', None)
        return bool(machine is not None and machine.is_active())

    # ---- 运动通道（只在 ROS 线程调用：状态机由 _tick 推进、中止走命令队列）----

    def _set_motion(self, linear, angular):
        """记录并立刻发布一帧速度；停车时还会在随后 0.5 秒里反复发 0。"""
        stopping = (float(linear) == 0.0 and float(angular) == 0.0)
        with self._state_lock:
            self._motion_command = (float(linear), float(angular))
            self._motion_zero_until = (time.monotonic() + self._motion_zero_seconds
                                       if stopping else 0.0)
        self._publish_motion_once()

    def _publish_motion_once(self):
        publisher = getattr(self, '_motion_pub', None)
        if publisher is None:
            return
        with self._state_lock:
            command = self._motion_command or (0.0, 0.0)
        message = Twist()
        message.linear.x = command[0]
        message.angular.z = command[1]
        publisher.publish(message)

    def _hard_stop_now(self, seconds=1.2):
        """取消任务先钉死底盘指令：向 /cmd_vel 连发零速约 1.2 秒，
        覆盖 Nav2 取消确认前 controller 的残余指令；内部运动（重定位/探索）同时停车。
        这是软停网的补充，不能替代实体急停。"""
        try:
            self._set_motion(0.0, 0.0)
        except Exception:
            pass
        self._stop_burst_until = time.monotonic() + float(seconds)
        try:
            self._mapping_cmd_pub.publish(Twist())
        except Exception as error:
            self.get_logger().warning('硬停车指令发布失败: %s' % error)

    def _pump_motion(self):
        """按 tick 频率重复发布当前速度指令（底盘一般有指令超时会自己停）。"""
        publisher = getattr(self, '_motion_pub', None)
        if publisher is None:
            return
        with self._state_lock:
            command = self._motion_command
            zero_until = self._motion_zero_until
        if command is None:
            return
        if command == (0.0, 0.0) and time.monotonic() > zero_until:
            with self._state_lock:
                self._motion_command = None
            return
        self._publish_motion_once()

    def _reloc_rotate_start(self, rate):
        self.get_logger().warning(
            '全局重定位：原地旋转 %.2f rad/s（约 %.0f°/s），按实测角度闭环停车'
            % (rate, math.degrees(rate)))
        self._set_motion(0.0, rate)

    def _reloc_drive_start(self, speed):
        if not getattr(self, "_explore_gap_enabled", False):
            self.get_logger().info(
                '全局重定位：直行探索 %.2f m/s（按实测距离闭环停车）' % speed)
            self._set_motion(speed, 0.0)
            return
        self._explore_speed = max(0.05, min(float(speed), 0.2))
        self._explore_test_until = None
        self._explore_active = True
        self._explore_reselects = 0
        self._explore_v = 0.0
        self._explore_w = 0.0
        self._explore_phase = "turn"
        self._explore_gap_angle = 0.0
        self._explore_turn_hold_until = 0.0
        self._explore_reselect_at = 0.0
        self.get_logger().warning(
            '全局重定位：间隙跟随探索（%.2f m/s，激光选向，前方障碍前停车）'
            % self._explore_speed)
        self._explore_tick()

    def _reloc_stop_motion(self):
        self._explore_active = False
        self._explore_v = 0.0
        self._explore_w = 0.0
        self._set_motion(0.0, 0.0)

    # ---- 探索执行器（ISSUE-001 / B+D）：每 100 ms 用激光重选方向 ----

    def _handle_explore_test(self, request, response):
        if getattr(self, '_explore_active', False):
            response.success = False
            response.message = '探索已经在运行'
            return response
        self._explore_speed = max(0.05, min(self._explore_speed, 0.12))
        self._explore_reselects = 0
        self._explore_active = True
        self._explore_test_until = time.monotonic() + 4.0
        response.success = True
        response.message = '间隙跟随探索 4 秒：激光选向，前方障碍前停车'
        self.get_logger().warning('诊断：间隙跟随探索测试 4 秒')
        return response

    def _explore_front_distance(self, scan):
        """车头 ±12° 内最近的有效回波，用于「看到才走」。"""
        best = None
        for index, value in enumerate(getattr(scan, "ranges", None) or []):
            angle = scan.angle_min + index * scan.angle_increment
            if abs(angle) > math.radians(12.0):
                continue
            try:
                distance = float(value)
            except (TypeError, ValueError):
                continue
            if (not math.isfinite(distance) or distance < scan.range_min
                    or distance > scan.range_max):
                continue
            if best is None or distance < best:
                best = distance
        return math.inf if best is None else best

    def _explore_stop(self, reason, blocked=False):
        self._explore_active = False
        self._explore_test_until = None
        self._explore_v = 0.0
        self._explore_w = 0.0
        self._set_motion(0.0, 0.0)
        self.get_logger().warning("探索停止：%s" % reason)
        if blocked:
            machine = getattr(self, "_relocalization", None)
            if machine is not None:
                try:
                    machine.abort("探索被挡住：%s" % reason)
                except Exception as error:
                    self.get_logger().error("中止重定位失败: %s" % error)

    def _explore_command(self, target_v, target_w, dv=0.02, dw=0.12):
        """按周期限幅逼近目标速度：避免 0→0.12 m/s 这种硬切造成的顿挫。"""
        v = ramp_value(self._explore_v, target_v, dv)
        w = ramp_value(self._explore_w, target_w, dw)
        self._explore_v = v
        self._explore_w = w
        if abs(v) < 0.005 and abs(w) < 0.01:
            self._set_motion(0.0, 0.0)
        else:
            self._set_motion(v, w)

    def _explore_reselect(self, now):
        """重选次数按 1 秒节流，避免 100 ms 一次把机会瞬间用完。"""
        if now - getattr(self, "_explore_reselect_at", 0.0) < 1.0:
            return False
        self._explore_reselect_at = now
        self._explore_reselects += 1
        return True

    def _explore_tick(self):
        if not getattr(self, "_explore_active", False):
            return
        now = time.monotonic()
        until = getattr(self, "_explore_test_until", None)
        if until is not None and now > until:
            self._explore_stop("探索测试到时")
            return
        entry = self._freshest_scan_entry()
        if entry is None or (now - entry[1]) > self._explore_scan_timeout:
            self._explore_stop("激光数据超时", blocked=True)
            return
        scan = entry[0]
        gap = choose_gap(
            scan.ranges, scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max,
            fov_deg=self._explore_fov_deg,
            min_gap_width_m=self._explore_gap_min_width,
            min_range_m=self._explore_gap_min_range)
        if not gap["found"]:
            if now - self._explore_turn_hold_until >= 0.8:
                self._explore_turn_dir = 1 if gap["fallback_angle"] >= 0 else -1
                self._explore_turn_hold_until = now + 0.8
            if (self._explore_reselect(now)
                    and self._explore_reselects > self._explore_max_reselect):
                self._explore_stop("周围没有可安全进入的间隙", blocked=True)
                return
            self._explore_phase = "turn"
            self._explore_command(0.0, self._explore_turn_dir * self._explore_turn_rate,
                                  0.1, 0.2)
            return
        angle = gap["angle"]
        self._explore_gap_angle = 0.6 * self._explore_gap_angle + 0.4 * angle
        smooth = self._explore_gap_angle
        front = self._explore_front_distance(scan)
        if self._explore_phase == "drive" and abs(smooth) > 0.30:
            self._explore_phase = "turn"
        elif self._explore_phase == "turn" and abs(smooth) < 0.10:
            self._explore_phase = "drive"
        if self._explore_phase == "turn":
            rate = max(-self._explore_turn_rate, min(self._explore_turn_rate, 1.5 * smooth))
            if abs(rate) < 0.15:
                rate = 0.15 if smooth >= 0 else -0.15
            self._explore_command(0.0, rate, 0.1, 0.2)
            return
        if front < self._explore_front_stop:
            if self._explore_reselect(now):
                self.get_logger().warning(
                    "探索：前方 %.2f m 有障碍，停车重选（第 %d 次）"
                    % (front, self._explore_reselects))
                if self._explore_reselects > self._explore_max_reselect:
                    self._explore_stop("前方反复被挡", blocked=True)
                    return
                self._explore_phase = "turn"
                self._explore_turn_dir = 1 if smooth >= 0 else -1
            self._explore_command(0.0, 0.0, 0.15, 0.4)
            return
        scale = max(0.3, min(1.0, (front - self._explore_front_stop) / 0.4))
        target_v = self._explore_speed * scale
        target_w = 0.0 if abs(smooth) < 0.03 else max(-0.6, min(0.6, 1.2 * smooth))
        self._explore_command(target_v, target_w, 0.02, 0.12)

    # ---- 实测位姿 / 激光 ----

    def _reloc_reference_frames(self):
        """闭环用的参考坐标系优先级。

        `odom_combined` 是 EKF 输出（与 `odom` 之间还有一条静态变换，链更短）；
        `map` 系只在显式要求时才用（见 `_reloc_measured_pose` 的说明）。
        """
        if getattr(self, '_reloc_pose_source', 'odom') == 'map':
            return ('map', 'odom_combined')
        return ('odom_combined', 'odom', 'map')

    def _reloc_measured_pose(self):
        """给重定位流程用的实测位姿。

        默认取 `odom_combined -> base_footprint`（EKF 轮式里程计）而不是
        `map -> base_footprint`：整圈闭环与合并只需要**相对运动**，而 AMCL 在
        重定位过程中粒子会整体跳变，map 系的差分会把 AMCL 的跳变当成"车转了"。
        需要跟随论文口径时可把 `relocalization_pose_source` 改成 `map`。
        """
        for reference in self._reloc_reference_frames():
            pose = self._lookup_frame_pose('base_footprint', reference)
            if pose is not None:
                return {'x': pose[0], 'y': pose[1], 'yaw': pose[2],
                        'source': reference}
        with self._state_lock:
            odom = getattr(self, '_last_odom_pose', None)
        return dict(odom) if odom else None

    def _lookup_frame_pose_at(self, frame_id, reference, stamp):
        """按时间戳查 TF（比"查最新"更接近那一帧激光的真实姿态）。"""
        if not frame_id or stamp is None:
            return None
        try:
            transform = self._tf_buffer.lookup_transform(
                reference, frame_id,
                RclTime(seconds=int(stamp.sec), nanoseconds=int(stamp.nanosec)))
        except Exception:
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2))
        return (translation.x, translation.y, yaw)

    def _reloc_map_pose(self):
        """参考帧的 map 位姿（诊断转储用；AMCL 没定位时返回 None）。"""
        pose = self._lookup_frame_pose('base_footprint', 'map')
        if pose is None:
            return None
        return {'x': pose[0], 'y': pose[1], 'yaw': pose[2]}

    def _reloc_scan_provider(self):
        """给重定位流程的激光样本：返回 (scan, 该帧时刻的位姿)。

        位姿优先按**这一帧的时间戳**查 TF（比"查最新"更接近激光真正扫过的那一刻，
        旋转中两者能差好几度），查不到再退回当前实测位姿。
        """
        entry = self._freshest_scan_entry()
        if entry is None:
            return None
        scan, _received_at = entry
        reference = self._reloc_reference_frames()[0]
        stamp = getattr(getattr(scan, 'header', None), 'stamp', None)
        pose = self._lookup_frame_pose_at('base_footprint', reference, stamp)
        if pose is not None:
            pose = {'x': pose[0], 'y': pose[1], 'yaw': pose[2],
                    'source': reference + '@stamp'}
        else:
            pose = self._reloc_measured_pose()
        if pose is None:
            return None
        return (scan, pose)

    # ---- 地图栅格（判"位姿是否在自由空间"）----

    def _reloc_map_grid(self):
        map_id = getattr(self, '_active_map_id', None)
        if self._reloc_grid is not None and self._reloc_grid_map_id == map_id:
            return self._reloc_grid
        item = self.map_store.grid_item(map_id)
        self._reloc_grid = MapGrid(item)
        self._reloc_grid_map_id = map_id
        return self._reloc_grid

    # ---- 搜索后端结果 / 位姿交接 ----

    def _candidates_callback(self, message):
        """候选话题（std_msgs/String 的 JSON）：解析后带单调时间戳存起来。"""
        parsed = parse_candidates_json(getattr(message, 'data', ''))
        if parsed is None:
            self.get_logger().warning('候选话题内容不是合法 JSON，已忽略')
            return
        with self._state_lock:
            self._candidates_payload = (parsed, time.monotonic())

    def _candidates_entry(self):
        with self._state_lock:
            return self._candidates_payload

    def _reloc_handoff_covariance(self):
        """小协方差：搜索后端给的是实测 6cm 级的答案，不是人手点的初值。"""
        covariance = [0.0] * 36
        covariance[0] = self._reloc_handoff_cov_xy
        covariance[7] = self._reloc_handoff_cov_xy
        covariance[35] = self._reloc_handoff_cov_yaw
        return covariance

    def _reloc_publish_pose(self, x, y, yaw):
        """把搜索到的位姿发到 /initialpose，交给 AMCL 接管跟踪。

        **不**在这里发布 map->odom：那是 AMCL 的职责，两个发布者会互相打架。
        """
        yaw = _normalize_yaw(float(yaw))
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        # 时间戳必须留 0（= 让 AMCL 取最新 TF）。
        # 用 now() 会比 TF 略新，AMCL 报 "Failed to transform initial pose in time
        # (extrapolation into the future)" 并**静默丢弃**这次位姿 —— 2026-11-13 实测
        # 一次运行里出现 60 次，交接看似成功、verify 却必然 weak/lost。
        message.header.stamp.sec = 0
        message.header.stamp.nanosec = 0
        message.pose.pose.position.x = float(x)
        message.pose.pose.position.y = float(y)
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)
        message.pose.covariance = self._reloc_handoff_covariance()
        self._initial_pose_pub.publish(message)
        self.get_logger().warning(
            '全局重定位：已发布 /initialpose (%.3f, %.3f, %.1f°)，协方差 %.3f/%.3f'
            % (x, y, math.degrees(yaw), self._reloc_handoff_cov_xy,
               self._reloc_handoff_cov_yaw))

    # ---- 预检：任何一条不满足都明确拒绝，绝不动车 ----

    def _relocalization_precheck(self):
        """返回 None 表示可以开始；返回字符串 = 拒绝原因（中文，直接给操作员看）。

        注意：本回调由状态机的 start() 在**状态已切到 precheck（活动态）之后**
        调用，所以这里**不能**再判断"是否已有流程在跑"——那个判断由 start() 自己
        的守卫完成，且会给出带状态名的准确消息。2026-10-20 车上实测：本函数原先
        第一句就是 `_relocalization_active()`，于是每次点击都被自己拒绝（409
        「已有全局重定位正在进行」），真实流程根本起不来。已删除该句。
        """
        if self._stopping:
            return '节点正在退出，不接受新的全局重定位'
        if self._runtime.status not in TERMINAL_STATES:
            return ('有巡逻任务在进行中（%s），请先取消或等它结束'
                    % self._runtime.status)
        try:
            active_jobs = (self._station_scheduler.admin_snapshot()
                           .get('active_jobs') or [])
        except Exception:
            active_jobs = []
        if active_jobs:
            return ('有工位叫车任务在进行中（%s），请先处理完再重定位'
                    % active_jobs[0]['id'])
        if not self._nav2_available:
            return '导航栈未就绪：navigate_to_pose 服务不可用（请先启动导航栈）'
        if self._localization_monitor is None:
            return ('定位体检未启用（localization_check=false），'
                    '重定位结果无法复核，拒绝执行')
        with self._state_lock:
            map_message = self._last_map_msg
        if map_message is None:
            return '还没收到地图（/map）：请确认导航栈已启动、map_server 已发布地图'
        if self.map_store.get_map(self._active_map_id) is None:
            return '活动地图 %s 不存在' % self._active_map_id
        entry = self._freshest_scan_entry()
        if entry is None:
            return '还没收到激光（/scan 与体检话题都没有数据）'
        age = time.monotonic() - entry[1]
        if age > self._reloc_scan_max_age:
            return '激光数据陈旧（%.1f 秒前的帧），请确认雷达正常' % age
        client = getattr(self, '_reloc_client', None)
        if client is None or not client.service_is_ready():
            return ('搜索后端未就绪：找不到服务 %s（请先启动 cbgl_ros2 节点）'
                    % self._reloc_service_name)
        publisher = getattr(self, '_reloc_scan_pub', None)
        if self._reloc_require_scan_subscriber and publisher is not None:
            subscribers = int(publisher.get_subscription_count())
            if subscribers < 1:
                return ('合并扫描话题 %s 没有订阅者：搜索后端不会用到整圈合并扫描'
                        '（它会拿自己的单帧），整圈就白转了。请用 scan_topic:=%s '
                        '启动 cbgl_ros2，或把 relocalization_scan_topic 指到它实际'
                        '订阅的话题' % (self._reloc_scan_topic, self._reloc_scan_topic))
        if self._reloc_measured_pose() is None:
            return ('拿不到实测位姿：TF（odom_combined/map -> base_footprint）'
                    '与 /odom_combined 都没有可用数据')
        return None

    # ---- 状态 / 接口（HTTP 线程只读这里）----

    def _relocalization_snapshot(self):
        machine = getattr(self, '_relocalization', None)
        if machine is None:
            return {'enabled': False}
        status = machine.status()
        status['enabled'] = True
        search = getattr(self, '_reloc_search', None)
        if search is not None:
            status.update(search.status())
        status['cmd_vel_topic'] = getattr(self, '_reloc_cmd_vel_topic', '')
        status['scan_topic'] = getattr(self, '_reloc_scan_topic', '')
        # 注意别覆盖状态机自己报的 pose_source（那是"上一次实际用了哪个坐标系"）
        status['pose_source_config'] = getattr(self, '_reloc_pose_source', '')
        with self._state_lock:
            entry = self._candidates_payload
        status['candidates_age'] = (None if entry is None
                                    else round(time.monotonic() - entry[1], 2))
        status['handoff_covariance'] = {
            'xy': self._reloc_handoff_cov_xy,
            'yaw': self._reloc_handoff_cov_yaw,
        }
        return status

    def start_relocalization(self, payload):
        """管理员显式启动（会动车）。预检不过时抛 RuntimeError → HTTP 409。"""
        if self._relocalization is None:
            raise NotImplementedError('全局重定位未启用')
        return self._submit_command('relocalization_start', payload or {})

    def abort_relocalization(self, payload=None):
        if self._relocalization is None:
            raise NotImplementedError('全局重定位未启用')
        return self._submit_command('relocalization_abort', payload or {})

    def relocalization_status(self, _payload=None):
        return self._relocalization_snapshot()

    # ------------------------------------------------------------------
    # 工位：停车点索引与叫车任务提交（只在 ROS 线程上执行）
    # ------------------------------------------------------------------

    def _station_points(self, ttl=2.0):
        """当前地图上所有已保存停车点 {point_id: point}，带 TTL 缓存。

        工位绑定与叫车派发都以此为准：停车点被删除后，相关工位会收到
        “停车点不存在”的明确提示，而不是把无效目标发给 Nav2。
        """
        now = time.monotonic()
        if (self._points_cache is not None
                and now - self._points_cache_at < ttl):
            return self._points_cache
        index = {}
        try:
            missions = self.map_store.load_missions()
        except Exception as error:
            self.get_logger().warning(f'station points: 读取路线失败: {error}')
            missions = []
        for mission in missions:
            if mission.get('map_id') != self._active_map_id:
                continue
            for point in mission.get('points', []):
                point_id = point.get('id')
                if point_id:
                    index.setdefault(point_id, point)
        self._points_cache = index
        self._points_cache_at = now
        return index

    def _station_submit(self, mission, await_ack=True):
        """把工位叫车任务交给 PatrolRuntime。

        与 /api/mission/start 走完全相同的校验（地图、安全净空、坐标范围），
        因此工位叫车不会绕过既有的停车点安全检查。
        """
        if self._relocalization_active():
            raise RuntimeError(
                '全局重定位进行中（车正在原地整圈/探索），暂不接受工位叫车')
        validated = validate_mission(
            mission, self.map_store, clearance_m=self._robot_radius_m)
        if validated['map_id'] != self._active_map_id:
            raise ValueError('工位任务的停车点不属于当前地图')
        settings = getattr(self, '_pickup_qr_settings', None)
        if await_ack and settings is not None and settings.snapshot()['enabled']:
            # 单点任务经 validate_mission 后会被重新编号，使用原地图点位名称。
            point = mission['points'][0]
            expected = str(point.get('label') or point.get('name') or '').strip()
            if not expected:
                raise ValueError('取货停车点没有可核验的名称')
            validated['pickup_qr_expected'] = expected
        result = self._runtime.start(validated, await_ack=await_ack)
        self._home_armed = True
        return result

    # ------------------------------------------------------------------
    # 工位端接口（HTTP 线程调用）：station_id 只来自服务端会话
    # ------------------------------------------------------------------

    def _audit(self, result, username='', client_ip='', detail=''):
        """登录审计：同时写服务日志与内存事件表。"""
        self._auth_events.add(result, username, client_ip, detail)
        message = (
            f'auth {result} user={username or "-"} ip={client_ip or "-"} {detail}')
        if result in ('failure', 'locked'):
            self.get_logger().warning(message)
        else:
            self.get_logger().info(message)

    def station_login(self, username, password, client_ip=''):
        """工位登录：限流检查 → 校验密码 → 签发会话；全过程留审计。"""
        username = str(username or '').strip()
        client_ip = str(client_ip or '').strip()
        try:
            self._login_throttle.check(username, client_ip)
        except LoginThrottled as error:
            self._audit('locked', username, client_ip,
                        f'仍在锁定期，拒绝登录（还需 {error.retry_after} 秒）')
            raise
        station = self._station_store.authenticate(username, password)
        if station is None:
            outcome = self._login_throttle.record_failure(username, client_ip)
            if outcome['locked_seconds'] > 0:
                self._audit(
                    'locked', username, client_ip,
                    f'连续失败 {outcome["failures"]} 次，锁定 '
                    f'{int(outcome["locked_seconds"])} 秒')
                raise LoginThrottled(
                    '登录失败次数过多，账号已临时锁定',
                    outcome['locked_seconds'])
            self._audit('failure', username, client_ip,
                        f'账号或密码错误（连续失败 {outcome["failures"]} 次）')
            raise AuthenticationFailed('账号或密码错误')
        self._login_throttle.record_success(username, client_ip)
        token, expires_at = self._sessions.create(ROLE_STATION, station['id'])
        self._audit('success', username, client_ip,
                    f'登录成功：{station["name"]}')
        return {
            'token': token,
            'role': ROLE_STATION,
            'station_id': station['id'],
            'station_name': station['name'],
            'expires_at': expires_at,
        }

    # ------------------------------------------------------------------
    # 管理端：登录安全视图与解锁
    # ------------------------------------------------------------------

    def auth_snapshot(self, _payload=None):
        return {
            'events': self._auth_events.recent(30),
            'locks': self._login_throttle.locked_entries(),
            'policy': {
                'min_password_length': MIN_PASSWORD_LENGTH,
                'max_failures': LOGIN_MAX_FAILURES,
                'ip_max_failures': LOGIN_IP_MAX_FAILURES,
                'base_lock_seconds': LOGIN_BASE_LOCK_SECONDS,
                'max_lock_seconds': LOGIN_MAX_LOCK_SECONDS,
            },
        }

    def unlock_login(self, payload):
        payload = payload or {}
        username = str(payload.get('username') or '').strip()
        client_ip = str(payload.get('ip') or '').strip()
        cleared = self._login_throttle.unlock(
            username or None, client_ip or None)
        target = username or client_ip or '全部'
        self._audit('unlock', username, client_ip,
                    f'管理员解锁 {target}，清除 {cleared} 条记录')
        return {'cleared': cleared}

    def resolve_session(self, token):
        return self._sessions.resolve(token)

    def revoke_session(self, token):
        return {'revoked': self._sessions.revoke(token)}

    def station_state(self, station_id):
        return self._station_scheduler.station_state(station_id)

    def _known_station(self, station_id):
        if not station_id:
            raise ValueError('缺少工位身份')
        if self._station_store.get(station_id) is None:
            raise ValueError('工位不存在')
        return station_id

    def station_adjust_count(self, station_id, payload):
        station_id = self._known_station(station_id)
        payload = payload or {}
        item_id = str(payload.get('item_id') or '').strip()
        delta = payload.get('delta', 1)
        if isinstance(delta, bool) or not isinstance(delta, int):
            raise ValueError('delta 必须是整数')
        if delta == 0 or abs(delta) > 1000:
            raise ValueError('delta 超出范围')
        item = self._station_scheduler.adjust_count(station_id, item_id, delta)
        return {'item': item}

    def station_set_count(self, station_id, payload):
        station_id = self._known_station(station_id)
        payload = payload or {}
        item = self._station_scheduler.set_count(
            station_id,
            str(payload.get('item_id') or '').strip(),
            payload.get('count', 0),
        )
        return {'item': item}

    def station_reset_counts(self, station_id, _payload=None):
        station_id = self._known_station(station_id)
        station = self._station_scheduler.reset_counts(station_id)
        return {'station': public_station(station)}

    def station_set_mode(self, station_id, payload):
        station_id = self._known_station(station_id)
        station = self._station_scheduler.set_mode(
            station_id, (payload or {}).get('mode'))
        return {'station': station}

    def station_request(self, station_id, payload):
        station_id = self._known_station(station_id)
        jobs = self._station_scheduler.request_navigation(
            station_id, (payload or {}).get('point_id'))
        return {'jobs': jobs}

    def station_cancel(self, station_id, payload):
        station_id = self._known_station(station_id)
        job = self._station_scheduler.cancel_request(
            station_id, (payload or {}).get('job_id'))
        return {'job': job}

    def station_acknowledge(self, station_id, payload):
        station_id = self._known_station(station_id)
        job = self._station_scheduler.acknowledge(
            station_id, (payload or {}).get('job_id'))
        return {'job': job}

    # ------------------------------------------------------------------
    # 管理端工位接口
    # ------------------------------------------------------------------

    def stations_snapshot(self, _payload=None):
        snapshot = self._station_scheduler.admin_snapshot()
        snapshot['points'] = [
            {
                'id': point_id,
                'name': point.get('name', point_id),
                'label': point.get('label', ''),
            }
            for point_id, point in sorted(self._station_points().items())
        ]
        return snapshot

    def save_stations(self, payload):
        payload = payload or {}
        before = self._station_store.stations()
        known = set(self._station_points().keys())
        stations = self._station_store.replace_all(
            payload.get('stations'), known)
        # 被删除或改了密码的工位，立即失效已登录会话
        current = {item['id']: item for item in stations}
        for old in before:
            new = current.get(old['id'])
            if new is None or new.get('password_hash') != old.get('password_hash'):
                self._sessions.revoke_station(old['id'])
        self.get_logger().info(f'saved {len(stations)} stations')
        return {'stations': [public_station(item) for item in stations]}

    def set_station_password(self, payload):
        payload = payload or {}
        station_id = str(payload.get('station_id') or '').strip()
        password = str(payload.get('password') or '')
        if self._station_store.get(station_id) is None:
            raise ValueError('工位不存在')
        self._station_store.set_password(station_id, password)
        self._sessions.revoke_station(station_id)
        return {'station_id': station_id}

    def force_complete_job(self, payload):
        job_id = str((payload or {}).get('job_id') or '').strip()
        return {'job': self._station_scheduler.force_complete(
            job_id, self._runtime.pickup_qr_target())}

    def pickup_qr_settings(self, _payload=None):
        return self._pickup_qr_settings.snapshot()

    def save_pickup_qr_settings(self, payload):
        return self._pickup_qr_settings.save(payload)

    def cancel_station_job(self, payload):
        job_id = str((payload or {}).get('job_id') or '').strip()
        return {'job': self._station_scheduler.admin_cancel(job_id)}

    def stack_start(self, payload):
        if self._stack_manager is None:
            raise RuntimeError('stack control disabled')
        payload = payload or {}
        mode = payload.get('mode')
        map_id = payload.get('map')
        # 有任务在进行中时**拒绝任何栈切换**（建图 ↔ 导航）：
        #   1) 两个 systemd 单元之间是 Conflicts= 互斥的，启动一个会停掉另一个 ——
        #      任务正在跑时切换，导航栈会中途消失，任务随之失败，车停在半路。
        #   2) 对导航来说还有地图一致性问题：换图会重启栈（AMCL 重新收敛），而任务
        #      正拿着旧地图的坐标在跑，就变成"用新图坐标、旧图语义"的最危险情况。
        # 注意 stack_stop 故意不加这个保护：停止是操作员的紧急出口，任何时候都要能用。
        if self._runtime.status not in TERMINAL_STATES:
            raise RuntimeError(
                '有巡逻任务在进行中，请先取消或等它结束，再切换/启停栈')
        if self._relocalization_active():
            raise RuntimeError(
                '全局重定位进行中（车正在原地整圈/探索），请先中止或等它结束，'
                '再切换/启停栈')
        active_jobs = (self._station_scheduler.admin_snapshot()
                       .get('active_jobs') or [])
        if active_jobs:
            raise RuntimeError(
                '有工位叫车任务在进行中（' + active_jobs[0]['id']
                + '），请先处理完再切换/启停栈')
        result = self._stack_manager.start(mode, map_id)
        # 让 ROS 线程**立刻**按新的 env 对齐活动地图：HTTP 线程不直接改 ROS 状态，
        # 而是投一条命令；_tick() 会先执行命令再跑工位调度，所以下发的任务必然
        # 已经用上新地图（消灭原来最多 5 秒的不一致窗口）。
        try:
            self._commands.put_nowait(QueuedCommand(name='sync_map'))
        except queue.Full:
            self.get_logger().warning('命令队列已满，活动地图将按 5 秒周期对齐')
        self._refresh_snapshot()
        return result

    def stack_stop(self, _payload=None):
        if self._stack_manager is None:
            raise RuntimeError('stack control disabled')
        # 停栈是操作员的紧急出口，任何时候都要能用；但正在原地整圈时必须**先停车**，
        # 否则底盘驱动随栈一起消失，车会带着最后一次 cmd_vel 的状态继续转。
        # HTTP 线程不直接操作运动，走命令队列交给 ROS 线程执行（与其它接口一致）。
        if self._relocalization_active():
            self.get_logger().warning(
                '停止导航栈：先中止正在进行的全局重定位并停车')
            try:
                self._submit_command('relocalization_abort', {'reason': '停止导航栈'})
            except Exception as error:
                self.get_logger().error(f'中止全局重定位失败: {error}')
        result = self._stack_manager.stop()
        self._refresh_snapshot()
        return result

    def stack_status(self, _payload=None):
        if self._stack_manager is None:
            return {'mode': 'disabled'}
        return self._stack_manager.status()
    def save_map(self, payload):
        payload = payload or {}
        name = str(payload.get('name', '')).strip()
        if not name or '/' in name or '..' in name or ' ' in name:
            raise ValueError('invalid map name')
        name = name[:40]
        with self._state_lock:
            map_msg = getattr(self, '_last_map_msg', None)
        if map_msg is None:
            raise RuntimeError('no map received yet (start mapping first)')
        if (self.map_store.get_map(name) is not None
                and not payload.get('overwrite')):
            raise ValueError('map exists; confirm overwrite')
        result = save_map_from_grid(self, map_msg, name)
        self.get_logger().info('saved map ' + name)
        return result

    def _submit_command(self, name, payload=None, timeout=3.0):
        if self._stopping:
            raise RuntimeError('Patrol service is stopping')
        command = QueuedCommand(name=name, payload=payload)
        try:
            self._commands.put(command, timeout=0.2)
        except queue.Full as error:
            raise RuntimeError('Patrol command queue is full') from error
        if not command.completed.wait(timeout):
            raise RuntimeError('Patrol command timed out')
        if command.error is not None:
            raise command.error
        return command.result

    def start_mission(self, payload, *, patrol=True):
        return self._submit_command('start' if patrol else 'start_ble', payload)

    def pause_mission(self, _payload=None):
        return self._submit_command('pause')

    def resume_mission(self, _payload=None):
        return self._submit_command('resume')

    def skip_point(self, _payload=None):
        return self._submit_command('skip')

    def cancel_mission(self, _payload=None):
        return self._submit_command('cancel')

    def set_initial_pose(self, payload):
        # 设置位姿要等 2~3 秒观察 TF 是否跳变，默认 3s 命令超时不够
        return self._submit_command('set_initial_pose', payload, timeout=8.0)

    def goto_unload(self, _payload=None):
        return self._submit_command('goto_unload')

    def goto_start(self, _payload=None):
        return self._submit_command('goto_start')

    # ---- 触摸屏面板 ----
    def _live_map_assets(self):
        """从缓存的 /map 生成实时建图 PNG + 元数据（未知=浅灰）。"""
        with self._state_lock:
            message = getattr(self, '_last_map_msg', None)
        if message is None:
            raise RuntimeError('还没有收到地图（先启动建图）')
        cached = getattr(self, '_live_cache', None)
        if cached is not None and cached[0] is message:
            return cached[1], cached[2]
        import io
        import numpy as np
        from PIL import Image
        info = message.info
        width, height = int(info.width), int(info.height)
        values = np.array(message.data, dtype=np.int16).reshape(height, width)
        occupied = values >= 65
        free = (values >= 0) & (values <= 25)
        unknown = ~(occupied | free)
        rgb = np.empty((height, width, 3), dtype=np.uint8)
        rgb[unknown] = (214, 219, 226)
        rgb[free] = (247, 249, 252)
        rgb[occupied] = (47, 62, 78)
        # OccupancyGrid 行 0 在底部；图片行 0 在顶部，必须上下翻转
        rgb = np.ascontiguousarray(rgb[::-1])
        buffer = io.BytesIO()
        Image.fromarray(rgb, "RGB").save(buffer, "PNG", optimize=True)
        meta = {
            "width": width, "height": height,
            "resolution": float(info.resolution),
            "origin": [float(info.origin.position.x),
                       float(info.origin.position.y)],
            "free_ratio": float(free.mean()),
            "occupied_ratio": float(occupied.mean()),
            "unknown_ratio": float(unknown.mean()),
        }
        self._live_cache = (message, buffer.getvalue(), meta)
        return self._live_cache[1], meta

    def mapping_teleop(self, payload):
        """建图模式下的键盘遥控：直接发 /cmd_vel（建图栈没有平滑器/碰撞监视器）。"""
        if self._stack_manager is None:
            raise RuntimeError('没有建图栈')
        mode = self._stack_manager.status().get("mode")
        if mode != 'mapping':
            raise RuntimeError('当前不在建图模式')
        payload = payload or {}
        try:
            vx = float(payload.get('vx') or 0.0)
            wz = float(payload.get('wz') or 0.0)
        except (TypeError, ValueError) as error:
            raise ValueError('vx/wz 必须是数字') from error
        vx = max(-0.20, min(0.25, vx))
        wz = max(-0.80, min(0.80, wz))
        twist = Twist()
        twist.linear.x = vx
        twist.angular.z = wz
        self._mapping_cmd_until = time.monotonic() + 0.5
        self._mapping_cmd_pub.publish(twist)
        return {'vx': vx, 'wz': wz}

    def live_map_meta(self, _payload=None):
        _png, meta = self._live_map_assets()
        result = dict(meta)
        try:
            pose, _error = self._pose_from_tf()
        except Exception:
            pose = None
        if pose is not None:
            result['pose'] = pose
        return result

    def live_map_png(self, _payload=None):
        return self._live_map_assets()[0]

    def panel_login(self, payload):
        password = str((payload or {}).get("password") or "")
        token = self._panel_auth.login(password)
        if token is None:
            raise ValueError("面板密码错误")
        return {"token": token}

    def panel_set_password(self, payload):
        password = str((payload or {}).get("password") or "")
        self._panel_auth.set_password(password)
        return {"ok": True}

    def panel_session_valid(self, token):
        return self._panel_auth.valid(token)

    def panel_state(self, _payload=None):
        snap = self.snapshot()
        mission = snap.get('mission') or {}
        point = snap.get('current_point') or {}
        special = snap.get('special') or {}
        jobs = []
        try:
            jobs = self.stations_snapshot().get('jobs') or []
        except Exception:
            jobs = []
        target = None
        if point:
            target = {'name': str(point.get('label') or point.get('name') or ''),
                      'index': int(snap.get('current_index') or 0) + 1,
                      'total': len(mission.get('points') or []),
                      'x': float(point.get('x') or 0.0),
                      'y': float(point.get('y') or 0.0)}
        map_item = self.map_store.get_map(self._active_map_id) or {}
        pose = snap.get('robot_pose')
        if not pose:
            try:
                pose, _error = self._pose_from_tf()
            except Exception:
                pose = None
        status = str(snap.get('status') or '')
        qr_target = self._runtime.pickup_qr_target()
        scanner = getattr(self, '_pickup_qr_scanner', None)
        pausable = status in ('running', 'navigating', 'waiting',
                              'pausing', 'holding', 'paused')
        return {
            'pose': pose,
            'status': status,
            'paused': status == 'paused',
            'can_pause': pausable,
            'message': snap.get('message'),
            'mission': {'id': mission.get('id'), 'name': mission.get('name')},
            'target': target,
            'awaiting_complete': bool(snap.get('holding')) and qr_target is None,
            'pickup_qr': scanner.snapshot(qr_target) if scanner else None,
            'pickup_qr_holding': qr_target is not None,
            'manual_allowed': qr_target is None and bool(self._runtime.is_idle()
                                   or self._runtime.status == 'paused') and not jobs,
            'unload_configured': bool(special.get('unload')),
            'start_configured': bool(special.get('start')),
            'map': {'id': self._active_map_id,
                    'resolution': map_item.get('resolution'),
                    'origin': map_item.get('origin'),
                    'width': map_item.get('width'),
                    'height': map_item.get('height')},
        }

    def panel_complete(self, _payload=None):
        if not self._runtime.holding:
            raise RuntimeError('当前没有等待确认的到达')
        self._runtime.complete_hold('触摸屏确认完成')
        return self.panel_state()

    def panel_pause_toggle(self, _payload=None):
        """八方向中间的红键：任务进行中=软件暂停，已暂停=继续。

        暂停走 runtime.pause() → 取消当前导航目标（车停住）→ 状态 paused；
        继续走 resume() → 重新下发同一目标。
        """
        status = self._runtime.status
        if status == 'pausing':
            return self.panel_state()   # 已经在暂停中，重复点不报错
        if status == 'paused':
            self._submit_command('resume')
            return self.panel_state()
        if status in ('running', 'navigating', 'waiting', 'pausing', 'holding'):
            self._submit_command('pause')
            return self.panel_state()
        raise RuntimeError('当前没有进行中的任务；中间键只用于手动停车')

    def panel_detour_unload(self, _payload=None):
        special = self.map_store.load_special_points(self._active_map_id)
        point = special.get('unload')
        if not point:
            raise ValueError('该地图还没有配置卸货点')
        runtime = self._runtime
        if runtime.status in ('running', 'navigating', 'waiting', 'holding',
                              'paused', 'pausing', 'cancelling'):
            runtime.cancel()
        mission = {
            'id': 'panel-unload-%d' % int(time.time() * 1000),
            'name': '去卸货点',
            'map_id': self._active_map_id,
            'repeat': 1,
            'points': [{
                'id': 'panel-unload',
                'name': '卸货点',
                'label': '卸货区',
                'x': float(point['x']),
                'y': float(point['y']),
                'yaw': float(point.get('yaw') or 0.0),
                'wait_seconds': 0.0,
            }],
        }
        mission = validate_mission(mission, self.map_store,
                                   clearance_m=self._robot_radius_m)
        self._runtime.start(mission, await_ack=True)
        self._home_armed = True
        return self.panel_state()

    def panel_goto_start(self, _payload=None):
        return self._execute_goto_special("start")

    def panel_manual(self, payload):
        payload = payload or {}
        status = self._runtime.status
        # 空闲、或已软暂停（面板中间键停住）时允许手动微调
        if (self._runtime.pickup_qr_target() is not None
                or not (self._runtime.is_idle() or status == 'paused')):
            raise RuntimeError('任务进行中，不能手动移动')
        try:
            vx = float(payload.get('vx') or 0.0)
            wz = float(payload.get('wz') or 0.0)
        except (TypeError, ValueError) as error:
            raise ValueError('vx/wz 必须是数字') from error
        if vx or wz:
            scanner = getattr(self, '_pickup_qr_scanner', None)
            if scanner:
                scanner.clear()
        vx = max(-0.20, min(0.20, vx))
        wz = max(-1.0, min(1.0, wz))
        twist = Twist()
        twist.linear.x = vx
        twist.angular.z = wz
        self._panel_manual_until = time.monotonic() + 0.5
        self._panel_last_manual_at = time.monotonic()
        self._motion_pub.publish(twist)
        return {'vx': vx, 'wz': wz}


    def _tick(self):
        if self._stopping:
            return  # 退出流程里不再派发新目标
        if self._stack_manager is not None:
            self._stack_manager.watchdog()
        self._nav2_available = self._action_client.server_is_ready()
        for _ in range(16):
            try:
                command = self._commands.get_nowait()
            except queue.Empty:
                break
            try:
                command.result = self._execute_command(command.name, command.payload)
            except Exception as error:
                command.error = error
            finally:
                command.completed.set()
        self._runtime.tick()
        if (self._runtime.ready_for_goal()
                and time.monotonic() >= getattr(self, '_stop_burst_until', 0.0)):
            if self._nav2_available:
                self._send_next_goal()
            else:
                self._runtime._touch(message='等待 Nav2 navigate_to_pose 服务')
        # 工位叫车调度：派发、状态对账、到站放行、收尾清零，都在 ROS 线程上做
        try:
            target = self._runtime.pickup_qr_target()
            scanner = getattr(self, '_pickup_qr_scanner', None)
            verified = target if scanner and scanner.update(target) else None
            if verified is not None and (self._runtime.mission or {}).get('patrol_qr'):
                self._runtime.complete_pickup_qr(verified)
            if self._station_scheduler.tick(self._runtime, self._station_submit, verified) and scanner:
                scanner.clear()
        except Exception as error:
            self.get_logger().error(f'station scheduler tick 失败: {error}')
        # 活动地图跟随栈环境（约每 5 秒检查一次，任务进行中不切）
        self._tick_count += 1
        if self._tick_count % 50 == 0:
            try:
                self._refresh_active_map()
            except Exception as error:
                self.get_logger().error(f'活动地图跟随失败: {error}')
        if self._tick_count % 10 == 0:
            try:
                self._maybe_auto_home()
            except Exception as error:
                self.get_logger().error("自动回初始点检查失败: %s" % error)
        # 定位体检（约 2Hz）与全局重定位后的连续免运动更新
        if self._localization_monitor is not None and self._tick_count % 5 == 0:
            try:
                self._localization_tick()
            except Exception as error:
                self.get_logger().error(f'定位体检失败: {error}')
        self._pump_relocalize()
        # 全局重定位：只在管理员显式触发后推进；任何异常都停车并明确失败
        machine = getattr(self, '_relocalization', None)
        if machine is not None:
            active = self._relocalization_active()
            if self._reloc_was_active and not active:
                # 重定位结束：位置需要人工确认，解除自动返航武装，
                # 直到下一次任务发布才重新允许返航
                self._home_armed = False
                self.get_logger().info('重定位结束：自动返航已解除，等待任务发布或人工确认')
            self._reloc_was_active = active
            try:
                machine.tick()
            except Exception as error:
                self.get_logger().error(f'全局重定位推进失败: {error}')
                try:
                    machine.abort(f'内部异常: {error}')
                except Exception:
                    pass
        self._explore_tick()
        if getattr(self, "_panel_manual_until", 0.0):
            if time.monotonic() > self._panel_manual_until:
                self._panel_manual_until = 0.0
                try:
                    self._motion_pub.publish(Twist())
                except Exception:
                    pass
        if getattr(self, "_stop_burst_until", 0.0):
            if time.monotonic() > self._stop_burst_until:
                self._stop_burst_until = 0.0
            else:
                try:
                    self._mapping_cmd_pub.publish(Twist())
                except Exception:
                    pass
        if getattr(self, "_mapping_cmd_until", 0.0):
            if time.monotonic() > self._mapping_cmd_until:
                self._mapping_cmd_until = 0.0
                try:
                    self._mapping_cmd_pub.publish(Twist())
                except Exception:
                    pass
        self._pump_motion()
        self._refresh_snapshot()

    def _execute_command(self, name, payload):
        if name in {'start', 'start_ble'}:
            if self._relocalization_active():
                raise RuntimeError(
                    '全局重定位进行中（车正在原地整圈/探索），'
                    '请先中止或等它结束再下发任务')
            mission = validate_mission(
                payload,
                self.map_store,
                clearance_m=self._robot_radius_m,
            )
            if mission['map_id'] != self._active_map_id:
                raise ValueError(
                    f'Mission map {mission["map_id"]!r} does not match active map '
                    f'{self._active_map_id!r}'
                )
            settings = getattr(self, '_pickup_qr_settings', None)
            if name == 'start' and settings is not None and settings.snapshot()['enabled']:
                mission['patrol_qr'] = True
            result = self._runtime.start(mission)
            self._home_armed = True
            return {'mission': mission, 'queued': result == 'queued'}
        if name == 'pause':
            should_cancel = self._runtime.pause()
        elif name == 'resume':
            self._runtime.resume()
            should_cancel = False
        elif name == 'skip':
            should_cancel = self._runtime.skip()
        elif name == 'cancel':
            qr_target = self._runtime.pickup_qr_target()
            clear_queue = isinstance(payload, dict) and payload.get('clear_queue') is True
            cancel_current = qr_target is not None and not clear_queue
            if not cancel_current:
                self._home_armed = False
            self._hard_stop_now()
            should_cancel = (self._runtime.cancel_qr_hold(qr_target) if cancel_current
                             else self._runtime.cancel(clear_queue=True))
            scanner = getattr(self, '_pickup_qr_scanner', None)
            if scanner:
                scanner.clear()
            if not cancel_current:
                try:
                    self._station_scheduler.cancel_all_for_user()
                except Exception as error:
                    self.get_logger().error(f"取消工位任务失败: {error}")
        elif name == 'relocalize':
            return self._execute_relocalize(payload)
        elif name == 'sync_map':
            # 换图后由 HTTP 侧投递，让活动地图立刻对齐栈环境
            self._refresh_active_map()
            return {'active_map_id': self._active_map_id}
        elif name == 'set_initial_pose':
            return self._execute_initial_pose(payload)
        elif name == 'relocalization_start':
            return self._execute_relocalization_start(payload)
        elif name == 'relocalization_abort':
            return self._execute_relocalization_abort(payload)
        elif name == 'goto_unload':
            return self._execute_goto_special('unload')
        elif name == 'goto_start':
            return self._execute_goto_special('start')
        else:
            raise ValueError('Unsupported patrol command')
        if self._runtime.goal_token is not None:
            self._cancel_goal(self._runtime.goal_token)
        return None

    def _execute_initial_pose(self, payload):
        """Validate and publish an initial pose estimate (2D Pose Estimate).

        Works for both backends: AMCL re-localizes around the given pose,
        slam_toolbox localizes the new scan against the serialized graph.
        """
        if self._relocalization_active():
            raise RuntimeError(
                '全局重定位进行中：请等它结束或先中止，再手动设置初始位姿')
        if not isinstance(payload, dict):
            raise ValueError('Payload must be a JSON object')
        x = payload.get('x')
        y = payload.get('y')
        yaw = payload.get('yaw')
        for name, value in [('x', x), ('y', y), ('yaw', yaw)]:
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f'{name} must be a number')
            if not math.isfinite(value):
                raise ValueError(f'{name} must be finite')
        yaw = _normalize_yaw(float(yaw))
        # 2026-12-09：先按地图校验点位。AMCL 对"地图外/障碍格"的初始位姿会静默拒绝，
        # 只在内核日志留一行，面板只能看到 no_change，像是"位姿没生效"。
        try:
            grid = self._reloc_map_grid()
        except Exception:
            grid = None
        if grid is not None:
            cell = grid.cell_of(float(x), float(y))
            if cell is None:
                return {
                    'x': float(x), 'y': float(y), 'yaw': yaw,
                    'status': 'outside_map',
                    'message': '该点在地图范围外，AMCL 不可能采纳；请在地图内选点',
                }
            row, col = cell
            if grid.occupied_mask()[row * grid.width + col]:
                return {
                    'x': float(x), 'y': float(y), 'yaw': yaw,
                    'status': 'occupied',
                    'message': '该点在地图上是障碍格，AMCL 不可能采纳；请选空白区域',
                }
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        # 2026-12-10：用"当前时间 -0.25 s"。
        # 实测：stamp=0 时 AMCL 用自己的 now() 去查 TF，而 TF 最新只到 now()-50ms，
        # 于是报 "Failed to transform initial pose in time (extrapolation into the future)"
        # 并退回参数里的占位位姿 —— 这就是"面板设了位姿但车没动"的真正原因。
        # 往回退 0.25 s 保证时间戳一定落在 TF 缓冲里。
        from rclpy.duration import Duration as _RclDuration
        msg.header.stamp = (self.get_clock().now()
                            - _RclDuration(seconds=0.25)).to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance = _INITIAL_POSE_COVARIANCE
        # 连发 3 次（0.2s 间隔）：AMCL 在 TF/scan 尚未就绪时可能丢掉第一帧
        for _ in range(2):
            self._initial_pose_pub.publish(msg)
            time.sleep(0.15)
        source = getattr(self, '_localization_source', 'amcl')
        # Feedback loop: after publishing, watch whether the localization
        # pose actually jumps, so the web UI never looks "dead" silently.
        def _sample_position():
            # 优先取 TF：AMCL 静止时不更新 /amcl_pose，只看它会把"已成功"
            # 误报成"AMCL 未就绪"（车停着时必然踩到）。
            tf_pose = self._lookup_frame_pose('base_footprint')
            if tf_pose is not None:
                return (tf_pose[0], tf_pose[1])
            with self._state_lock:
                pose = self._robot_pose
            if not pose:
                return None
            return (pose['x'], pose['y'])
        before = _sample_position()
        # AMCL 在负载高时可能要 2~3 秒才把新位姿反映到 TF，窗口给到 4 s
        deadline = time.monotonic() + 4.0
        after = before
        moved = False
        while time.monotonic() < deadline:
            time.sleep(0.2)
            after = _sample_position()
            if before is not None and after is not None:
                if math.hypot(after[0] - before[0],
                              after[1] - before[1]) > 0.05:
                    moved = True
                    break
        # 判定标准改成"离请求点有多远"，而不是"相对发布前有没有跳"：
        # AMCL 若本来就在请求点附近，相对跳变永远是 0，会误报 no_change。
        final = _sample_position()
        if not moved and final is not None and before is not None:
            if math.hypot(final[0] - before[0], final[1] - before[1]) > 0.05:
                moved = True
                after = final
        error_to_target = None
        if final is not None:
            error_to_target = math.hypot(final[0] - x, final[1] - y)
        if final is None and before is None:
            status = 'no_localization'
            hint = ('拿不到位姿：请确认导航栈已启动、'
                    'map->base_footprint 变换可用后重试')
        elif moved or (error_to_target is not None and error_to_target <= 0.25):
            status = 'updated'
            hint = ('AMCL 已确认，位姿更新到 (%.2f, %.2f)，与目标差 %.2f m'
                    % (final[0], final[1], error_to_target))
        else:
            # 车静止时 AMCL 是"运动门限"更新：内部位姿已经切换，但 /amcl_pose 和
            # map->odom 要等车动起来才刷新。不能据此判定失败。
            status = 'published'
            hint = ('已下发到 AMCL（当前 TF 显示 (%.2f, %.2f)，差 %.2f m）。'
                    '车静止时位姿不会立刻反映到 TF，开动后即生效；'
                    '若开动后仍不对，检查 /scan 与该点是否在地图空白处'
                    % (final[0], final[1], error_to_target))
        self.get_logger().info(
            'Published initialpose '
            f'x={x:.3f} y={y:.3f} yaw={yaw:.3f} -> {status}'
        )
        return {
            'x': float(x), 'y': float(y), 'yaw': yaw,
            'status': status, 'message': hint,
        }

    def _execute_relocalization_start(self, payload):
        """启动全局重定位（ROS 线程）。

        payload 可以带一组按次覆盖的参数，两种写法都支持：
            {"overrides": {"explore_distance": 1.0}}
            {"explore_distance": 1.0}
        预检不过时 start() 抛 RelocalizationRefused（RuntimeError）→ HTTP 409。
        """
        machine = self._relocalization
        if machine is None:
            raise NotImplementedError('全局重定位未启用')
        payload = payload or {}
        if not isinstance(payload, dict):
            raise ValueError('Payload must be a JSON object')
        overrides = payload.get('overrides')
        if overrides is None:
            overrides = {key: value for key, value in payload.items()
                         if key != 'overrides'} or None
        try:
            status = machine.start(overrides)
        except RelocalizationRefused as error:
            # 预检拒绝：把原因写进服务日志（HTTP 侧会以 409 + 同一句话回给操作员）
            self.get_logger().warning(f'全局重定位被拒绝：{error}')
            raise
        return {'relocalization': status}

    def _execute_relocalization_abort(self, payload):
        """中止全局重定位：停车并回到 IDLE（任何状态下都可用）。"""
        machine = self._relocalization
        if machine is None:
            raise NotImplementedError('全局重定位未启用')
        reason = ''
        if isinstance(payload, dict):
            reason = str(payload.get('reason') or '').strip()
        status = machine.abort(reason or '管理员中止')
        return {'relocalization': status}

    def _execute_goto_special(self, role):
        """手动/临时按钮：去初始点或卸货点（走同一套 runtime 与排队）。"""
        special = self.map_store.load_special_points(self._active_map_id)
        point = special.get(role)
        if not point:
            raise ValueError('该地图还没有配置%s' % ('初始点' if role == 'start' else '卸货点'))
        wait_seconds = 0.0
        if role == 'unload':
            wait_seconds = float(special.get('unload_wait_seconds') or 0.0)
        mission = {
            'id': 'special-%s-%d' % (role, int(time.time() * 1000)),
            'name': '回初始点待命' if role == 'start' else '去卸货点',
            'map_id': self._active_map_id,
            'repeat': 1,
            'points': [{
                'id': 'special-%s' % role,
                'name': str(point.get('name') or role),
                'label': '',
                'x': float(point['x']),
                'y': float(point['y']),
                'yaw': float(point.get('yaw') or 0.0),
                'wait_seconds': wait_seconds,
            }],
        }
        mission = validate_mission(
            mission, self.map_store, clearance_m=self._robot_radius_m)
        result = self._runtime.start(mission)
        self._home_armed = True
        return {'mission': mission, 'queued': result == 'queued'}

    def _maybe_auto_home(self):
        """任务发布后的待机才自动回初始点；重定位刚结束/开机/取消后不触发。"""
        if not getattr(self, "_home_armed", False):
            return
        if not getattr(self, "_nav2_available", False):
            return
        if self._relocalization_active():
            return
        now = time.monotonic()
        if getattr(self, "_panel_manual_until", 0.0) > now:
            return
        if now - getattr(self, "_panel_last_manual_at", 0.0) < 30.0:
            return
        runtime = getattr(self, "_runtime", None)
        if runtime is None or not runtime.is_idle():
            return
        special = self.map_store.load_special_points(self._active_map_id)
        start = special.get('start')
        if not start:
            return
        pose = self._lookup_frame_pose("base_footprint", "map")
        if pose is None:
            return
        distance = math.hypot(float(start["x"]) - pose[0], float(start["y"]) - pose[1])
        if distance <= 0.5:
            return
        now = time.monotonic()
        if now - getattr(self, "_home_attempt_at", 0.0) < 30.0:
            return
        try:
            jobs = self.stations_snapshot().get("jobs") or []
        except Exception:
            jobs = []
        if jobs:
            return
        self._home_attempt_at = now
        self.get_logger().info(
            "空闲且未在初始点（%.2f m），自动回初始点待命" % distance)
        try:
            self._execute_goto_special("start")
        except Exception as error:
            self.get_logger().warning("自动回初始点失败: %s" % error)

    def _send_next_goal(self):
        token, point = self._runtime.begin_goal()
        self._send_goal(token, point)
        scanner = getattr(self, '_pickup_qr_scanner', None)
        if scanner:
            scanner.clear()

    def _preempt_stale_goal(self):
        """发新目标前，把上一次没结束的目标取消掉。

        Nav2 的 bt_navigator 在"正在处理"时会直接拒绝新目标
        （Requested navigation ... while another navigator is processing）。
        patrol 侧可能已经认为空闲（结果丢失/超时），而导航器那边还在跑，
        于是新目标永远发不进去，表现为"导航失败后再也发不出去"。
        """
        handle = getattr(self, '_goal_handle', None)
        if handle is None:
            return
        try:
            handle.cancel_goal_async()
        except Exception:
            pass
        time.sleep(0.6)
        self._goal_handle = None
        self._goal_handle_token = None

    def _send_goal(self, token, point):
        self._preempt_stale_goal()
        future = self._action_client.send_goal_async(
            self._goal_message(point),
            feedback_callback=lambda message, value=token: self._feedback_callback(
                value, message
            ),
        )
        future.add_done_callback(
            lambda completed, value=token: self._goal_response_callback(value, completed)
        )

    def _goal_message(self, point, travel_heading=True):
        """第一段只负责到位置：朝向取「行进方向」，到点后再用 Spin 对齐停车点朝向。"""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        gx = float(point['x'])
        gy = float(point['y'])
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        yaw = float(point['yaw'])
        if travel_heading and getattr(self, "_use_travel_heading", False):
            pose = self._lookup_frame_pose("base_footprint", "map")
            if pose is not None:
                distance = math.hypot(gx - pose[0], gy - pose[1])
                if distance > 0.1:
                    yaw = math.atan2(gy - pose[1], gx - pose[0])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def _feedback_callback(self, token, feedback_message):
        if token != self._runtime.goal_token or self._runtime.status != 'navigating':
            return
        distance = getattr(feedback_message.feedback, 'distance_remaining', None)
        if distance is not None and math.isfinite(distance):
            self._runtime._touch(message=f'导航中，剩余 {distance:.2f} m')
            self._refresh_snapshot()

    def _goal_response_callback(self, token, future):
        try:
            goal_handle = future.result()
        except Exception as error:
            self._runtime.goal_response_error(token, error)
            self._refresh_snapshot()
            return
        decision = self._runtime.goal_response(token, goal_handle.accepted)
        if decision['track_result']:
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda completed, value=token, handle=goal_handle:
                self._result_callback(value, handle, completed)
            )
        if not decision['stale'] and goal_handle.accepted:
            self._goal_handle = goal_handle
            self._goal_handle_token = token
        if decision['cancel_goal']:
            self._cancel_specific_goal(token, goal_handle)
        self._refresh_snapshot()

    def _cancel_goal(self, token):
        if token is None:
            return
        if token == getattr(self, "_align_token", None) and self._spin_handle is not None:
            try:
                self._spin_handle.cancel_goal_async()
            except Exception:
                pass
            return
        if (token == getattr(self, "_escape_token", None)
                and getattr(self, "_escape_handle", None) is not None):
            try:
                self._escape_handle.cancel_goal_async()
            except Exception:
                pass
            return
        if self._goal_handle is not None and self._goal_handle_token == token:
            self._cancel_specific_goal(token, self._goal_handle)

    def _cancel_specific_goal(self, token, goal_handle):
        try:
            future = goal_handle.cancel_goal_async()
            future.add_done_callback(
                lambda completed, value=token: self._cancel_response_callback(
                    value, completed
                )
            )
        except Exception as error:
            self._runtime.cancel_request_failed(token, error)

    def _cancel_response_callback(self, token, future):
        try:
            response = future.result()
        except Exception as error:
            self._cancel_local_settle(token, str(error))
            return
        if token != self._runtime.goal_token:
            return
        if response.goals_canceling:
            self._refresh_snapshot()
            return  # Nav2 accepted; result callback settles the operation
        # Nav2 reports the goal is no longer cancellable - it already
        # finished server-side (succeeded/aborted) but our result callback
        # has not arrived. Fetch the result to settle cleanly instead of
        # surfacing a spurious "rejected cancellation" error.
        if (self._goal_handle is not None
                and self._goal_handle_token == token):
            try:
                result_future = self._goal_handle.get_result_async()
                result_future.add_done_callback(
                    lambda completed, value=token, handle=self._goal_handle:
                    self._result_callback(value, handle, completed)
                )
                self._refresh_snapshot()
                return
            except Exception:
                pass  # fall through to local settle
        self._cancel_local_settle(token, 'goal already finished')

    def _cancel_local_settle(self, token, reason):
        """没有可取消的句柄时，让 runtime 本地结算，避免卡在 cancelling。"""
        try:
            self._runtime.cancel_settle()
            self._refresh_snapshot()
            return
        except Exception as error:
            self.get_logger().error("取消本地结算失败: %s" % error)
        try:
            operation = getattr(self._runtime, 'pending_operation', None)
            if operation is not None:
                self._runtime.pending_operation = None
                if operation == 'cancel':
                    self._runtime._touch('cancelled', '任务已取消')
                    self._runtime._maybe_start_next()
                elif operation == 'skip':
                    self._runtime._advance('已跳过停车点')
                elif operation == 'pause':
                    self._runtime._touch('paused', '任务已暂停')
                else:
                    self._runtime._touch('error', f'取消失败: {reason}')
            else:
                self._runtime._touch('cancelled', '任务已取消')
        except Exception as error:
            self._runtime.cancel_request_failed(token, str(error))
        self._refresh_snapshot()

    def _result_callback(self, token, goal_handle, future):
        if self._goal_handle is goal_handle and self._goal_handle_token == token:
            self._goal_handle = None
            self._goal_handle_token = None
        try:
            wrapped = future.result()
        except Exception as error:
            self._runtime.goal_result_error(token, error)
            self._refresh_snapshot()
            return
        # 用户取消（或取消正在结算）时，**绝不能**触发逃逸/朝向对齐：
        # 被取消的目标状态同样是非成功，旧逻辑会把“取消成功”当成“导航失败”，
        # 立刻发一个逃逸目标，表现为“取消后车还在到处走”（2026-11-21 实车日志确认）。
        cancel_in_flight = (
            wrapped.status == GoalStatus.STATUS_CANCELED
            or getattr(self._runtime, 'pending_operation', None) == 'cancel'
            or getattr(self._runtime, 'status', None) == 'cancelling')
        failure_note = self._goal_failure_note(wrapped)
        if (wrapped.status != GoalStatus.STATUS_SUCCEEDED
                and not cancel_in_flight
                and not getattr(self, "_escape_active", False)
                and self._safe_start_escape(token, wrapped.status, failure_note)):
            self._refresh_snapshot()
            return
        if (wrapped.status == GoalStatus.STATUS_SUCCEEDED
                and not cancel_in_flight
                and self._start_alignment(token)):
            self._refresh_snapshot()
            return
        self._runtime.goal_result(
            token,
            wrapped.status == GoalStatus.STATUS_SUCCEEDED,
            wrapped.status,
            note=failure_note,
        )
        self._refresh_snapshot()

    _NAV2_STATUS_TEXT = {
        2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED',
    }

    def _goal_failure_note(self, wrapped):
        """把 Nav2 的裸状态码翻译成看得懂的失败原因。

        NavigateToPose 的结果里有 error_code / error_msg：error_code 由 BT 节点上报
        （例如规划失败、控制器失败、超时），error_msg 是它的文字说明。状态码 6 只是
        "ABORTED"，真正原因在 error_code 里，所以必须一起带出来。
        """
        status = getattr(wrapped, 'status', None)
        text = self._NAV2_STATUS_TEXT.get(status, f'status={status}')
        result = getattr(wrapped, 'result', None)
        code = getattr(result, 'error_code', None) if result is not None else None
        message = getattr(result, 'error_msg', '') if result is not None else ''
        if code:
            text += f'，error_code={code}'
        if message:
            text += f'，{message}'
        return text

    def _start_alignment(self, token):
        """到点后按停车点朝向做一次 Spin；返回 True 表示已发起、原结果延后上报。"""
        if not getattr(self, "_alignment_enabled", False):
            return False
        runtime = getattr(self, "_runtime", None)
        mission = getattr(runtime, "mission", None)
        if not mission:
            return False
        try:
            point = mission["points"][runtime.current_index]
            target_yaw = float(point["yaw"])
        except (KeyError, IndexError, TypeError, ValueError):
            return False
        pose = self._lookup_frame_pose("base_footprint", "map")
        if pose is None:
            return False
        delta = spin_delta(target_yaw, pose[2])
        if not needs_alignment(delta, self._alignment_tolerance):
            return False
        client = getattr(self, "_spin_client", None)
        if client is None or not client.server_is_ready():
            self.get_logger().warning("Spin 服务不可用，跳过朝向对齐")
            return False
        goal = Spin.Goal()
        goal.target_yaw = float(delta)
        goal.time_allowance = Duration(sec=int(self._alignment_timeout), nanosec=0)
        self._align_token = token
        runtime._touch(message="到点，对齐朝向 %+.1f°" % math.degrees(delta))
        future = client.send_goal_async(goal)
        future.add_done_callback(self._spin_response_callback)
        return True

    def _spin_response_callback(self, future):
        try:
            handle = future.result()
        except Exception as error:
            self._finish_alignment(None, "Spin 发送失败: %s" % error)
            return
        if not handle.accepted:
            self._finish_alignment(None, "Spin 被拒绝")
            return
        self._spin_handle = handle
        handle.get_result_async().add_done_callback(self._spin_result_callback)

    def _spin_result_callback(self, future):
        try:
            wrapped = future.result()
        except Exception as error:
            self._finish_alignment(None, "读取 Spin 结果失败: %s" % error)
            return
        success = wrapped.status == GoalStatus.STATUS_SUCCEEDED
        self._finish_alignment(wrapped.status, "" if success else "朝向未对齐")

    def _finish_alignment(self, status, note):
        token = self._align_token
        self._align_token = None
        self._spin_handle = None
        if token is None:
            return
        if note:
            self.get_logger().warning("到点朝向对齐失败：%s" % note)
        self._runtime.goal_result(token, True, status, note=note)
        self._refresh_snapshot()

    # ---- 逃逸目标点：导航失败时先去附近空闲点，再重试原目标 ----

    def _safe_start_escape(self, token, status, note=''):
        try:
            return self._start_escape(token, status, note)
        except Exception as error:
            self.get_logger().warning("逃逸目标计算失败: %s" % error)
            return False

    def _start_escape(self, token, status, note=''):
        """返回 True 表示已发出逃逸目标，原目标失败暂缓上报。"""
        runtime = getattr(self, "_runtime", None)
        mission = getattr(runtime, "mission", None)
        if not mission:
            return False
        try:
            point = mission["points"][runtime.current_index]
        except (KeyError, IndexError, TypeError):
            return False
        pose = self._lookup_frame_pose("base_footprint", "map")
        if pose is None:
            return False
        try:
            grid = self._reloc_map_grid()
        except Exception:
            return False
        escape = choose_escape_pose(pose, grid)
        if escape is None:
            return False
        self._escape_active = True
        self._escape_token = token
        self._escape_status = status
        self._escape_point = deepcopy(point)
        self.get_logger().warning(
            "导航失败（%s）：先到附近空闲点 (%.2f, %.2f) 再重试"
            % (note or ('状态码 %s' % status), escape["x"], escape["y"]))
        future = self._action_client.send_goal_async(
            self._goal_message(escape, travel_heading=False))
        future.add_done_callback(self._escape_response_callback)
        return True

    def _escape_response_callback(self, future):
        try:
            handle = future.result()
        except Exception as error:
            self._finish_escape(False, "逃逸目标发送失败: %s" % error)
            return
        if not handle.accepted:
            self._finish_escape(False, "逃逸目标被 Nav2 拒绝")
            return
        self._escape_handle = handle
        handle.get_result_async().add_done_callback(self._escape_result_callback)

    def _escape_result_callback(self, future):
        try:
            wrapped = future.result()
        except Exception as error:
            self._finish_escape(False, "读取逃逸结果失败: %s" % error)
            return
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            self._finish_escape(False, "逃逸未到达")
            return
        token = self._escape_token
        point = self._escape_point
        self._escape_handle = None
        self._escape_active = False
        self._escape_token = None
        self._escape_status = None
        self._escape_point = None
        if token is not None and point is not None:
            self.get_logger().warning("逃逸到位，重试原目标")
            self._send_goal(token, point)
        self._refresh_snapshot()

    def _finish_escape(self, success, reason):
        token = self._escape_token
        status = self._escape_status
        self._escape_handle = None
        self._escape_active = False
        self._escape_token = None
        self._escape_status = None
        self._escape_point = None
        if token is not None:
            self.get_logger().warning("逃逸失败：%s，按原失败上报" % reason)
            self._runtime.goal_result(token, False, status)
        self._refresh_snapshot()


def main(args=None):
    # 自己接管 SIGTERM/SIGINT。用 rclpy 默认处理器的话，信号一到 context 立刻
    # 关闭，之后再发 cancel 请求就出不去了 —— 正是"节点挂了车还在跑"的原因。
    # 这里改成：先标记、退出循环、再从容收尾。
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PatrolNode()
    stop = {'requested': False}

    def _request_stop(signum, _frame):
        stop['requested'] = True

    for _signal in (signal.SIGTERM, signal.SIGINT):
        try:
            signal.signal(_signal, _request_stop)
        except (ValueError, OSError):
            pass  # 非主线程/受限环境忽略
    try:
        while rclpy.ok() and not stop['requested']:
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.release_robot_for_shutdown()
        except Exception as error:
            try:
                node.get_logger().error('退出前释放机器人失败: %s' % error)
            except Exception:
                pass
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass  # context 已关闭


if __name__ == '__main__':
    main()
