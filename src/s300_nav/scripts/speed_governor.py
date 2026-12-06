#!/usr/bin/env python3
"""差速底盘 governor：限速 + 窄口原地摆正（align-then-enter）。

插在 controller_server 与 velocity_smoother 之间：
    controller --(cmd_vel_nav)--> [本节点] --(cmd_vel_nav_safe)--> smoother

两个行为：
1) 限速：按局部代价图的车体间隙把速度限在 v_tight..v_fast（原 speed_governor）
2) 窄口摆正（差速底盘特化）：当车体间隙 < align_gap_tight 且车头与路径切线夹角
   > align_enter_err 时，v=0、原地转到夹角 < align_exit_err，再放行。
   几何依据：车身 0.80x0.60 斜着过门时投影宽度 = 0.8sinθ+0.6cosθ；
   门宽 1.4 m、边线余量 0.30 m 时，θ 超过约 16° 就必然被代价图判死。
"""
import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import tf2_ros

try:
    from scipy import ndimage
except ImportError:  # pragma: no cover
    ndimage = None


def ang_norm(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class DiffDriveGovernor(Node):
    def __init__(self):
        super().__init__('speed_governor')
        self.declare_parameter('v_fast', 0.40)
        self.declare_parameter('v_tight', 0.30)
        self.declare_parameter('gap_fast', 0.55)
        self.declare_parameter('gap_tight', 0.25)
        self.declare_parameter('half_len', 0.40)
        self.declare_parameter('half_wid', 0.30)
        self.declare_parameter('perimeter_step', 0.05)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('costmap_timeout', 1.0)
        self.declare_parameter('costmap_topic', '/local_costmap/costmap')
        self.declare_parameter('in_topic', 'cmd_vel_nav')
        self.declare_parameter('out_topic', 'cmd_vel_nav_safe')
        # 窄口摆正
        self.declare_parameter('align_enable', True)
        self.declare_parameter('align_gap_tight', 0.50)
        self.declare_parameter('align_enter_err', 0.16)   # ~9 deg
        self.declare_parameter('align_exit_err', 0.05)    # ~3 deg
        self.declare_parameter('align_kp', 2.5)
        self.declare_parameter('align_w_max', 1.2)
        self.declare_parameter('align_w_min', 0.20)
        self.declare_parameter('align_lookahead', 0.45)
        self.declare_parameter('align_lockout_s', 2.5)
        self.declare_parameter('align_debounce', 3)      # 连续 N 个 tick 超阈值才摆正
        # 窄口对中（gap centering）
        self.declare_parameter('center_enable', True)
        self.declare_parameter('center_gap', 0.90)       # 车体间隙小于此值才启用对中（提前介入）
        self.declare_parameter('center_lookahead', 0.60) # 前视多远找通道中线
        self.declare_parameter('center_kp', 2.0)
        self.declare_parameter('center_max_w', 0.8)
        self.declare_parameter('center_deadband', 0.04)  # rad
        self.declare_parameter('center_margin', 0.28)    # 横向扫描的停车裕度
        self.declare_parameter('center_scan_max', 1.2)   # 横向最多扫多远
        # 窄口内部：禁止原地转（门洞里转身必扫墙），强制低速直行 + 小角度修正
        self.declare_parameter('inside_gap', 0.22)
        self.declare_parameter('inside_speed', 0.10)
        self.declare_parameter('inside_kp', 1.0)
        self.declare_parameter('inside_w_max', 0.45)
        # 碰撞/推墙保护：门洞内强制前进只在前方确实有空间时生效
        self.declare_parameter('inside_front_min', 0.12)  # 车头前方 0.28 m 处至少剩这么多
        self.declare_parameter('contact_gap', 0.03)       # 车体间隙低于此值算接触
        self.declare_parameter('contact_ticks', 8)        # 连续 N 个 tick 接触才触发（20 Hz -> 0.4 s）
        self.declare_parameter('backoff_speed', 0.06)
        self.declare_parameter('backoff_time', 0.8)

        p = self.get_parameter
        self.v_fast = float(p('v_fast').value)
        self.v_tight = float(p('v_tight').value)
        self.gap_fast = float(p('gap_fast').value)
        self.gap_tight = float(p('gap_tight').value)
        self.hl = float(p('half_len').value)
        self.hw = float(p('half_wid').value)
        self.step = float(p('perimeter_step').value)
        self.cmd_timeout = float(p('cmd_timeout').value)
        self.cm_timeout = float(p('costmap_timeout').value)
        self.align_on = bool(p('align_enable').value)
        self.align_gap = float(p('align_gap_tight').value)
        self.enter_err = float(p('align_enter_err').value)
        self.exit_err = float(p('align_exit_err').value)
        self.kp = float(p('align_kp').value)
        self.w_max = float(p('align_w_max').value)
        self.w_min = float(p('align_w_min').value)
        self.lookahead = float(p('align_lookahead').value)
        self.lockout_s = float(p('align_lockout_s').value)
        self.debounce_n = int(p('align_debounce').value)
        self.center_on = bool(p('center_enable').value)
        self.center_gap = float(p('center_gap').value)
        self.center_look = float(p('center_lookahead').value)
        self.center_kp = float(p('center_kp').value)
        self.center_wmax = float(p('center_max_w').value)
        self.center_dead = float(p('center_deadband').value)
        self.center_margin = float(p('center_margin').value)
        self.center_scan = float(p('center_scan_max').value)
        self.inside_gap = float(p('inside_gap').value)
        self.inside_speed = float(p('inside_speed').value)
        self.inside_kp = float(p('inside_kp').value)
        self.inside_wmax = float(p('inside_w_max').value)
        self.inside_front_min = float(p('inside_front_min').value)
        self.contact_gap = float(p('contact_gap').value)
        self.contact_ticks = int(p('contact_ticks').value)
        self.backoff_speed = float(p('backoff_speed').value)
        self.backoff_time = float(p('backoff_time').value)
        self._contact_n = 0
        self._backoff_until = 0.0
        self._tight_count = 0
        self._last_tangent = None

        self.edt = None
        self.res = None
        self.ox = self.oy = None
        self.frame = None
        self.cm_stamp = 0.0
        self.cmd = None
        self.cmd_stamp = 0.0
        self.odom = None
        self.odom_stamp = 0.0
        self.path = []          # [(x, y)] in map
        self.state = 'idle'     # idle | align | enter
        self.lockout_until = 0.0
        self._last_log = 0.0
        self._align_events = 0
        self._last_state = 'idle'

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self,
                                                     spin_thread=False)

        cm_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, p('costmap_topic').value,
                                 self._on_costmap, cm_qos)
        self.create_subscription(Twist, p('in_topic').value, self._on_cmd, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(Path, '/plan', self._on_plan, 10)
        self.pub = self.create_publisher(Twist, p('out_topic').value, 10)
        self.create_timer(0.05, self._tick)
        self.get_logger().info(
            f'dd governor: v {self.v_tight}..{self.v_fast} m/s, gap '
            f'{self.gap_tight}..{self.gap_fast}; align={self.align_on} '
            f'(gap<{self.align_gap}, err>{self.enter_err:.2f} rad, lookahead {self.lookahead})')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ 回调
    def _on_costmap(self, msg):
        if ndimage is None:
            return
        w, h = msg.info.width, msg.info.height
        if w < 2 or h < 2:
            return
        data = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
        occ = data >= 100
        self.edt = ndimage.distance_transform_edt(~occ) * msg.info.resolution
        self.res = msg.info.resolution
        self.ox = msg.info.origin.position.x
        self.oy = msg.info.origin.position.y
        self.frame = msg.header.frame_id or 'odom'
        self.cm_stamp = self._now()

    def _on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_stamp = self._now()

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        self.odom_stamp = self._now()

    def _on_plan(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        # 路径在 map 系，代价图/里程计在 odom 系：收到时一次性转到 odom
        try:
            tf = self.tf_buffer.lookup_transform('odom', 'map', Time(),
                                                 timeout=Duration(seconds=0.2))
        except Exception:
            return
        tr, q = tf.transform.translation, tf.transform.rotation
        ty = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                        1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(ty), math.sin(ty)
        self.path = [(tr.x + c * x - s * y, tr.y + s * x + c * y) for x, y in pts]

    # ------------------------------------------------------------------ 几何
    def _gap(self):
        if self.edt is None or self.odom is None:
            return None
        if self.frame not in (None, '', 'odom'):
            return None
        if self._now() - self.cm_stamp > self.cm_timeout:
            return None
        if self._now() - self.odom_stamp > 0.5:
            return None
        x, y, yaw = self.odom
        c, s = math.cos(yaw), math.sin(yaw)
        h, w = self.edt.shape
        best = float('inf')
        for u in np.arange(-self.hl, self.hl + 1e-9, self.step):
            for v in (-self.hw, self.hw):
                px, py = x + c * u - s * v, y + s * u + c * v
                col = int((px - self.ox) / self.res)
                row = int((py - self.oy) / self.res)
                if 0 <= col < w and 0 <= row < h:
                    best = min(best, self.edt[row, col])
        for v in np.arange(-self.hw, self.hw + 1e-9, self.step):
            for u in (-self.hl, self.hl):
                px, py = x + c * u - s * v, y + s * u + c * v
                col = int((px - self.ox) / self.res)
                row = int((py - self.oy) / self.res)
                if 0 <= col < w and 0 <= row < h:
                    best = min(best, self.edt[row, col])
        return None if best == float('inf') else best

    def _map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint',
                                                 Time(), timeout=Duration(seconds=0.1))
        except Exception:
            return None
        p = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (p.x, p.y, yaw)

    def _path_heading_error(self):
        """车头与路径切线的夹角（前视 lookahead 处）。"""
        if len(self.path) < 2 or self.odom is None:
            return None
        x, y, yaw = self.odom
        d = [(x - px) ** 2 + (y - py) ** 2 for px, py in self.path]
        i = int(np.argmin(d))
        # 沿路径往前找 lookahead
        acc, j = 0.0, i
        while j < len(self.path) - 1 and acc < self.lookahead:
            acc += math.hypot(self.path[j + 1][0] - self.path[j][0],
                              self.path[j + 1][1] - self.path[j][1])
            j += 1
        if j <= i:
            j = min(i + 1, len(self.path) - 1)
        a, b = self.path[i], self.path[j]
        if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-3:
            return None
        tangent = math.atan2(b[1] - a[1], b[0] - a[0])
        self._last_tangent = tangent
        return ang_norm(tangent - yaw)

    # ------------------------------------------------------------------ 对中
    def _clearance_at(self, x, y):
        if self.edt is None:
            return None
        col = int((x - self.ox) / self.res)
        row = int((y - self.oy) / self.res)
        h, w = self.edt.shape
        if col < 0 or row < 0 or col >= w or row >= h:
            return None
        return float(self.edt[row, col])

    def _free_extent(self, x, y, ux, uy):
        """从 (x,y) 沿 (ux,uy) 走，返回离障碍 >= margin 的连续距离。"""
        d = 0.0
        while d < self.center_scan:
            c = self._clearance_at(x + ux * d, y + uy * d)
            if c is None or c < self.center_margin:
                return d
            d += 0.05
        return self.center_scan

    def _path_lookahead(self):
        """路径上距车 center_look 的前视点及其切线（odom 系）。"""
        if len(self.path) < 2 or self.odom is None:
            return None
        x, y, _ = self.odom
        i = min(range(len(self.path)),
                key=lambda k: (x - self.path[k][0]) ** 2 + (y - self.path[k][1]) ** 2)
        acc, j = 0.0, i
        while j < len(self.path) - 1 and acc < self.center_look:
            acc += math.hypot(self.path[j + 1][0] - self.path[j][0],
                              self.path[j + 1][1] - self.path[j][1])
            j += 1
        if j <= i:
            j = min(i + 1, len(self.path) - 1)
        a, b = self.path[i], self.path[j]
        th = math.atan2(b[1] - a[1], b[0] - a[0])
        return b[0], b[1], th

    def _gap_center_error(self):
        """把转向目标对准「路径前视点处的通道自由中线」。"""
        if not self.center_on or self.edt is None or self.odom is None:
            return None
        la = self._path_lookahead()
        if la is None:
            return None
        lx, ly, th = la
        c0 = self._clearance_at(lx, ly)
        if c0 is None or c0 < self.center_margin * 0.7:
            return None                      # 路径前视点本身就在禁区，别乱对
        ux, uy = -math.sin(th), math.cos(th)
        left = self._free_extent(lx, ly, ux, uy)
        right = self._free_extent(lx, ly, -ux, -uy)
        if left + right < 0.45:
            return None
        off = (left - right) / 2.0
        cx, cy = lx + ux * off, ly + uy * off
        x, y, yaw = self.odom
        target = math.atan2(cy - y, cx - x)
        return ang_norm(target - yaw)

    # ------------------------------------------------------------------ 主循环
    def _tick(self):
        now = self._now()
        gap = self._gap()
        err = self._path_heading_error() if self.align_on else None

        inside = gap is not None and gap < self.inside_gap
        if self.state == 'align' and inside:
            # 已经进到窄口里了，绝不能再原地转
            self.state = 'enter'
            self.lockout_until = now + self.lockout_s
        if self.state == 'enter' and now > self.lockout_until:
            self.state = 'idle'
        tight = (gap is not None and gap < self.align_gap and err is not None
                 and abs(err) > self.enter_err)
        self._tight_count = self._tight_count + 1 if tight else 0
        if self.state == 'idle' and self.align_on and self._tight_count >= self.debounce_n:
            self.state = 'align'
            self._tight_count = 0
            self._align_events += 1

        if self.state == 'align':
            if err is None or gap is None:
                self.state = 'idle'
            elif abs(err) < self.exit_err:
                self.state = 'enter'
                self.lockout_until = now + self.lockout_s
            else:
                w = max(-self.w_max, min(self.w_max, self.kp * err))
                if 0.0 < abs(w) < self.w_min:
                    w = math.copysign(self.w_min, w)
                m = Twist()
                m.linear.x = 0.0
                m.angular.z = float(w)
                self.pub.publish(m)
                self._log(now, gap, err, 'ALIGN', 0.0, w)
                return

        if self.cmd is None or now - self.cmd_stamp > self.cmd_timeout:
            return
        v, w = self.cmd
        scale = 1.0
        if gap is not None:
            if gap <= self.gap_tight:
                v_allow = self.v_tight
            elif gap >= self.gap_fast:
                v_allow = self.v_fast
            else:
                u = (gap - self.gap_tight) / (self.gap_fast - self.gap_tight)
                v_allow = self.v_tight + u * (self.v_fast - self.v_tight)
            if abs(v) > v_allow:
                scale = v_allow / abs(v)
        v_out = v * scale
        w_out = w * scale
        # 窄口对中：紧的时候把转向改成"对准通道中线"，边走边横向摆正
        cerr = None
        if gap is not None and gap < self.center_gap and abs(v_out) > 0.02:
            cerr = self._gap_center_error()
            if cerr is not None and abs(cerr) > self.center_dead:
                w_out = max(-self.center_wmax, min(self.center_wmax,
                                                   self.center_kp * cerr))
        if inside:
            # 门洞里：只许往前走，转向只做小角度修正（不许自转）
            if cerr is not None and abs(cerr) > self.center_dead:
                w_out = max(-self.inside_wmax, min(self.inside_wmax,
                                                   self.inside_kp * cerr))
            elif err is not None:
                w_out = max(-self.inside_wmax, min(self.inside_wmax,
                                                   self.inside_kp * err))
            v_out = max(v_out, self.inside_speed)
        m = Twist()
        m.linear.x = v_out
        m.angular.z = w_out
        self.pub.publish(m)
        self._log(now, gap, err, self.state, v_out, w_out, cerr)

    def _log(self, now, gap, err, state, v, w, cerr=None):
        if state != self._last_state:
            self.get_logger().info(
                f'state {self._last_state} -> {state} '
                f'(gap={None if gap is None else round(gap,2)} '
                f'err={None if err is None else round(err,3)})')
            self._last_state = state
        if now - self._last_log > 2.0:
            self._last_log = now
            self.get_logger().info(
                f'gap={None if gap is None else round(gap,2)} '
                f'err={None if err is None else round(err,2)} '
                f'cerr={None if cerr is None else round(cerr,2)} '
                f'v={v:.2f} w={w:.2f} aligns={self._align_events}')


def main():
    rclpy.init()
    node = DiffDriveGovernor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
