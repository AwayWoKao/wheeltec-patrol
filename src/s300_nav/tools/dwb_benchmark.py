#!/usr/bin/env python3
"""DWB 单次导航基准测试：记录 /odom + /cmd_vel，发一个 NavigateToPose 目标，输出 JSON 指标。

用法：
    python3 dwb_benchmark.py --x 2.6 --y 3.6 --yaw 0.0 \
        --out /tmp/bench/base_run1.json \
        --launch-log /tmp/bench/launch_base.log

指标（全部来自本次实际数据，不估算）：
    status             Nav2 action 结果状态（SUCCEEDED / ABORTED / timed_out / rejected ...）
    elapsed_s          wall clock：从 send_goal 到 action 结束（RTF≈1.00，见报告）
    path_len_m         /odom 轨迹累计弧长
    distance_actual_m  起点到终点的直线位移（净位移，非弧长）
    v_mean             全部 odom 采样 |linear.x| 的均值（含静止样本）
    v_mean_moving      仅 |v|>0.02 的样本均值
    v_max              max |linear.x|
    a_max              max |Δv|/Δt（相邻 odom 采样，sim time）
    alpha_max          max |Δω|/Δt
    stop_go_count      「|v|<0.02 持续≥0.2 s，随后 |v|>0.05」的次数（跳过起步前静止段）
    static_ratio       |v|<0.02 且 |ω|<0.02 的采样占比
    final_xy_error     终点 odom 位置与目标 xy 的距离
    final_yaw_error    终点 odom yaw 与目标 yaw 的差（rad，归一化到 ±π）
    min_clearance_m    轨迹每个采样点到 patrol_world.pgm 最近 occupied 栅格的距离（EDT，0.05 m）
    recoveries         本 run 期间 launch log 新增的 "Running spin"/"Running backup" 行数

退出码：0 = 测到数据（无论导航成功与否）；1 = 无数据 / 参数错误。
"""
import argparse
import json
import math
import os
import re
import sys
import time

import numpy as np

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.duration import Duration
import tf2_ros

from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path


# --------------------------------------------------------------------------- 地图
def load_pgm(path):
    """返回 flipud 后的 numpy 数组（行 0 = 地图最下面），与 analyze_patrol_trajectory.py 一致。"""
    with open(path, 'rb') as f:
        data = f.read()
    idx, fields = 0, []
    while len(fields) < 4:
        if data[idx:idx + 1] == b'#':
            while data[idx:idx + 1] not in (b'\n', b''):
                idx += 1
            continue
        if data[idx:idx + 1].isspace():
            idx += 1
            continue
        start = idx
        while data[idx:idx + 1] and not data[idx:idx + 1].isspace():
            idx += 1
        fields.append(data[start:idx].decode())
    idx += 1
    w, h = int(fields[1]), int(fields[2])
    arr = np.frombuffer(data[idx:idx + w * h], dtype=np.uint8)
    return np.flipud(arr.reshape(h, w)), w, h


def default_map_path():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [os.path.join(here, '..', 'maps', 'patrol_world.pgm')]
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.append(os.path.join(get_package_share_directory('s300_nav'),
                                  'maps', 'patrol_world.pgm'))
    except Exception:
        pass
    for c in cands:
        if os.path.exists(c):
            return os.path.abspath(c)
    return None


# /odom 由 gz DiffDrive 用轮速积分，原点 = 出生点；地图系原点在 (-10,-7)，
# 出生点在 (-8.2, 0)，所以 odom -> map 只差一个固定平移（实测确认，非启发式）。
OFFSET = (-8.2, 0.0)


class ClearanceMap:
    def __init__(self, path, res=0.05, origin=(-10.0, -7.0)):
        img, w, h = load_pgm(path)
        self.img, self.w, self.h = img, w, h
        self.res, self.ox, self.oy = res, origin[0], origin[1]
        occ = img < 50
        try:
            from scipy import ndimage
            self.dist = ndimage.distance_transform_edt(~occ) * res
        except ImportError:  # 退化：BFS，够用
            self.dist = self._bfs(occ)

    def _bfs(self, occ):
        from collections import deque
        d = np.full(occ.shape, np.inf)
        q = deque()
        ys, xs = np.nonzero(occ)
        for y, x in zip(ys, xs):
            d[y, x] = 0.0
            q.append((y, x))
        while q:
            y, x = q.popleft()
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = y + dy, x + dx
                if 0 <= ny < occ.shape[0] and 0 <= nx < occ.shape[1]:
                    nd = d[y, x] + 1.0
                    if nd < d[ny, nx]:
                        d[ny, nx] = nd
                        q.append((ny, nx))
        return d * self.res

    def at(self, x, y):
        c = int(round((x - self.ox) / self.res - 0.5))
        r = int(round((y - self.oy) / self.res - 0.5))
        if c < 0 or r < 0 or c >= self.w or r >= self.h:
            return 0.0
        return float(self.dist[r, c])

    def gap_at(self, x, y, yaw, hl=0.40, hw=0.30, step=0.04):
        """车体（0.80 x 0.60）边线到最近障碍的距离 = 真正的「不撞」余量。
        中心距会高估安全性：车 45° 贴墙时中心距 0.35 m，角已经压线。"""
        c, s = math.cos(yaw), math.sin(yaw)
        best = float('inf')
        for u in np.arange(-hl, hl + 1e-9, step):
            for v in (-hw, hw):
                d = self.at(x + c * u - s * v, y + s * u + c * v)
                if d < best:
                    best = d
        for v in np.arange(-hw, hw + 1e-9, step):
            for u in (-hl, hl):
                d = self.at(x + c * u - s * v, y + s * u + c * v)
                if d < best:
                    best = d
        return best


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def ang_norm(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


# --------------------------------------------------------------------------- 节点
class BenchNode(Node):
    def __init__(self):
        super().__init__('dwb_benchmark',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.odom = []   # (t, x, y, yaw, v, w)
        self.cmd = []    # (t, v, w)
        self.create_subscription(Odometry, '/odom', self._on_odom, 50)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 50)
        self.offset = OFFSET  # 兜底：odom -> map 平移常量的起点平移
        # map->odom（AMCL）。/odom 是轮速积分，会漂；地图系指标必须用 AMCL 校正后的位姿，
        # 否则 min_clearance / final_xy_error 会被轮式里程计漂移污染（实测 5 个 run 后漂 ~0.5 m）。
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=60.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=False)
        self.map_odom = []   # (t, x, y, yaw) 采样到的 map->odom
        self.plan = []       # (t, [(x, y), ...]) planner_server 发的 /plan（map 系）
        self.create_subscription(Path, '/plan', self._on_plan, 10)

    def _on_plan(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        self.plan.append((t, [(p.pose.position.x, p.pose.position.y)
                              for p in msg.poses]))

    def plan_at(self, t):
        """时间上最接近且不晚于 t 的路径。"""
        if not self.plan:
            return None
        k = 0
        for i in range(len(self.plan)):
            if self.plan[i][0] <= t:
                k = i
            else:
                break
        return self.plan[k][1]

    def sample_map_odom(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'odom', Time(),
                                                 timeout=Duration(seconds=0.5))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'map->odom 查询失败: {e}')
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        tr, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.map_odom.append((t, tr.x, tr.y, yaw))

    def to_map(self, t, x, y, yaw):
        """odom 位姿 -> map 位姿：用时间上最接近的 map->odom 变换（分段线性插值）。"""
        if not self.map_odom:
            return x + OFFSET[0], y + OFFSET[1], yaw, 'odom_offset'
        ms = self.map_odom
        if len(ms) == 1 or t <= ms[0][0]:
            k = 0
        elif t >= ms[-1][0]:
            k = len(ms) - 1
        else:
            k = max(i for i in range(len(ms)) if ms[i][0] <= t)
        a = ms[k]
        b = ms[min(k + 1, len(ms) - 1)]
        if b[0] > a[0] + 1e-6:
            u = min(max((t - a[0]) / (b[0] - a[0]), 0.0), 1.0)
        else:
            u = 0.0
        tx = a[1] + u * (b[1] - a[1])
        ty = a[2] + u * (b[2] - a[2])
        th = a[3] + u * ang_norm(b[3] - a[3])
        c, s = math.cos(th), math.sin(th)
        return c * x - s * y + tx, s * x + c * y + ty, yaw + th, 'amcl_map_odom'

    def _on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z
        self.odom.append((t, p.x, p.y, yaw, v, w))

    def _on_cmd(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        self.cmd.append((t, msg.linear.x, msg.angular.z))


# --------------------------------------------------------------------------- 指标
def _dist_to_polyline(pt, poly):
    """点到折线的最短距离（cross-track error）。"""
    best = float('inf')
    px, py = pt
    for (ax, ay), (bx, by) in zip(poly, poly[1:]):
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        if L2 < 1e-12:
            d = math.hypot(px - ax, py - ay)
        else:
            u = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
            d = math.hypot(px - (ax + u * dx), py - (ay + u * dy))
        if d < best:
            best = d
    return best


def _polyline_len(poly):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poly, poly[1:]))


def compute_metrics(node, goal, t_start, t_end, wall_elapsed, clr, new_recoveries, status):
    o = node.odom
    m = {
        'status': status,
        'elapsed_s': round(wall_elapsed, 3),
        'n_odom_samples': len(o),
        'recoveries': new_recoveries,
    }
    if not o:
        return m
    t0 = o[0][0]
    x0, y0, yaw0, frame_src = node.to_map(o[0][0], o[0][1], o[0][2], o[0][3])
    tf = o[-1][0]
    xf, yf, yawf, _ = node.to_map(o[-1][0], o[-1][1], o[-1][2], o[-1][3])

    # 弧长
    path = 0.0
    for a, b in zip(o, o[1:]):
        path += math.hypot(b[1] - a[1], b[2] - a[2])

    vs = np.array([s[4] for s in o], dtype=float)
    ws = np.array([s[5] for s in o], dtype=float)
    ts = np.array([s[0] for s in o], dtype=float)

    a_max = 0.0
    alpha_max = 0.0
    for i in range(1, len(o)):
        dt = ts[i] - ts[i - 1]
        if 0.004 < dt < 0.5:
            a_max = max(a_max, abs(vs[i] - vs[i - 1]) / dt)
            alpha_max = max(alpha_max, abs(ws[i] - ws[i - 1]) / dt)

    # stop & go
    stop_go = 0
    stopped_since = None
    started = False
    for i in range(len(o)):
        v = abs(vs[i])
        if not started:
            if v > 0.05:
                started = True
            continue
        if v < 0.02:
            if stopped_since is None:
                stopped_since = ts[i]
        elif v > 0.05:
            if stopped_since is not None and ts[i] - stopped_since >= 0.2:
                stop_go += 1
            stopped_since = None

    static_ratio = float(np.mean((np.abs(vs) < 0.02) & (np.abs(ws) < 0.02))) if len(vs) else 0.0
    moving = np.abs(vs) > 0.02

    m.update({
        'path_len_m': round(path, 3),
        'distance_actual_m': round(math.hypot(xf - x0, yf - y0), 3),
        'v_mean': round(float(np.mean(np.abs(vs))), 4),
        'v_mean_moving': round(float(np.mean(np.abs(vs[moving]))) if moving.any() else 0.0, 4),
        'v_max': round(float(np.max(np.abs(vs))), 4),
        'a_max': round(a_max, 4),
        'alpha_max': round(alpha_max, 4),
        'stop_go_count': int(stop_go),
        'static_ratio': round(static_ratio, 4),
        'final_xy_error': round(math.hypot(goal[0] - xf, goal[1] - yf), 4),
        'final_yaw_error': round(abs(ang_norm(goal[2] - yawf)), 4),
        'pose_frame_source': frame_src,
        'n_map_odom_samples': len(node.map_odom),
        'start_xy': [round(x0, 3), round(y0, 3)],
        'final_xy': [round(xf, 3), round(yf, 3)],
        'elapsed_sim_s': round(tf - t0, 3),
        'sim_started': round(t0 - t_start, 3),
        'sim_ended': round(t_end - tf, 3),
    })
    poses = []
    for s in o:
        mx, my, myaw, _src = node.to_map(s[0], s[1], s[2], s[3])
        poses.append((s[0], mx, my, myaw))

    if clr is not None:
        cd = [clr.at(mx, my) for (_, mx, my, _) in poses]
        gaps = [clr.gap_at(mx, my, myaw) for (_, mx, my, myaw) in poses]
        m['min_clearance_m'] = round(float(min(cd)), 4)
        m['mean_clearance_m'] = round(float(np.mean(cd)), 4)
        m['min_body_gap_m'] = round(float(min(gaps)), 3)
        m['mean_body_gap_m'] = round(float(np.mean(gaps)), 3)
        # 车体边线 <=0.005 m 视为「贴住/压线」；这是硬否决项
        m['contact_samples'] = int(sum(1 for g in gaps if g <= 0.005))
    else:
        m['min_clearance_m'] = None
        m['min_body_gap_m'] = None
        m['contact_samples'] = None
        gaps = [None] * len(o)

    # 横向跟踪误差：map 位姿到 /plan 折线的垂距
    cts = []
    for (t, mx, my, _) in poses:
        pl = node.plan_at(t)
        cts.append(_dist_to_polyline((mx, my), pl) if pl and len(pl) > 1 else None)
    ctv = [c for c in cts if c is not None]
    if ctv:
        m['cross_track_rms'] = round(float(np.sqrt(np.mean(np.square(ctv)))), 4)
        m['cross_track_max'] = round(float(np.max(ctv)), 4)
    else:
        m['cross_track_rms'] = None
        m['cross_track_max'] = None
    if node.plan:
        m['plan_len_m'] = round(_polyline_len(node.plan[0][1]), 3)
        m['n_plans'] = len(node.plan)
    else:
        m['plan_len_m'] = None
        m['n_plans'] = 0

    # 分段 profile：每 0.5 m 一段，看哪一段慢 / 哪一段贴墙
    cum = [0.0]
    for a, b in zip(o, o[1:]):
        cum.append(cum[-1] + math.hypot(b[1] - a[1], b[2] - a[2]))
    total = cum[-1]
    prof = []
    step = 0.5
    j = 0
    while j * step < total:
        lo, hi = j * step, (j + 1) * step
        sel = [i for i in range(len(o)) if lo <= cum[i] < hi]
        j += 1
        if len(sel) < 2:
            continue
        vt = [abs(vs[i]) for i in sel]
        gg = [gaps[i] for i in sel if gaps[i] is not None]
        cc = [cts[i] for i in sel if cts[i] is not None]
        prof.append({
            's0': round(lo, 2),
            't': round(ts[sel[-1]] - ts[sel[0]], 2),
            'v_mean': round(float(np.mean(vt)), 3),
            'gap_min': round(float(min(gg)), 2) if gg else None,
            'ct_max': round(float(max(cc)), 3) if cc else None,
        })
    m['profile'] = prof
    return m


RECOVERY_PAT = re.compile(r'(Running spin|Running backup)')


def count_recoveries(path):
    if not path or not os.path.exists(path):
        return 0
    try:
        with open(path, 'r', errors='replace') as f:
            return sum(1 for line in f if RECOVERY_PAT.search(line))
    except Exception:
        return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--x', type=float, required=True)
    ap.add_argument('--y', type=float, required=True)
    ap.add_argument('--yaw', type=float, default=0.0)
    ap.add_argument('--out', required=True)
    ap.add_argument('--timeout', type=float, default=200.0)
    ap.add_argument('--settle', type=float, default=0.6, help='发目标前等多久（收 odom）')
    ap.add_argument('--map', default=None)
    ap.add_argument('--map-res', type=float, default=0.05)
    ap.add_argument('--map-origin', type=float, nargs=2, default=(-10.0, -7.0))
    ap.add_argument('--launch-log', default=None)
    ap.add_argument('--dump-series', action='store_true',
                    help='把 odom/cmd 时序也写进 JSON（查「为什么这一段慢」用）')
    args = ap.parse_args()

    map_path = args.map or default_map_path()
    clr = ClearanceMap(map_path, args.map_res, tuple(args.map_origin)) if map_path else None

    rclpy.init()
    node = BenchNode()
    node.get_logger().info(f'clearance map: {map_path}')

    # 等 /odom 有数据
    t_wait = time.monotonic()
    while len(node.odom) < 3 and time.monotonic() - t_wait < 20.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(node.odom) < 3:
        node.get_logger().error('/odom 没有数据')
        node.destroy_node()
        rclpy.shutdown()
        print(json.dumps({'status': 'no_odom'}))
        return 1

    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    if not client.wait_for_server(timeout_sec=30.0):
        node.get_logger().error('/navigate_to_pose action server 不可用')
        node.destroy_node()
        rclpy.shutdown()
        print(json.dumps({'status': 'no_action_server'}))
        return 1

    # 静置 settle，跳过起步前的 odom 噪声
    t_settle = time.monotonic()
    while time.monotonic() - t_settle < args.settle:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.odom.clear()
    node.cmd.clear()
    node.sample_map_odom()

    rec0 = count_recoveries(args.launch_log)

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = args.x
    goal.pose.pose.position.y = args.y
    goal.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(args.yaw / 2.0)

    t_send = node.get_clock().now().nanoseconds * 1e-9
    wall0 = time.monotonic()
    send_future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=30.0)
    gh = send_future.result()
    if gh is None or not gh.accepted:
        node.get_logger().error('目标被拒绝')
        status = 'rejected'
        wall_elapsed = time.monotonic() - wall0
        t_end = node.get_clock().now().nanoseconds * 1e-9
        node.sample_map_odom()
        m = compute_metrics(node, (args.x, args.y, args.yaw), t_send, t_end,
                            wall_elapsed, clr, count_recoveries(args.launch_log) - rec0,
                            status)
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, 'w') as f:
            json.dump(m, f, indent=2)
        node.destroy_node()
        rclpy.shutdown()
        return 0

    res_future = gh.get_result_async()
    deadline = time.monotonic() + args.timeout
    while not res_future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    wall_elapsed = time.monotonic() - wall0
    t_end = node.get_clock().now().nanoseconds * 1e-9

    if res_future.done():
        code = res_future.result().status
        # action_msgs/GoalStatus: 4=SUCCEEDED 5=CANCELED 6=ABORTED
        status = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(code, f'code_{code}')
    else:
        status = 'timed_out'

    # 让最后一段 odom 落袋
    t_drain = time.monotonic()
    while time.monotonic() - t_drain < 0.5:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.sample_map_odom()

    rec = count_recoveries(args.launch_log) - rec0
    m = compute_metrics(node, (args.x, args.y, args.yaw), t_send, t_end,
                        wall_elapsed, clr, rec, status)
    m['cmds'] = len(node.cmd)
    if args.dump_series:
        m['odom_series'] = [[round(s[0], 2), round(s[1], 3), round(s[2], 3),
                             round(s[3], 3), round(s[4], 3), round(s[5], 3)]
                            for s in node.odom]
        m['cmd_series'] = [[round(c[0], 2), round(c[1], 3), round(c[2], 3)]
                           for c in node.cmd]
    m['wall_rtf'] = round(m.get('elapsed_sim_s', 0.0) / wall_elapsed, 3) if wall_elapsed > 0 else None
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        json.dump(m, f, indent=2)
    node.get_logger().info('RESULT ' + json.dumps(
        {k: m.get(k) for k in ('status', 'elapsed_s', 'path_len_m', 'plan_len_m',
                               'v_max', 'a_max', 'alpha_max', 'stop_go_count',
                               'final_xy_error', 'final_yaw_error', 'min_clearance_m',
                               'min_body_gap_m', 'contact_samples', 'cross_track_rms',
                               'cross_track_max', 'recoveries')}))

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
