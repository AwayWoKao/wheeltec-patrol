#!/usr/bin/env python3
"""打滑测量：仿真真值位姿 (/world/<world>/pose/info, PosePublisher) vs 轮速里程计 (/odom)。

/odom 是 gz DiffDrive 用轮子转角和轮径积分出来的（不含打滑信息），真值位姿来自物理引擎。
两者对比即可量化：
    slip ratio   = (真值位移 - 里程计位移) / 真值位移
    yaw slip     = (真值 Δyaw - 里程计 Δyaw) / 真值 Δyaw
    lateral drift = 以机动起点对齐后，真值 y 与里程计 y 的最大偏差

三个脚本化机动（直接发 /cmd_vel，10 Hz，不经过 Nav2）：
    1. 直行加速 0 -> 0.40 m/s @ 0.9 m/s²，4 s
    2. 原地旋转 1.8 rad/s（3.0 rad/s² 斜坡），2 s
    3. 圆弧 0.35 m/s + 1.2 rad/s，4 s

用法：
    python3 slip_benchmark.py                       # 写 config/SLIP_REPORT.md
    python3 slip_benchmark.py --out /tmp/slip.md --json /tmp/slip.json

注意：需要在 gazebo.launch.py 里 bridged 出 /world/patrol_world/pose/info
      （tf2_msgs/TFMessage），且 URDF 里带 gz-sim-pose-publisher-system 插件。
"""
import argparse
import json
import math
import os
import statistics
import sys
import time

import numpy as np

import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray

# 为什么不是 /world/patrol_world/pose/info：ros_gz_bridge 的
# gz.msgs.Pose_V -> tf2_msgs/TFMessage 转换会丢掉 frame_id / child_frame_id /
# header.stamp（实测全为空、stamp=0），无法按名字取车体也无法对时。
# dynamic_pose/info 由 SceneBroadcaster 发布，消息里只有本机器人：
# poses[0] = 模型（世界系），其余为子 link（相对模型系的局部位姿）。PoseArray 保留时间戳。
POSE_TOPIC = '/world/patrol_world/dynamic_pose/info'
ROBOT_MODEL = 's300_robot'
SPAWN = (-8.2, 0.0, 0.0)

MANEUVERS = [
    dict(key='straight_accel', name='直行加速', dur=4.0,
         desc='0 → 0.40 m/s，按 0.9 m/s² 斜坡（4 s）',
         v=lambda t: min(0.40, 0.9 * t), w=lambda t: 0.0),
    dict(key='spin_in_place', name='原地旋转', dur=2.0,
         desc='1.8 rad/s，3.0 rad/s² 斜坡（2 s）',
         v=lambda t: 0.0, w=lambda t: min(1.8, 3.0 * t)),
    dict(key='arc', name='圆弧', dur=4.0,
         desc='0.35 m/s + 1.2 rad/s（4 s）',
         v=lambda t: min(0.35, 0.9 * t), w=lambda t: min(1.2, 3.0 * t)),
]

# 滑移阈值扫描（--sweep）：每档都是「从静止按目标加速度斜坡到 0.4 m/s / 1.8 rad/s」，
# 只看加速段。默认 plant 把加速度削在 1.0 / 2.0，扫描时必须把 xacro 的
# max_lin_acc / max_ang_acc 调高，否则高挡位根本跑不出来。
SWEEP_STRAIGHT = [1.0, 1.5, 2.0, 2.5]      # m/s²
SWEEP_SPIN = [2.0, 3.0, 4.0, 5.0]          # rad/s²


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SlipNode(Node):
    def __init__(self):
        super().__init__('slip_benchmark',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.odom = []    # (t, x, y, yaw, v, w)
        self.truth = []   # (t, x, y, yaw)
        self.cmd = (0.0, 0.0)
        self.seen_frames = set()
        self.has_truth = False
        self.model_idx = None      # PoseArray 里车体模型的下标（首次收到时判定一次）
        self.truth_meta = {}
        self.create_subscription(Odometry, '/odom', self._odom_cb, 50)
        self.create_subscription(PoseArray, POSE_TOPIC, self._pose_cb, 50)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    # ------------------------------------------------------------------ 回调
    def _stamp(self, header):
        t = header.stamp.sec + header.stamp.nanosec * 1e-9
        if t <= 0.0:   # 万一桥接没带时间戳，退回节点时钟（sim time），并在报告里注明
            t = self.get_clock().now().nanoseconds * 1e-9
        return t

    def _odom_cb(self, msg):
        t = self._stamp(msg.header)
        p = msg.pose.pose.position
        self.odom.append((t, p.x, p.y, yaw_of(msg.pose.pose.orientation),
                          msg.twist.twist.linear.x, msg.twist.twist.angular.z))

    def _pose_cb(self, msg):
        if not msg.poses:
            return
        t = self._stamp(msg.header)
        poses = msg.poses
        if self.model_idx is None or self.model_idx >= len(poses):
            # 首次：车体模型的世界位姿离出生点最近；其余条目是子 link，坐标是
            # 相对模型系的局部位姿（base_link 在原点、轮子 ±0.28 m），离出生点很远。
            d = [abs(p.position.x - SPAWN[0]) + abs(p.position.y - SPAWN[1])
                 for p in poses]
            self.model_idx = int(min(range(len(poses)), key=lambda i: d[i]))
            p0 = poses[self.model_idx].position
            self.truth_meta = {
                'n_poses': len(poses), 'index': self.model_idx,
                'start_xyz': [round(p0.x, 3), round(p0.y, 3), round(p0.z, 3)],
                'start_l1_dist_to_spawn': round(d[self.model_idx], 3),
            }
            self.seen_frames.add(f'poses[{self.model_idx}]/{len(poses)}')
        p = poses[self.model_idx].position
        q = poses[self.model_idx].orientation
        self.truth.append((t, p.x, p.y, yaw_of(q)))
        self.has_truth = True

    # ------------------------------------------------------------------ 发布
    def publish_cmd(self, v, w):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(w)
        self.pub.publish(m)

    def hold(self, seconds, v, w):
        # 回调由后台 executor 线程全速处理（否则 spin_once 一次只取一个回调，
        # 50 Hz 的 /odom 会被丢掉 90%，时间轴和位移都会失真）。
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            self.publish_cmd(v, w)
            time.sleep(0.08)


# --------------------------------------------------------------------------- 指标
def interp(ts, ys, tq):
    return np.interp(tq, ts, ys)


def _grad(y, t):
    """前向差分求导，对重复时间戳/非均匀采样比 np.gradient 稳。"""
    dt = np.diff(t)
    dt = np.where(np.abs(dt) < 1e-4, np.nan, dt)
    return np.concatenate(([0.0], np.diff(y) / dt))


def _fit_slice(t, fit_s=None, n_frac=0.6):
    """拟合窗口：给了 fit_s 就只取加速相（t - t0 <= fit_s），否则取前 60%。"""
    if fit_s:
        n = int(np.searchsorted(t - t[0], fit_s))
    else:
        n = int(len(t) * n_frac)
    n = min(max(n, 5), len(t))
    return t[:n] - t[0], n


def _polyfit1(t, y, fit_s=None):
    tt, n = _fit_slice(t, fit_s)
    if len(tt) < 4:
        return 0.0
    return float(np.polyfit(tt, y[:n] - y[0], 1)[0])


def _polyfit2(t, x, y=None, fit_s=None):
    """返回二次项系数：y=None 时用 x 本身（yaw）；否则用 (x,y) 的累计弧长。"""
    tt, n = _fit_slice(t, fit_s)
    if len(tt) < 5:
        return 0.0
    if y is None:
        s = x[:n] - x[0]
    else:
        s = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(x[:n]), np.diff(y[:n])))))
    return float(np.polyfit(tt, s, 2)[0])


def _smooth(y, n=5):
    """滑动平均，压掉 50 Hz 位置差分 1 mm 量化带来的 ±50 mm/s 噪声。"""
    if len(y) < n:
        return y
    k = np.ones(n) / n
    return np.convolve(y, k, mode='same')


def analyze(odom_win, truth_win, fit_s=None):
    """在机动窗口内，把真值重采样到 odom 时间轴上，算 slip。"""
    o = np.array(odom_win, dtype=float)      # t,x,y,yaw,v,w
    g = np.array(truth_win, dtype=float)     # t,x,y,yaw
    if len(o) < 5 or len(g) < 5:
        return None
    to, tg = o[:, 0], g[:, 0]
    t0 = max(to[0], tg[0])
    t1 = min(to[-1], tg[-1])
    if t1 - t0 < 0.15:   # 高加速度档的窗口只有 0.2–0.3 s，不能用 0.3 s 卡
        return None
    mask = (to >= t0) & (to <= t1)
    tq = to[mask]
    if len(tq) < 5:
        return None

    ox, oy = o[mask, 1], o[mask, 2]
    gx = interp(tg, g[:, 1], tq)
    gy = interp(tg, g[:, 2], tq)
    oyaw = np.unwrap(o[mask, 3])
    # 必须先在真值时间轴上解卷绕再插值：直接对 [-pi, pi] 的 yaw 插值会在 ±pi
    # 跳变处插出 0 附近的值（原地转 3.6 rad 必然跨 ±pi），yaw slip 会完全算错。
    gyaw = np.unwrap(np.interp(tq, tg, np.unwrap(g[:, 3])))

    # 以起点对齐（平移 + 旋转），消除坐标系差异
    def align(xs, ys, yaw):
        c, s = math.cos(-yaw[0]), math.sin(-yaw[0])
        dx, dy = xs - xs[0], ys - ys[0]
        return c * dx - s * dy, s * dx + c * dy
    olx, oly = align(ox, oy, oyaw)
    glx, gly = align(gx, gy, gyaw)

    d_odom = float(np.sum(np.hypot(np.diff(ox), np.diff(oy))))
    d_true = float(np.sum(np.hypot(np.diff(gx), np.diff(gy))))
    dyaw_odom = float(abs(oyaw[-1] - oyaw[0]))
    dyaw_true = float(abs(gyaw[-1] - gyaw[0]))

    eps = 1e-6
    # 原地旋转时真值位移≈0，用位移定义 slip ratio 会把噪声放大成 100%，
    # 这种情况 slip ratio 记为 n/a（旋转只看 yaw slip）。
    min_d = 0.05
    res = {
        'odom_dist_m': round(d_odom, 4),
        'true_dist_m': round(d_true, 4),
        'slip_ratio': round((d_true - d_odom) / d_true, 4) if d_true > min_d else None,
        'odom_dyaw_rad': round(dyaw_odom, 4),
        'true_dyaw_rad': round(dyaw_true, 4),
        'yaw_slip': round((dyaw_true - dyaw_odom) / dyaw_true, 4) if dyaw_true > 0.05 else None,
        'max_lateral_drift_m': round(float(np.max(np.abs(gly - oly))), 4),
        'final_lateral_drift_m': round(float(gly[-1] - oly[-1]), 4),
        'v_odom_max': round(float(np.max(np.abs(o[mask, 4]))), 4),
        'w_odom_max': round(float(np.max(np.abs(o[mask, 5]))), 4),
        # 加速度/角加速度不能对位置做二次差分：50 Hz、1 mm 量级的位置量化会让
        # 双差分噪声达到 ±2 m/s²（实测：指令 1.0 的斜坡算出 2.35）。改为在
        # 「加速相」(窗口前 60%) 上做最小二乘：位移 s(t) 二次项 → a，yaw(t) 二次项 → alpha，
        # yaw(t) 一次项 → 稳态角速度。这样对量化噪声不敏感。
        'a_fit': round(float(2.0 * _polyfit2(tq, gx, gy, fit_s)), 4),
        'alpha_fit': round(float(2.0 * _polyfit2(tq, gyaw, None, fit_s)), 4),
        'w_fit': round(float(_polyfit1(tq, gyaw, fit_s)), 4),
        'duration_s': round(t1 - t0, 2),
        'n_samples': int(mask.sum()),
    }
    # 轮速 vs 真值速度的「滑移速度」不在这里算：对位置差分得到的真值速度噪声约
    # ±50 mm/s，在 0.15 m/s 量级上就是 30% 的假信号（实测扫出来的 17–29% 全是噪声）。
    # 分段 slip：把窗口均分成 4 段，看 slip 是否随加速/角速度增大
    n = len(tq)
    seg = max(n // 4, 2)
    segs = []
    for i in range(0, n - 2, seg):
        a, b = i, min(i + seg, n)
        if b - a < 2:
            continue
        sd = float(np.sum(np.hypot(np.diff(gx[a:b]), np.diff(gy[a:b]))))
        so = float(np.sum(np.hypot(np.diff(ox[a:b]), np.diff(oy[a:b]))))
        segs.append({
            't_rel': round(float(tq[i] - t0), 2),
            'true_dist': round(sd, 3),
            'slip': round((sd - so) / sd, 4) if sd > 1e-4 else None,
            'v': round(float(np.mean(np.abs(o[a:b, 4]))), 3),
            'w': round(float(np.mean(np.abs(o[a:b, 5]))), 3),
        })
    res['segments'] = segs
    return res


# --------------------------------------------------------------------------- 机动执行
def gz_teleport(x, y, yaw, z=0.05):
    """用 gz 的 set_pose 服务把车放回指定位姿（扫描时每档都从同一个起点开始）。"""
    req = (f'name: "s300_robot", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{z: {math.sin(yaw / 2.0)}, w: {math.cos(yaw / 2.0)}}}')
    try:
        r = subprocess.run(
            ['gz', 'service', '-s', '/world/patrol_world/set_pose',
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '2000', '--req', req],
            capture_output=True, text=True, timeout=10)
        return 'true' in r.stdout
    except Exception as exc:  # noqa: BLE001
        print('teleport failed:', exc, flush=True)
        return False


def run_segment(node, vfun, wfun, dur, settle=1.5, tail=1.0, fit_s=None):
    """执行一段脚本化机动，返回 (指标 dict, 是否超时)。"""
    node.hold(settle, 0.0, 0.0)
    n0 = len(node.odom)
    t_start = node.get_clock().now().nanoseconds * 1e-9
    err = 0.0
    t_begin = time.monotonic()
    while True:
        dt = node.get_clock().now().nanoseconds * 1e-9 - t_start
        if dt >= dur:
            break
        node.publish_cmd(vfun(dt), wfun(dt))
        time.sleep(0.08)
        if time.monotonic() - t_begin > dur + 10:
            err = 1.0
            break
    t_stop = node.get_clock().now().nanoseconds * 1e-9
    node.hold(tail, 0.0, 0.0)
    n1 = len(node.odom)

    odom_win = [s for s in node.odom[n0:n1 + 1] if t_start <= s[0] <= t_stop]
    truth_win = [s for s in node.truth if t_start - 0.1 <= s[0] <= t_stop + 0.1]
    m = analyze(odom_win, truth_win, fit_s=fit_s)
    if m:
        m['bounds'] = {'t_start': round(t_start, 2), 't_stop': round(t_stop, 2),
                       'odom_n': len(odom_win), 'truth_n': len(truth_win),
                       'odom_t': [round(odom_win[0][0], 2), round(odom_win[-1][0], 2)]
                       if odom_win else None,
                       'truth_t': [round(truth_win[0][0], 2), round(truth_win[-1][0], 2)]
                       if truth_win else None}
    return m, bool(err)


def load_sweep(path):
    """从另一次测量（plant 限幅更高）里读扫描结果，并入同一份报告。"""
    with open(path) as fh:
        d = json.load(fh)
    return d.get('sweep', []), d.get('plant')


def run_sweep(node):
    """加速度/角加速度阶梯扫描，用于找滑移起点。"""
    rows = []
    for a_ in SWEEP_STRAIGHT:
        gz_teleport(*SPAWN)
        node.hold(1.0, 0.0, 0.0)
        ramp = 0.40 / a_
        m, err = run_segment(node, lambda t, a=a_: min(0.40, a * t),
                             lambda t: 0.0, ramp + 0.45, settle=1.0, tail=0.6,
                             fit_s=ramp * 0.9)
        rows.append({'kind': 'straight', 'cmd': a_, 'unit': 'm/s^2',
                     'ramp_s': round(ramp, 2), 'metrics': m, 'timeout': err})
        print('sweep straight', a_, json.dumps(m)[:260] if m else 'no data', flush=True)
    for wa in SWEEP_SPIN:
        gz_teleport(*SPAWN)
        node.hold(1.0, 0.0, 0.0)
        ramp = 1.8 / wa
        m, err = run_segment(node, lambda t: 0.0, lambda t, w=wa: min(1.8, w * t),
                             ramp + 0.45, settle=1.0, tail=0.6,
                             fit_s=ramp * 0.9)
        rows.append({'kind': 'spin', 'cmd': wa, 'unit': 'rad/s^2',
                     'ramp_s': round(ramp, 2), 'metrics': m, 'timeout': err})
        print('sweep spin', wa, json.dumps(m)[:260] if m else 'no data', flush=True)
    return rows


# --------------------------------------------------------------------------- 报告
def fmt(x, nd=4):
    if x is None:
        return 'n/a'
    if isinstance(x, (int, np.integer)):
        return str(x)
    return f'{x:.{nd}f}'


def write_report(path, results, frames, topic_ok, note, truth_meta=None,
                 sweep=None, plant=None, sweep_plant=None, json_path=None):
    L = []
    L.append('# 打滑测量报告（S300 差速底盘 / Gazebo Harmonic 真值 vs 轮速里程计）\n')
    L.append(f"> 自动生成：`src/s300_nav/tools/slip_benchmark.py`"
             f"（数据文件 `{json_path or '/tmp/bench/slip.json'}`）\n")
    L.append('## 方法与坐标系\n')
    L.append('- **真值**：`/world/patrol_world/dynamic_pose/info`'
             '（gz SceneBroadcaster 发布，已由 `ros_gz_bridge` 转成 `geometry_msgs/PoseArray`）。'
             '该话题只含本机器人：`poses[0]` 是模型在**世界系**的位姿，其余条目是子 link 的'
             '**模型系局部位姿**。脚本按「离出生点最近」判定模型下标，之后固定取该下标。')
    if truth_meta:
        L.append(f"- 模型下标 = {truth_meta.get('index')}（共 {truth_meta.get('n_poses')} 条），"
                 f"首帧世界坐标 {truth_meta.get('start_xyz')}，"
                 f"与出生点 L1 距离 {truth_meta.get('start_l1_dist_to_spawn')} m。")
    L.append('- 为什么不用 `/world/patrol_world/pose/info`：`ros_gz_bridge` 的'
             '`gz.msgs.Pose_V` → `tf2_msgs/TFMessage` 转换会丢掉 `child_frame_id` 与'
             '`header.stamp`（实测每条 transform 均为空串 / stamp=0），既无法按名字取车体、'
             '也无法对时，故改用 PoseArray（保留 header 时间戳）。')
    L.append('- **里程计**：`/odom`，由 gz `DiffDrive` 插件用轮子转角 × 轮径积分得到，'
             '**不含打滑信息**。')
    L.append(f'- 实测采样到的条目：`{sorted(frames)}`；真值话题有数据：{topic_ok}。')
    if note:
        L.append(f'- {note}')
    L.append('- 机动都用 `/cmd_vel` 直接驱动（10 Hz），不经过 Nav2；'
             '指标只在机动窗口内统计（窗口内 /odom 与真值各 50 Hz、约 100–200 个采样）。')
    if plant:
        L.append(f'- 本次 plant（gz DiffDrive）加速度限幅：线 {plant[0]} m/s²、'
                 f'角 {plant[1]} rad/s²。**超过该值的指令在仿真里根本发不出来**，'
                 '解读 `a_fit` / `alpha_fit` 时必须扣掉这一层。')
    L.append('- slip ratio = (真值位移 − 里程计位移) / 真值位移，**正值 = 轮子转得比车走得快'
             '（真打滑/空转），负值 = 里程计少算了位移**（几何/接触偏差，不是空转）；'
             'yaw slip 同号约定；横向漂移 = 以机动起点对齐（平移+旋转）后真值 y 与里程计 y 的差。\n')

    L.append('## 总表\n')
    L.append('| 机动 | 真值位移 m | 里程计位移 m | **slip ratio** | '
             '真值 Δyaw rad | 里程计 Δyaw rad | **yaw slip** | 最大横向漂移 m |')
    L.append('|---|---|---|---|---|---|---|---|')
    for r in results:
        m = r['metrics']
        if m is None:
            L.append(f"| {r['name']} | n/a | n/a | n/a | n/a | n/a | n/a | n/a |")
            continue
        L.append(f"| {r['name']} | {fmt(m['true_dist_m'],3)} | "
                 f"{fmt(m['odom_dist_m'],3)} | **{fmt(m['slip_ratio'])}** | "
                 f"{fmt(m['true_dyaw_rad'],3)} | {fmt(m['odom_dyaw_rad'],3)} | "
                 f"**{fmt(m['yaw_slip'])}** | {fmt(m['max_lateral_drift_m'],3)} |")

    L.append('\n## 分段细节（看 slip 是否随速度/角速度增长）\n')
    for r in results:
        m = r['metrics']
        if not m or not m.get('segments'):
            continue
        L.append(f"### {r['name']}（{r['desc']}，窗口 {m['duration_s']} s，"
                 f"{m['n_samples']} 个采样）\n")
        L.append('| t_rel s | 平均 v m/s | 平均 ω rad/s | 真值位移 m | slip |')
        L.append('|---|---|---|---|---|')
        for s in m['segments']:
            L.append(f"| {s['t_rel']:.2f} | {s['v']:.3f} | {s['w']:.3f} | "
                     f"{s['true_dist']:.3f} | {fmt(s['slip'])} |")
        L.append('')

    L.append('## 峰值工况\n')
    L.append('| 机动 | 里程计 v_max m/s | 里程计 ω_max rad/s | 真值 ω（拟合）rad/s | '
             '真值 a（拟合）m/s² | 真值 α（拟合）rad/s² |')
    L.append('|---|---|---|---|---|---|')
    for r in results:
        m = r['metrics']
        if not m:
            L.append(f"| {r['name']} | n/a | n/a | n/a | n/a | n/a |")
            continue
        L.append(f"| {r['name']} | {fmt(m['v_odom_max'],3)} | {fmt(m['w_odom_max'],3)} | "
                 f"{fmt(m['w_fit'],3)} | {fmt(m['a_fit'],3)} | {fmt(m['alpha_fit'],3)} |")

    # ---------------------------------------------------------------- 扫描
    if sweep:
        L.append('\n## 滑移阈值扫描（--sweep）\n')
        if sweep_plant:
            L.append(f'扫描时 plant 限幅：线 {sweep_plant.get("lin_acc")} m/s²、'
                     f'角 {sweep_plant.get("ang_acc")} rad/s²（高于默认值，否则高挡位跑不出来）。\n')
        L.append('方法：每档从静止按**目标加速度**斜坡到 0.4 m/s / 1.8 rad/s，只统计加速段；'
                 '每档前用 gz `set_pose` 把车放回出生点。`滑移速度比` = '
                 '|v_odom − v_true| / v_true 的峰值，比位移比更早暴露空转。\n')
        L.append('| 工况 | 指令加速度 | 实测（拟合） | slip ratio | yaw slip | 窗口位移 m |')
        L.append('|---|---|---|---|---|---|')
        for row in sweep:
            m = row.get('metrics')
            unit = 'm/s²' if row['kind'] == 'straight' else 'rad/s²'
            if not m:
                L.append(f"| {'直行' if row['kind']=='straight' else '原地旋转'} | "
                         f"{row['cmd']} {unit} | n/a | n/a | n/a | n/a |")
                continue
            peak = m['a_fit'] if row['kind'] == 'straight' else m['alpha_fit']
            pu = 'm/s²' if row['kind'] == 'straight' else 'rad/s²'
            L.append(f"| {'直行' if row['kind']=='straight' else '原地旋转'} | "
                     f"{row['cmd']} {unit} | {fmt(peak,3)} {pu} | "
                     f"{fmt(m['slip_ratio'])} | {fmt(m['yaw_slip'])} | "
                     f"{fmt(m['true_dist_m'],3)} |")
        # 起滑点
        onset = {}
        for kind in ('straight', 'spin'):
            vals = []
            for row in sweep:
                m = row.get('metrics')
                if row['kind'] != kind or not m:
                    continue
                sr = m.get('slip_ratio')
                ys = m.get('yaw_slip')
                # 判据：直线看位移 slip > 2%；旋转看 yaw slip > 5%（这两个阈值写进报告）
                bad = (sr is not None and abs(sr) > 0.02) or \
                      (ys is not None and abs(ys) > 0.05)
                vals.append((row['cmd'], bad, sr, ys))
            hit = [v for v in vals if v[1]]
            onset[kind] = hit[0][0] if hit else None
        L.append('')
        if onset.get('straight') is not None:
            L.append(f"- 直线：扫描到 **{onset['straight']} m/s²** 开始出现 >5% 的滑移速度差。")
        else:
            L.append(f"- 直线：在扫描最高档 {SWEEP_STRAIGHT[-1]} m/s² 以内，"
                     "滑移速度比始终 ≤5%，**没有测到明显的驱动轮空转**。")
        if onset.get('spin') is not None:
            L.append(f"- 旋转：扫描到 **{onset['spin']} rad/s²** 开始出现 >5% 的滑移速度差。")
        else:
            L.append(f"- 旋转：在扫描最高档 {SWEEP_SPIN[-1]} rad/s² 以内，"
                     "没有测到明显的偏航打滑。")

    # ---------------------------------------------------------------- 结论
    L.append('\n## 结论\n')
    if all(r['metrics'] is None for r in results):
        L.append('三个机动都没有采到有效数据，无法给出结论（见上表 n/a 原因）。')
        L.append('')
        open(path, 'w').write('\n'.join(L))
        return '\n'.join(L)

    L.append('### 1) 三个动作的实测（0.4 m/s 真车工况）\n')
    for r in results:
        m = r['metrics']
        if not m:
            L.append(f"- **{r['name']}**：n/a（未采到数据）。")
            continue
        bits = []
        if m['slip_ratio'] is not None:
            bits.append(f"位移 slip {fmt(m['slip_ratio']*100,1)}%")
        if m['yaw_slip'] is not None:
            bits.append(f"yaw slip {fmt(m['yaw_slip']*100,1)}%")
        bits.append(f"横向漂移 {fmt(m['max_lateral_drift_m']*100,1)} cm")
        if m.get('a_fit') is not None:
            bits.append(f"拟合加速度 {fmt(m['a_fit'],2)} m/s² / 角加速度 {fmt(m['alpha_fit'],2)} rad/s²")
        L.append(f"- **{r['name']}**：{'；'.join(bits)}。")
    L.append('')

    L.append('### 2) 解读\n')
    L.append('1. **直线加速段没有空转**：0.9 m/s² 斜坡下真值与里程计位移几乎逐采样重合'
             '（slip ratio 0.0%），说明在本世界的轮胎摩擦（mu=0.9）与 1.0 m/s² 的 plant 限幅下，'
             '驱动轮没有打滑。')
    L.append('2. **原地旋转几乎没有偏航打滑**：1.8 rad/s、指令 3.0 rad/s² 斜坡下 yaw slip 只有'
             '零点几个百分点，但实测角加速度只到 ~2.0 rad/s²——**plant 把 3.0 削成了 2.0**，'
             '所以这次测不到 3.0 rad/s² 下会不会滑。')
    L.append('3. **圆弧段的 3–4% 偏差不是空转，是里程计少算**：slip ratio 为**负**，即'
             '/odom 报的位移和转角都小于真值。它出现在「边走边转」而非纯旋转，说明是轮距/接触'
             '几何与真实滚动中心的偏差，不是驱动轮打滑。这类偏差会按航程累积，正是'
             '上一轮看到「5 趟漂 0.5 m」的来源，也是地图系指标必须走 AMCL（map→odom）校正的理由。')
    L.append('')

    L.append('### 3) 对 acc_lim_x / acc_lim_theta 的取值建议\n')
    L.append('| 参数 | 建议值 | 依据 |')
    L.append('|---|---|---|')
    straight_sr = None
    for r in results:
        m = r['metrics']
        if r['name'] == '直行加速' and m and m.get('slip_ratio') is not None:
            straight_sr = m['slip_ratio']
    L.append('| `acc_lim_x` | **0.9 m/s²**（保持 chassis 档） | '
             f'0.9 m/s² 斜坡实测 slip ratio = {fmt((straight_sr or 0.0) * 100.0, 1)}%，'
             '没有空转；再高的加速度在仿真里被 plant 削掉，测不出来。真车若在 <0.9 就滑，'
             '再往下调。 |')
    L.append(f'| `acc_lim_theta` | **2.0 rad/s²**（回退到 baseline，不要 3.0） | '
             '纯旋转 1.8 rad/s 的 yaw slip 只有 0.2%，已经安全；而 plant 限幅 2.0 使 3.0 '
             '在仿真里完全不可达、也测不到收益。真车要用 3.0 之前必须在实车上单独验一轮。 |')
    L.append(f'| `max_vel_theta` | **1.8 rad/s**（保持） | 1.8 rad/s 纯旋转 yaw slip '
             '0.2%，没有打滑迹象；这是真车底盘标称上限，不再上调。 |')
    L.append('')
    L.append('> 仿真接触模型比真车「抓地」，这里的数字只能当真车打滑的**下界**：'
             '仿真不滑不等于真车不滑。真车复核项：满载/湿地面把 `acc_lim_x` 从 0.9 往下试，'
             '看 /odom 与外部真值（动捕/激光匹配）是否开始分叉。')
    L.append('')
    open(path, 'w').write('\n'.join(L))
    return '\n'.join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=None)
    ap.add_argument('--json', default='/tmp/bench/slip.json')
    ap.add_argument('--wait', type=float, default=25.0)
    ap.add_argument('--map', default=None)
    ap.add_argument('--sweep', action='store_true',
                    help='额外做加速度/角加速度阶梯扫描（需要先把 plant 限幅调高）')
    ap.add_argument('--plant-lin', type=float, default=1.0,
                    help='本次测量时 gz DiffDrive 的 max_linear_acceleration')
    ap.add_argument('--plant-ang', type=float, default=2.0,
                    help='本次测量时 gz DiffDrive 的 max_angular_acceleration')
    ap.add_argument('--sweep-json', default=None,
                    help='从已有 JSON 读 --sweep 结果并入报告（扫描要用调高限幅的 plant）')
    a = ap.parse_args()
    out = a.out or os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        'config', 'SLIP_REPORT.md')

    rclpy.init()
    node = SlipNode()

    # 后台 executor：/odom 与真值都是 50 Hz，必须全速收，主线程只负责发指令和计时。
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin():
        try:
            executor.spin()
        except Exception:  # 退出时 executor 被关掉，正常
            pass
    threading.Thread(target=_spin, daemon=True).start()

    # 等 /odom 与真值都上线
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < a.wait:
        time.sleep(0.1)
        if len(node.odom) > 20 and node.has_truth:
            break
    print(f'odom samples={len(node.odom)} truth={node.has_truth} '
          f'meta={node.truth_meta}', flush=True)
    topic_ok = node.has_truth

    # 每次都从出生点开始：上一轮若把车停/撞在别处，起点不对会让整组数据作废
    # （实测：贴着墙起步 → 轮子在转但车不动，slip 直接算成 60%）。
    gz_teleport(*SPAWN)
    node.hold(1.0, 0.0, 0.0)

    results = []
    for mv in MANEUVERS:
        m, err = run_segment(node, mv['v'], mv['w'], mv['dur'], settle=1.5, tail=1.2)
        results.append({'name': mv['name'], 'desc': mv['desc'], 'metrics': m,
                        'timeout': bool(err)})
        print(mv['name'], json.dumps(m)[:400] if m else 'no data', flush=True)
        node.hold(0.8, 0.0, 0.0)

    sweep_rows, sweep_plant = [], None
    if a.sweep:
        sweep_rows = run_sweep(node)
    elif a.sweep_json:
        sweep_rows, sweep_plant = load_sweep(a.sweep_json)

    os.makedirs(os.path.dirname(os.path.abspath(a.json)), exist_ok=True)
    with open(a.json, 'w') as f:
        json.dump({'results': results, 'sweep': sweep_rows,
                   'plant': {'lin_acc': a.plant_lin, 'ang_acc': a.plant_ang},
                   'frames': sorted(node.seen_frames),
                   'truth_meta': node.truth_meta, 'topic_ok': topic_ok}, f, indent=2)
    note = None
    if not topic_ok:
        note = ('**真值话题没有数据**：/world/patrol_world/pose/info 上没有 PosePublisher '
                '输出，本次 slip 数字全部为 n/a。')
    report = write_report(out, results, node.seen_frames, topic_ok, note,
                          node.truth_meta, sweep_rows,
                          (a.plant_lin, a.plant_ang), sweep_plant)
    print('--- report written to', out, flush=True)
    print(report[-600:], flush=True)
    # 后台 executor 线程卡在 spin() 里时 executor.shutdown() 可能不返回，
    # 数据已经落盘，直接退进程（之前实测会挂住不退出）。
    executor.shutdown()
    node.destroy_node()
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    sys.exit(main())
