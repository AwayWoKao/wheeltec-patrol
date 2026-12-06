"""堵转检测（纯逻辑，可在无 ROS 环境单测）。

两条判据并用（任一成立即置位）：

1. **速度比**（快，0.3 s）：
   /cmd_vel 的线速度或角速度超过阈值，而 /odom_combined 的对应分量持续低于 25%。
   缺点：轮子打滑时实测速度不会掉到 0（实测手压只能压到 48%），容易漏判。

2. **位移**（稳，2 s）：
   有指令，但 2 秒内里程计位姿几乎没变（< 0.015 m 且 < 0.03 rad）。
   这正是"顶着墙/障碍物"的真实形态——轮子转不转都一样。

Collision Monitor 停车时 /cmd_vel 本身就是 0，两条判据都不会触发。
"""
import math


class StallDetector:
    def __init__(self, cmd_linear_min=0.05, cmd_angular_min=0.30,
                 ratio=0.25, act_linear_floor=0.02, act_angular_floor=0.10,
                 stall_seconds=0.30, hold_seconds=0.50,
                 disp_seconds=2.0, disp_min_m=0.015, disp_min_rad=0.03,
                 enabled=True):
        self.cmd_linear_min = float(cmd_linear_min)
        self.cmd_angular_min = float(cmd_angular_min)
        self.ratio = float(ratio)
        self.act_linear_floor = float(act_linear_floor)
        self.act_angular_floor = float(act_angular_floor)
        self.stall_seconds = float(stall_seconds)
        self.hold_seconds = float(hold_seconds)
        self.disp_seconds = float(disp_seconds)
        self.disp_min_m = float(disp_min_m)
        self.disp_min_rad = float(disp_min_rad)
        self.enabled = bool(enabled)
        self._since = None
        self._hold_until = None
        self._latched = False
        self._hist = []
        self._cmd_active_since = None

    def _cmd_active(self, cmd_v, cmd_w):
        return abs(cmd_v) >= self.cmd_linear_min or abs(cmd_w) >= self.cmd_angular_min

    def _ratio_blocked(self, cmd_v, cmd_w, act_v, act_w):
        if abs(cmd_v) >= self.cmd_linear_min:
            limit = max(self.act_linear_floor, self.ratio * abs(cmd_v))
            if abs(act_v) < limit:
                return True
        if abs(cmd_w) >= self.cmd_angular_min:
            limit = max(self.act_angular_floor, self.ratio * abs(cmd_w))
            if abs(act_w) < limit:
                return True
        return False

    def record_pose(self, x, y, yaw, now):
        self._hist.append((now, x, y, yaw))
        cutoff = now - self.disp_seconds - 1.0
        self._hist = [p for p in self._hist if p[0] >= cutoff]

    def _displacement_stalled(self, now, cmd_v, cmd_w):
        if not self._cmd_active(cmd_v, cmd_w):
            return False
        window = [p for p in self._hist if p[0] >= now - self.disp_seconds]
        if len(window) < 2:
            return False
        if window[-1][0] - window[0][0] < self.disp_seconds * 0.9:
            return False
        _, x0, y0, yaw0 = window[0]
        _, x1, y1, yaw1 = window[-1]
        dist = math.hypot(x1 - x0, y1 - y0)
        dyaw = abs(math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0)))
        return dist < self.disp_min_m and dyaw < self.disp_min_rad

    def update(self, cmd_v, cmd_w, act_v, act_w, now):
        """返回当前是否处于堵转（含保持期）。"""
        if not self.enabled:
            return False
        if self._cmd_active(cmd_v, cmd_w):
            if self._cmd_active_since is None:
                self._cmd_active_since = now
        else:
            self._cmd_active_since = None
        disp = (self._displacement_stalled(now, cmd_v, cmd_w)
                and self._cmd_active_since is not None
                and now - self._cmd_active_since >= self.disp_seconds)
        hit = self._ratio_blocked(cmd_v, cmd_w, act_v, act_w) or disp
        if hit:
            if self._since is None:
                self._since = now
            if now - self._since >= self.stall_seconds:
                self._latched = True
                self._hold_until = now + self.hold_seconds
                return True
            return self._latched
        self._since = None
        if self._latched:
            if self._hold_until is not None and now < self._hold_until:
                return True
            self._latched = False
            self._hold_until = None
        return False