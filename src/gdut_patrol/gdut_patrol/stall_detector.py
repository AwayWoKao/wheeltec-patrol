"""堵转检测（纯逻辑，可在无 ROS 环境单测）。

真车底盘只发布"充电电流"，没有电机电流，所以用「指令 vs 实测」判定：
- /cmd_vel 的线速度或角速度超过阈值；
- 同时 /odom_combined 的对应分量持续低于 25%；
- 持续 stall_seconds 秒 -> 置位；
- 条件消失后保持 hold_seconds 再清零（对应文档里 "保持 >100 ms" 的契约）。

Collision Monitor 停车时 /cmd_vel 本身就是 0，天然不会误触发。
"""


class StallDetector:
    def __init__(self, cmd_linear_min=0.05, cmd_angular_min=0.30,
                 ratio=0.25, act_linear_floor=0.02, act_angular_floor=0.10,
                 stall_seconds=0.30, hold_seconds=0.50, enabled=True):
        self.cmd_linear_min = float(cmd_linear_min)
        self.cmd_angular_min = float(cmd_angular_min)
        self.ratio = float(ratio)
        self.act_linear_floor = float(act_linear_floor)
        self.act_angular_floor = float(act_angular_floor)
        self.stall_seconds = float(stall_seconds)
        self.hold_seconds = float(hold_seconds)
        self.enabled = bool(enabled)
        self._since = None
        self._hold_until = None
        self._latched = False

    def _blocked(self, cmd_v, cmd_w, act_v, act_w):
        if abs(cmd_v) >= self.cmd_linear_min:
            limit = max(self.act_linear_floor, self.ratio * abs(cmd_v))
            if abs(act_v) < limit:
                return True
        if abs(cmd_w) >= self.cmd_angular_min:
            limit = max(self.act_angular_floor, self.ratio * abs(cmd_w))
            if abs(act_w) < limit:
                return True
        return False

    def update(self, cmd_v, cmd_w, act_v, act_w, now):
        """返回当前是否处于堵转（含保持期）。"""
        if not self.enabled:
            return False
        if self._blocked(cmd_v, cmd_w, act_v, act_w):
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
