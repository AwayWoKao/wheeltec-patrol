"""Stack lifecycle manager: start/stop/health for mapping & navigation.

Runs inside patrol_node (same user, so systemctl --user works without sudo).
Units are mutually exclusive via Conflicts=, so starting one stops the other.
"""
import os
import subprocess
import threading
import time

STACK_ENV_FILE = '/home/gdut/.config/gdut_stack.env'
# 2026-12-06: 单元名可配置——页面"启动导航栈"点的是哪个单元由环境变量决定，
# 不带变量时仍是生产栈（gdut-navigation）。切 s300：
#   Environment="GDUT_NAV_UNIT=gdut-s300-nav.service"（放在 gdut-patrol.service.d/）
UNIT_MAPPING = os.environ.get('GDUT_MAPPING_UNIT', 'gdut-mapping.service')
UNIT_NAVIGATION = os.environ.get('GDUT_NAV_UNIT', 'gdut-navigation.service')
MAPS_DIR = '/home/gdut/ros2_ws/maps'


def _systemctl(*args):
    """Run systemctl --user; returns (ok, stdout)."""
    try:
        proc = subprocess.run(
            ['systemctl', '--user', *args],
            capture_output=True, text=True, timeout=15,
        )
        return proc.returncode == 0, (proc.stdout + proc.stderr).strip()
    except (OSError, subprocess.TimeoutExpired) as error:
        return False, str(error)


def _unit_state(unit):
    ok, out = _systemctl('is-active', unit)
    return out.splitlines()[0].strip() if out else 'unknown'


class StackManager:
    """Mode orchestration + health watchdog for the two stack units.

    Health model (per mode):
      mapping    : /scan heartbeat must flow; slam /map must refresh
      navigation : /scan heartbeat must flow; AMCL pose must refresh
    A stalled heartbeat for longer than the grace+stall window triggers one
    systemctl restart of the active unit (rate limited to once per cooldown).
    """

    SCAN_STALL_SECONDS = 12.0
    MAP_STALL_SECONDS = 25.0
    POSE_STALL_SECONDS = 45.0
    GRACE_AFTER_START = 30.0
    # Nav2+AMCL bring-up on this Pi can take 60-90s (map load, lifecycle
    # activation, first laser cycle).  The watchdog must not kill the stack
    # while localization is still initialising: pose appearing late is normal.
    NAV_AMCL_STARTUP_SECONDS = 120.0
    RESTART_COOLDOWN = 90.0
    # AMCL is motion-gated (update_min_d/update_min_a): a static robot gets
    # no /amcl_pose at all, which is design behaviour, not a failure.  The
    # node senses motion from EKF odometry and reports it via touch_odom();
    # pose silence counts as a failure only while the chassis moved within
    # this memory window.  If odometry itself is absent or stale the
    # watchdog falls back to the strict (always-strict) pre-motion behaviour.
    MOTION_MEMORY_SECONDS = 10.0
    ODOM_ALIVE_SECONDS = 3.0

    def __init__(self, logger, on_mode_change=None):
        self._logger = logger
        self._on_mode_change = on_mode_change
        self._lock = threading.RLock()
        self._last_scan_monotonic = None
        self._last_map_monotonic = None
        self._last_pose_monotonic = None
        self._last_motion_monotonic = None
        self._last_odom_monotonic = None
        self._unit_started_at = None   # monotonic ts when active unit came up
        self._last_restart_at = None
        self._active_unit = None       # UNIT_MAPPING / UNIT_NAVIGATION / None
        self._restart_count = 0
        self._last_message = ''
        self._touch()

    # ---- heartbeat inputs (called from ROS callbacks) -----------------
    def touch_scan(self):
        with self._lock:
            self._last_scan_monotonic = time.monotonic()

    def touch_map(self):
        with self._lock:
            self._last_map_monotonic = time.monotonic()

    def touch_pose(self):
        with self._lock:
            self._last_pose_monotonic = time.monotonic()

    def touch_odom(self, moving):
        """EKF odometry heartbeat with a motion flag (called at odom rate).

        Every message refreshes the odometry-alive stamp; a real movement
        also refreshes the motion memory.  A missing/stale odom feed makes
        the watchdog fall back to strict pose checking.
        """
        now = time.monotonic()
        with self._lock:
            self._last_odom_monotonic = now
            if moving:
                self._last_motion_monotonic = now

    def _pose_silence_is_normal(self):
        """True when AMCL pose silence matches the motion-gated design.

        AMCL publishes pose only after enough motion (update_min_d/a), so:
        - odometry alive + chassis static      -> silence is by design
        - odometry alive + moved recently      -> silence is a failure
        - odometry missing/stale/never seen    -> strict fallback (failure)
        """
        with self._lock:
            if self._last_odom_monotonic is None:
                return False
            if time.monotonic() - self._last_odom_monotonic > self.ODOM_ALIVE_SECONDS:
                return False
            if self._last_motion_monotonic is None:
                return True
            return (time.monotonic() - self._last_motion_monotonic
                    > self.MOTION_MEMORY_SECONDS)

    # ---- public API ----------------------------------------------------
    def start(self, mode, map_id=None):
        mode = str(mode).lower()
        if mode == 'mapping':
            unit = UNIT_MAPPING
        elif mode == 'navigation':
            unit = UNIT_NAVIGATION
        else:
            raise ValueError("mode must be 'mapping' or 'navigation'")
        previous_map = self._read_env()
        if unit == UNIT_NAVIGATION:
            map_id = self._write_env(map_id)
        # 关键：systemctl start 对**已在运行**的单元是空操作（不会用新地图重启）。
        # 若此时只改了 env，栈仍加载旧地图，而 patrol 节点会跟随 env 切到新地图 ——
        # 两边不一致之后，工位叫车会用新地图的坐标、由旧地图的栈去执行（危险）。
        # 所以：单元已在跑且地图变了 -> restart；地图没变 -> 保持不动（避免无谓重启，
        # AMCL 每次重启都要重新收敛）。
        state = _unit_state(unit)
        if state == 'active':
            if unit == UNIT_NAVIGATION and map_id != previous_map:
                ok, out = _systemctl('restart', unit)
                action = 'restart'
            else:
                ok, out = True, 'already active'
                action = 'noop'
        else:
            ok, out = _systemctl('start', unit)
            action = 'start'
        if not ok:
            raise RuntimeError(f'{action} {unit} failed: {out}')
        with self._lock:
            self._active_unit = unit
            self._unit_started_at = time.monotonic()
            self._last_scan_monotonic = None
            self._last_map_monotonic = None
            self._last_pose_monotonic = None
            self._last_motion_monotonic = None
            self._last_odom_monotonic = None
            self._last_message = f'{mode} stack {action}'
            self._touch()
        self._logger.info(f'stack {action}: {unit} map={map_id} ({out or "ok"})')
        return {'mode': mode, 'unit': unit, 'map': map_id, 'action': action}

    def stop(self):
        ok1, out1 = _systemctl('stop', UNIT_MAPPING)
        ok2, out2 = _systemctl('stop', UNIT_NAVIGATION)
        with self._lock:
            self._active_unit = None
            self._unit_started_at = None
            self._last_message = 'stack stopped'
            self._touch()
        self._logger.info('stack stop requested')
        return {'mapping': ok1, 'navigation': ok2}

    def status(self):
        with self._lock:
            mapping_state = _unit_state(UNIT_MAPPING)
            navigation_state = _unit_state(UNIT_NAVIGATION)
            active = 'mapping' if mapping_state == 'active' else (
                'navigation' if navigation_state == 'active' else 'idle')
            scan_age = (time.monotonic() - self._last_scan_monotonic
                        if self._last_scan_monotonic is not None else None)
            pose_age = (time.monotonic() - self._last_pose_monotonic
                        if self._last_pose_monotonic is not None else None)
            map_age = (time.monotonic() - self._last_map_monotonic
                       if self._last_map_monotonic is not None else None)
            return {
                'mode': active,
                'mapping_state': mapping_state,
                'navigation_state': navigation_state,
                'scan_age': round(scan_age, 1) if scan_age is not None else None,
                'pose_age': round(pose_age, 1) if pose_age is not None else None,
                'map_age': round(map_age, 1) if map_age is not None else None,
                'restart_count': self._restart_count,
                'message': self._last_message,
                'active_map': self._read_env(),
                # 'static' while pose is motion-gated silent, 'moving' when
                # the chassis moved recently, None before first odometry.
                'motion': self.motion_state(),
            }

    # ---- watchdog (called periodically from patrol node tick) ----------
    def _adopt_external_unit(self):
        """把**外部启动**的栈纳入看护（手工 ros2 launch / boot 服务启动的）。

        原先 _active_unit 只在 start() 里赋值，于是手工起的栈完全不受看护：
        watchdog() 直接 return，假活（进程在、心跳停）也不会被重启。
        """
        for unit in (UNIT_NAVIGATION, UNIT_MAPPING):
            if _unit_state(unit) == 'active':
                self._active_unit = unit
                self._unit_started_at = time.monotonic()
                self._last_message = f'adopted externally started {unit}'
                self._logger.info(
                    f'watchdog: adopted externally started {unit}')
                return unit
        return None

    def watchdog(self):
        """Auto-restart on fake-alive: process up but heartbeats stalled."""
        with self._lock:
            if self._active_unit is None or self._unit_started_at is None:
                if self._adopt_external_unit() is None:
                    return
            state = _unit_state(self._active_unit)
            if state != 'active':
                return  # systemd will handle crash-restart itself
            age_since_start = time.monotonic() - self._unit_started_at
            if age_since_start < self.GRACE_AFTER_START:
                return
            # Navigation bring-up: AMCL may take well over a minute before the
            # first /amcl_pose appears.  If a pose has NEVER been seen yet,
            # wait out the full startup window instead of restart-looping.
            if (self._active_unit == UNIT_NAVIGATION
                    and self._last_pose_monotonic is None
                    and age_since_start < self.NAV_AMCL_STARTUP_SECONDS):
                return
            stalled = False
            reason = ''
            if (self._last_scan_monotonic is None
                    or time.monotonic() - self._last_scan_monotonic
                    > self.SCAN_STALL_SECONDS):
                stalled, reason = True, 'scan heartbeat stalled'
            elif (self._active_unit == UNIT_MAPPING
                    and (self._last_map_monotonic is None
                         or time.monotonic() - self._last_map_monotonic
                         > self.MAP_STALL_SECONDS)):
                stalled, reason = True, 'slam /map update stalled'
            elif (self._active_unit == UNIT_NAVIGATION
                    and (self._last_pose_monotonic is None
                         or time.monotonic() - self._last_pose_monotonic
                         > self.POSE_STALL_SECONDS)
                    and not self._pose_silence_is_normal()):
                # AMCL is motion-gated: while the chassis is static a pose
                # gap is design behaviour.  Only pose silence while moving
                # (or with no motion sensing at all) is a real failure.
                stalled, reason = True, 'localization pose stalled (moving)'
            if not stalled:
                self._last_message = f'{self._active_unit} healthy'
                self._touch()
                return
            if (self._last_restart_at is not None
                    and time.monotonic() - self._last_restart_at
                    < self.RESTART_COOLDOWN):
                return  # rate limit
            self._logger.warning(f'watchdog: {reason} -> restart '
                                 f'{self._active_unit}')
            _systemctl('restart', self._active_unit)
            self._restart_count += 1
            self._last_restart_at = time.monotonic()
            self._unit_started_at = time.monotonic()
            self._last_scan_monotonic = None
            self._last_map_monotonic = None
            self._last_pose_monotonic = None
            self._last_motion_monotonic = None
            self._last_odom_monotonic = None
            self._last_message = f'restarted: {reason}'
            self._touch()

    # ---- helpers ---------------------------------------------------------
    def motion_state(self):
        """'moving' | 'static' | None (no live odometry) for the web UI."""
        with self._lock:
            if (self._last_odom_monotonic is None
                    or time.monotonic() - self._last_odom_monotonic
                    > self.ODOM_ALIVE_SECONDS):
                return None
            if self._last_motion_monotonic is None:
                return 'static'
            return ('moving'
                    if time.monotonic() - self._last_motion_monotonic
                    <= self.MOTION_MEMORY_SECONDS else 'static')

    def _write_env(self, map_id):
        map_id = str(map_id or self._read_env() or 'my_map').strip()
        if '/' in map_id or '..' in map_id:
            raise ValueError('invalid map id')
        yaml_path = os.path.join(MAPS_DIR, map_id + '.yaml')
        if not os.path.isfile(yaml_path):
            raise ValueError(f'map {map_id!r} not found in {MAPS_DIR}')
        # 只改 ACTIVE_MAP，其它键（BOOT_MODE 等）必须原样保留。
        # 2026-12-08 事故：旧实现整文件重写，把 BOOT_MODE=navigation 抹掉，
        # 结果重启后 gdut-stack-boot 什么都不拉，车看起来"自己关机后又没起栈"。
        kept = []
        try:
            with open(STACK_ENV_FILE, 'r', encoding='utf-8') as handle:
                kept = [ln.rstrip('\n') for ln in handle
                        if ln.strip() and not ln.startswith('ACTIVE_MAP=')]
        except OSError:
            kept = []
        lines = ['ACTIVE_MAP=' + map_id] + kept
        with open(STACK_ENV_FILE + '.tmp', 'w', encoding='utf-8') as handle:
            handle.write('\n'.join(lines) + '\n')
        os.replace(STACK_ENV_FILE + '.tmp', STACK_ENV_FILE)
        return map_id

    def _read_env(self):
        try:
            with open(STACK_ENV_FILE, 'r', encoding='utf-8') as handle:
                for line in handle:
                    if line.startswith('ACTIVE_MAP='):
                        return line.split('=', 1)[1].strip()
        except OSError:
            pass
        return None

    def _touch(self):
        self._last_message = self._last_message or ''
