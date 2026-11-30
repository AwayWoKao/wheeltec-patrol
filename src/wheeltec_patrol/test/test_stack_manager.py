"""Unit tests for StackManager motion-aware watchdog behaviour.

AMCL is motion-gated (update_min_d/update_min_a): a static robot publishes
no /amcl_pose at all.  These tests pin the contract that pose silence is
only treated as a localization failure when the chassis moved recently or
when odometry motion-sensing itself is missing/stale.

Does NOT start systemd units, ROS, navigation, or any real stack: every
systemctl interaction is monkeypatched.
"""

import time
from unittest.mock import MagicMock

import pytest

from wheeltec_patrol import stack_manager
from wheeltec_patrol.stack_manager import StackManager


@pytest.fixture()
def manager():
    return StackManager(MagicMock())


@pytest.fixture()
def navigation_active(manager):
    """Put the manager into 'navigation running, past all grace windows'."""
    manager._active_unit = stack_manager.UNIT_NAVIGATION
    manager._unit_started_at = time.monotonic() - 600.0
    manager._last_scan_monotonic = time.monotonic()  # scan healthy
    return manager


def _patch_system(monkeypatch, calls):
    monkeypatch.setattr(stack_manager, '_unit_state', lambda unit: 'active')
    def _fake_systemctl(*args):
        calls.append(args)
        return True, 'ok'
    monkeypatch.setattr(stack_manager, '_systemctl', _fake_systemctl)


# ── touch_odom / motion_state ───────────────────────────────────────────


def test_motion_state_none_without_odometry(manager):
    assert manager.motion_state() is None


def test_motion_state_static_without_motion(manager):
    manager.touch_odom(False)
    assert manager.motion_state() == 'static'


def test_motion_state_static_with_static_odom(manager):
    """Static odom heartbeat with no motion event at all (boot-time static)."""
    manager.touch_odom(False)
    assert manager.motion_state() == 'static'


def test_motion_state_moving_then_decays(manager, monkeypatch):
    manager.touch_odom(True)
    assert manager.motion_state() == 'moving'
    # Simulate time passing beyond the motion memory window.
    manager._last_motion_monotonic -= StackManager.MOTION_MEMORY_SECONDS + 1
    assert manager.motion_state() == 'static'
    # Odometry itself dying degrades to unknown.
    manager._last_odom_monotonic -= StackManager.ODOM_ALIVE_SECONDS + 1
    assert manager.motion_state() is None


def test_touch_odom_false_never_extends_motion(manager):
    manager.touch_odom(True)
    manager._last_motion_monotonic -= StackManager.MOTION_MEMORY_SECONDS + 1
    manager.touch_odom(False)  # static heartbeat must not revive 'moving'
    assert manager.motion_state() == 'static'


# ── _pose_silence_is_normal ─────────────────────────────────────────────


def test_silence_strict_without_odometry(manager):
    """No odometry ever: fall back to strict (silence is a failure)."""
    assert manager._pose_silence_is_normal() is False


def test_silence_normal_when_odometry_alive_and_static(manager):
    manager.touch_odom(False)
    assert manager._pose_silence_is_normal() is True


def test_silence_failure_when_odometry_alive_and_moving(manager):
    manager.touch_odom(True)
    assert manager._pose_silence_is_normal() is False


def test_silence_normal_again_after_motion_memory_expires(manager):
    manager.touch_odom(True)
    manager._last_motion_monotonic -= StackManager.MOTION_MEMORY_SECONDS + 1
    assert manager._pose_silence_is_normal() is True


def test_silence_strict_when_odometry_stale(manager):
    manager.touch_odom(False)
    manager._last_odom_monotonic -= StackManager.ODOM_ALIVE_SECONDS + 1
    assert manager._pose_silence_is_normal() is False


# ── watchdog integration ────────────────────────────────────────────────


def _stalled_pose(manager):
    manager._last_pose_monotonic = time.monotonic() - 100.0


def test_watchdog_spares_static_robot(navigation_active, monkeypatch):
    """Static chassis: motion-gated pose silence must NOT trigger restart."""
    calls = []
    _patch_system(monkeypatch, calls)
    _stalled_pose(navigation_active)
    navigation_active.touch_odom(False)
    navigation_active.watchdog()
    assert not any('restart' in call for call in calls)
    assert navigation_active._restart_count == 0


def test_watchdog_restarts_moving_robot_with_stalled_pose(
        navigation_active, monkeypatch):
    """Chassis moved recently + no pose: real localization failure."""
    calls = []
    _patch_system(monkeypatch, calls)
    _stalled_pose(navigation_active)
    navigation_active.touch_odom(True)
    navigation_active.watchdog()
    assert any('restart' in call for call in calls)
    assert navigation_active._restart_count == 1


def test_watchdog_restarts_without_odometry(navigation_active, monkeypatch):
    """Odometry missing: strict fallback keeps the old fail-fast behaviour."""
    calls = []
    _patch_system(monkeypatch, calls)
    _stalled_pose(navigation_active)
    navigation_active.watchdog()
    assert any('restart' in call for call in calls)


def test_watchdog_healthy_robot_never_restarts(navigation_active, monkeypatch):
    calls = []
    _patch_system(monkeypatch, calls)
    navigation_active._last_pose_monotonic = time.monotonic()  # fresh pose
    navigation_active.touch_odom(False)
    navigation_active.watchdog()
    assert not any('restart' in call for call in calls)


def test_watchdog_scan_stall_always_restarts(navigation_active, monkeypatch):
    """Scan heartbeat failure is a sensor failure regardless of motion."""
    calls = []
    _patch_system(monkeypatch, calls)
    navigation_active._last_scan_monotonic = (
        time.monotonic() - StackManager.SCAN_STALL_SECONDS - 5)
    navigation_active.touch_odom(False)  # static, pose silence "normal"
    navigation_active.watchdog()
    assert any('restart' in call for call in calls)


def test_status_reports_motion(navigation_active):
    navigation_active.touch_odom(True)
    status = navigation_active.status()
    assert status['motion'] == 'moving'
    navigation_active._last_motion_monotonic -= (
        StackManager.MOTION_MEMORY_SECONDS + 1)
    assert navigation_active.status()['motion'] == 'static'
