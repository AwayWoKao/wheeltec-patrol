"""Node-level unit tests for PatrolNode initial pose execution.

Tests _execute_initial_pose directly (not through the command queue,
since _tick must be running to drain the queue). The queue path is
tested by verifying set_initial_pose calls _submit_command and the
HTTP layer is tested separately.

Does NOT start navigation or send real goals.
"""

import math
from unittest.mock import MagicMock

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

from gdut_patrol.patrol_node import PatrolNode, _amcl_status


# ── Session-scoped rclpy init ──


@pytest.fixture(scope='session', autouse=True)
def rclpy_session():
    rclpy.init()
    yield
    rclpy.shutdown()


# ── Helper to construct a minimal PatrolNode stub ──


def _stub_node():
    import queue
    import threading
    from gdut_patrol.runtime import PatrolRuntime

    node = PatrolNode.__new__(PatrolNode)
    node._state_lock = threading.RLock()
    node._commands = queue.Queue(maxsize=64)
    node._runtime = PatrolRuntime()
    node._stopping = False
    node._robot_pose = None
    node._nav2_available = False
    node._snapshot_cache = {}
    node._goal_handle = None
    node._goal_handle_token = None
    node._last_amcl_monotonic = None
    node._last_motion_monotonic = None
    node._last_odom_position = None
    node._motion_threshold_m = 0.05
    node._initial_pose_pub = MagicMock()
    node._action_client = MagicMock()
    node._action_client.server_is_ready = MagicMock(return_value=False)
    node.get_clock = MagicMock()
    node.get_clock().now().nanoseconds = lambda: 1_000_000_000
    clock_msg = MagicMock()
    clock_msg.sec = 1
    clock_msg.nanosec = 0
    node.get_clock().now().to_msg = MagicMock(return_value=clock_msg)
    node.get_logger = MagicMock()
    node.get_logger().info = MagicMock()
    node._pose_subscription = MagicMock()
    node._timer = MagicMock()
    return node


# ── 1. set_initial_pose calls _submit_command ──


def test_set_initial_pose_queues_command():
    """Verify set_initial_pose enqueues a command (does not publish directly)."""
    node = _stub_node()
    assert node._commands.qsize() == 0
    # set_initial_pose calls _submit_command which blocks on completed event.
    # We can't drain the queue without _tick, so verify it's enqueued by
    # checking the internal call path.
    import queue
    original_put = node._commands.put

    def track_put(cmd, **kw):
        assert cmd.name == 'set_initial_pose'
        assert cmd.payload == {'x': 1.0, 'y': 2.0, 'yaw': 0.785}
        original_put(cmd, **kw)

    node._commands.put = track_put
    import threading
    t = threading.Thread(target=lambda: node.set_initial_pose({'x': 1.0, 'y': 2.0, 'yaw': 0.785}), daemon=True)
    t.start()
    import time
    time.sleep(0.1)
    assert node._commands.qsize() >= 1
    # Drain the command and set completed so thread can finish
    cmd = node._commands.get_nowait()
    cmd.result = {'x': 1.0, 'y': 2.0, 'yaw': 0.785}
    cmd.completed.set()
    t.join(timeout=2)


# ── 2. _execute_initial_pose publishes correct message ──


def test_execute_initial_pose_publishes_correct_message():
    """Verify _execute_initial_pose: frame_id=map, **stamp=0（取最新 TF）**,
    x/y, quaternion, 36-entry covariance."""
    node = _stub_node()
    published = []
    node._initial_pose_pub.publish = lambda msg: published.append(msg)

    result = node._execute_initial_pose({'x': 3.5, 'y': -1.2, 'yaw': 2.0})

    # 2026-12-09：连发 2 次（AMCL 在 TF/scan 未就绪时会丢第一帧），并受命令超时约束
    assert len(published) == 2
    msg = published[0]
    assert isinstance(msg, PoseWithCovarianceStamped)
    assert msg.header.frame_id == 'map'
    # 2026-12-10：时间戳改成"当前时间 -0.25s"（stamp=0 时 AMCL 用自己的 now() 查 TF，
    # 会报"未来外推"并退回占位位姿）。这里只断言它不再是 0。
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) != (0, 0)
    assert abs(msg.pose.pose.position.x - 3.5) < 1e-6
    assert abs(msg.pose.pose.position.y - (-1.2)) < 1e-6
    expected_z = math.sin(2.0 / 2.0)
    expected_w = math.cos(2.0 / 2.0)
    assert abs(msg.pose.pose.orientation.z - expected_z) < 1e-6
    assert abs(msg.pose.pose.orientation.w - expected_w) < 1e-6
    assert len(msg.pose.covariance) == 36
    assert msg.pose.covariance[0] == 0.25
    assert msg.pose.covariance[7] == 0.25
    assert abs(msg.pose.covariance[35] - 0.06853891945200942) < 1e-10
    # result
    assert abs(result['x'] - 3.5) < 1e-6
    assert abs(result['y'] - (-1.2)) < 1e-6
    assert abs(result['yaw'] - 2.0) < 0.01


# ── 3-6. Validation rejects bad inputs ──


def test_execute_initial_pose_rejects_bool():
    node = _stub_node()
    with pytest.raises(ValueError, match='must be a number'):
        node._execute_initial_pose({'x': True, 'y': 2.0, 'yaw': 0.5})


def test_execute_initial_pose_rejects_string():
    node = _stub_node()
    with pytest.raises(ValueError, match='must be a number'):
        node._execute_initial_pose({'x': 'abc', 'y': 2.0, 'yaw': 0.5})


def test_execute_initial_pose_rejects_nan():
    node = _stub_node()
    with pytest.raises(ValueError, match='must be finite'):
        node._execute_initial_pose({'x': float('nan'), 'y': 2.0, 'yaw': 0.5})


def test_execute_initial_pose_rejects_infinity():
    node = _stub_node()
    with pytest.raises(ValueError, match='must be finite'):
        node._execute_initial_pose({'x': 1.0, 'y': 2.0, 'yaw': float('inf')})


# ── 7. Yaw normalization ──


def test_execute_initial_pose_normalizes_yaw():
    node = _stub_node()
    published = []
    node._initial_pose_pub.publish = lambda msg: published.append(msg)

    result = node._execute_initial_pose({'x': 0, 'y': 0, 'yaw': 3 * math.pi})
    assert abs(result['yaw'] - math.pi) < 0.01

    published.clear()
    result2 = node._execute_initial_pose({'x': 0, 'y': 0, 'yaw': -3 * math.pi})
    assert abs(abs(result2['yaw']) - math.pi) < 0.01


# ── 8. Payload must be dict ──


def test_execute_initial_pose_not_a_dict():
    node = _stub_node()
    with pytest.raises(ValueError, match='JSON object'):
        node._execute_initial_pose('not a dict')


# ── 9. AMCL status helper (time.monotonic) ──


def test_amcl_status_disconnected():
    s, a = _amcl_status(None)
    assert s == 'disconnected'
    assert a is None


def test_amcl_status_online():
    import time
    now = time.monotonic()
    s, a = _amcl_status(now)
    assert s == 'online'
    assert a is not None and a < 0.1


def test_amcl_status_stale():
    import time
    now = time.monotonic()
    s, a = _amcl_status(now - 3.5)
    assert s == 'stale'
    assert a is not None and a > 3.0


def test_amcl_stale_at_zero_tolerance():
    import time
    now = time.monotonic()
    s, a = _amcl_status(now, stale_seconds=0.0)
    assert s == 'stale'
    assert a is not None


def test_amcl_status_idle_when_static():
    """Motion-gated: static robot pose silence is 'idle', not 'stale'."""
    import time
    now = time.monotonic()
    s, a = _amcl_status(now - 30.0, moving=False)
    assert s == 'idle'
    assert a is not None and a > 3.0


def test_amcl_status_stale_when_moving():
    """Chassis moving: pose silence is a real stall."""
    import time
    now = time.monotonic()
    s, a = _amcl_status(now - 30.0, moving=True)
    assert s == 'stale'
    assert a is not None and a > 3.0


def test_amcl_status_legacy_without_motion_info():
    """moving=None keeps the legacy two-state behaviour."""
    import time
    now = time.monotonic()
    s, _ = _amcl_status(now - 30.0, moving=None)
    assert s == 'stale'
    s, _ = _amcl_status(now - 30.0)
    assert s == 'stale'


def test_amcl_status_online_overrides_motion():
    import time
    now = time.monotonic()
    for moving in (None, False, True):
        s, _ = _amcl_status(now - 1.0, moving=moving)
        assert s == 'online'


# ── 10. Covariance structure ──


from gdut_patrol.patrol_node import _INITIAL_POSE_COVARIANCE


def test_initial_pose_covariance():
    assert len(_INITIAL_POSE_COVARIANCE) == 36
    assert _INITIAL_POSE_COVARIANCE[0] == 0.25
    assert _INITIAL_POSE_COVARIANCE[7] == 0.25
    assert abs(_INITIAL_POSE_COVARIANCE[35] - 0.06853891945200942) < 1e-10
    for i in range(36):
        if i not in (0, 7, 35):
            assert _INITIAL_POSE_COVARIANCE[i] == 0.0


# ── 11. BLE 先到先得调度：忙时入队，空闲时直接开始 ──


def _ble_stub_node():
    from unittest.mock import MagicMock

    node = _stub_node()

    class FakeStore:
        def load_missions(self):
            return [{'points': [{
                'x': 1.0, 'y': 2.0, 'yaw': 0.0,
                'name': '停车点 1', 'label': '', 'wait_seconds': 0,
            }]}]

    node.map_store = FakeStore()
    node._active_map_id = 'map'
    node._ble_goto = None
    return node


def test_ble_goto_starts_when_idle():
    node = _ble_stub_node()
    node.start_mission = MagicMock(return_value={'mission': {}, 'queued': False})
    node._ble_goto_handler(1)
    node.start_mission.assert_called_once()
    assert node.start_mission.call_args.kwargs == {'patrol': False}
    infos = [c.args[0] for c in node.get_logger().info.call_args_list]
    assert any('开始前往停车点 1' in s for s in infos)


def test_ble_goto_queues_when_busy():
    node = _ble_stub_node()
    node.start_mission = MagicMock(return_value={'mission': {}, 'queued': True})
    node._ble_goto_handler(1)
    node.start_mission.assert_called_once()
    infos = [c.args[0] for c in node.get_logger().info.call_args_list]
    assert any('已加入队列' in s for s in infos)


def test_ble_goto_no_saved_missions_logs_error():
    node = _stub_node()

    class EmptyStore:
        def load_missions(self):
            return []

    node.map_store = EmptyStore()
    node._active_map_id = 'map'
    node._ble_goto = None
    node.start_mission = MagicMock()

    node._ble_goto_handler(1)
    node.start_mission.assert_not_called()
    node.get_logger().error.assert_called()


@pytest.mark.parametrize(('command', 'enabled', 'requires_qr'), [
    ('start', False, False),
    ('start', True, True),
    ('start_ble', True, False),
])
def test_shared_qr_setting_applies_to_admin_patrol_but_not_ble(command, enabled, requires_qr):
    node = _stub_node()
    node._relocalization_active = lambda: False
    node.map_store = {'map'}
    node._active_map_id = 'map'
    node._robot_radius_m = 0.22
    node._pickup_qr_settings = MagicMock()
    node._pickup_qr_settings.snapshot.return_value = {'enabled': enabled}
    mission = {'id': 'test-patrol', 'map_id': 'map',
               'points': [{'x': 1.0, 'y': 2.0, 'wait_seconds': 10}]}
    node._execute_command(command, mission)

    assert bool(node._runtime.mission.get('patrol_qr')) == requires_qr
    token, _ = node._runtime.begin_goal()
    node._runtime.goal_response(token, True)
    node._runtime.goal_result(token, True)
    if requires_qr:
        assert node._runtime.pickup_qr_target()[1] == '停车点 1'
    else:
        assert node._runtime.pickup_qr_target() is None
        assert node._runtime.status == 'waiting'


@pytest.mark.parametrize(('qr_enabled', 'body', 'next_id'), [
    (True, {}, 'return'),
    (True, {'clear_queue': True}, 'patrol'),
    (False, {}, 'patrol'),
])
def test_cancel_command_preserves_queue_for_qr_hold_only(qr_enabled, body, next_id):
    node = _stub_node()
    node._home_armed = True
    node._hard_stop_now = MagicMock()
    node._station_scheduler = MagicMock()
    node._pickup_qr_scanner = MagicMock()
    point = {'name': '停车点 1', 'wait_seconds': 10}
    node._runtime.start({'id': 'patrol', 'name': '巡逻', 'points': [point],
                         'repeat': 1, 'patrol_qr': qr_enabled})
    token, _ = node._runtime.begin_goal()
    node._runtime.goal_response(token, True)
    node._runtime.goal_result(token, True)
    node._runtime.start({'id': 'return', 'name': '回初始点', 'points': [point], 'repeat': 1})

    node._execute_command('cancel', body)
    node._pickup_qr_scanner.clear.assert_called_once()
    assert node._runtime.pickup_qr_target() is None
    assert node._runtime.mission['id'] == next_id
    assert node._home_armed == (next_id == 'return')
    assert node._runtime.ready_for_goal() == (next_id == 'return')


# ── 12. localization_source：TF 姿态换算与快照来源标记 ──


def _tf_stub_node(last_mono=None):
    """Stub with slam_toolbox-style TF buffer pieces mocked."""
    import threading, queue as _q
    from gdut_patrol.runtime import PatrolRuntime
    from unittest.mock import MagicMock

    node = PatrolNode.__new__(PatrolNode)
    node._state_lock = threading.RLock()
    node._commands = _q.Queue(maxsize=64)
    node._runtime = PatrolRuntime()
    node._stopping = False
    node._robot_pose = None
    node._nav2_available = False
    node._snapshot_cache = {}
    node._localization_source = 'slam_toolbox'
    node._last_pose_monotonic = last_mono
    node._tf_buffer = MagicMock()
    node.get_clock = MagicMock()
    node.get_clock().now().nanoseconds = 1_000_000_000
    node.get_logger = MagicMock()
    return node


def test_pose_from_tf_computes_yaw_and_position():
    node = _tf_stub_node()
    trans = MagicMock()
    trans.transform.translation.x = 1.5
    trans.transform.translation.y = -2.5
    yaw = 0.5
    trans.transform.rotation.z = math.sin(yaw / 2.0)
    trans.transform.rotation.w = math.cos(yaw / 2.0)
    trans.transform.rotation.x = 0.0
    trans.transform.rotation.y = 0.0
    node._tf_buffer.lookup_transform = MagicMock(return_value=trans)

    pose, error = node._pose_from_tf()
    assert error is None
    assert abs(pose['x'] - 1.5) < 1e-9
    assert abs(pose['y'] - (-2.5)) < 1e-9
    assert abs(pose['yaw'] - yaw) < 1e-9
    node._tf_buffer.lookup_transform.assert_called_once_with(
        'map', 'base_footprint', ANY_RCL_TIME())


def test_pose_from_tf_lookup_failure_returns_error():
    from tf2_ros import LookupException
    node = _tf_stub_node()

    def boom(*a, **kw):
        raise LookupException('no transform')
    node._tf_buffer.lookup_transform = boom

    pose, error = node._pose_from_tf()
    assert pose is None
    assert 'no transform' in error


def ANY_RCL_TIME():
    from rclpy.time import Time
    return Time()


def test_snapshot_slam_toolbox_marks_source():
    node = _tf_stub_node()
    trans = MagicMock()
    trans.transform.translation.x = 0.0
    trans.transform.translation.y = 0.0
    trans.transform.rotation.z = 0.0
    trans.transform.rotation.w = 1.0
    trans.transform.rotation.x = 0.0
    trans.transform.rotation.y = 0.0
    node._tf_buffer.lookup_transform = MagicMock(return_value=trans)
    node._refresh_snapshot()
    snap = node.snapshot()
    assert snap['amcl']['source'] == 'slam_toolbox'
    assert snap['amcl']['status'] == 'online'
    assert snap['robot_pose'] is not None


def test_snapshot_slam_toolbox_disconnected_without_tf():
    from tf2_ros import LookupException
    node = _tf_stub_node()

    def boom(*a, **kw):
        raise LookupException('map->base_footprint missing')
    node._tf_buffer.lookup_transform = boom
    node._refresh_snapshot()
    snap = node.snapshot()
    assert snap['amcl']['status'] == 'disconnected'
    assert snap['robot_pose'] is None
    assert 'missing' in snap['amcl']['error']


def test_snapshot_amcl_source_marks_amcl():
    node = _tf_stub_node()
    node._localization_source = 'amcl'
    node._last_pose_monotonic = None
    node._refresh_snapshot()
    snap = node.snapshot()
    assert snap['amcl']['source'] == 'amcl'
    assert snap['amcl']['status'] == 'disconnected'


def test_amcl_status_still_backward_compatible():
    import time
    now = time.monotonic()
    s, a = _amcl_status(now - 5.0)
    assert s == 'stale' and a > 3.0
    s2, a2 = _amcl_status(None)
    assert s2 == 'disconnected' and a2 is None


# ── 栈切换的任务保护（2026-09-29：建图栈此前完全没有保护）──


def _stack_node(running=False, active_jobs=None):
    """在 _stub_node 基础上补齐栈切换路径需要的属性。"""
    node = _stub_node()
    node._refresh_snapshot = MagicMock()
    node._stack_manager = MagicMock()
    node._stack_manager.start = MagicMock(return_value={'mode': 'ok'})
    node._stack_manager.stop = MagicMock(return_value={'mapping': True})
    node._station_scheduler = MagicMock()
    node._station_scheduler.admin_snapshot = MagicMock(
        return_value={'active_jobs': list(active_jobs or [])})
    if running:
        node._runtime._touch('navigating', '正在前往')
    return node


def test_stack_switch_allowed_when_idle():
    node = _stack_node()
    assert node.stack_start({'mode': 'mapping'}) == {'mode': 'ok'}
    assert node._stack_manager.start.call_args[0] == ('mapping', None)
    # 换栈后要投一条 sync_map，让 ROS 线程立刻按新 env 对齐活动地图
    queued = node._commands.get_nowait()
    assert queued.name == 'sync_map'


def test_mapping_stack_switch_refused_while_patrol_running():
    """回归：建图栈此前**没有**任务保护。

    建图与导航两个 systemd 单元是 Conflicts= 互斥的，任务运行中启动建图会把导航栈
    停掉、任务随之失败（车停在半路等一个永远不会到的目标结果）。
    """
    node = _stack_node(running=True)
    with pytest.raises(RuntimeError) as error:
        node.stack_start({'mode': 'mapping'})
    assert '任务' in str(error.value)
    node._stack_manager.start.assert_not_called()


def test_navigation_stack_switch_refused_while_patrol_running():
    node = _stack_node(running=True)
    with pytest.raises(RuntimeError):
        node.stack_start({'mode': 'navigation', 'map': 'my_map'})
    node._stack_manager.start.assert_not_called()


def test_stack_switch_refused_while_station_job_active():
    node = _stack_node(active_jobs=[{'id': 'job-7', 'phase': 'arrived'}])
    for mode in ('mapping', 'navigation'):
        with pytest.raises(RuntimeError) as error:
            node.stack_start({'mode': mode})
        assert 'job-7' in str(error.value)
    node._stack_manager.start.assert_not_called()


def test_stack_stop_still_allowed_while_running():
    """停止是操作员的紧急出口，任何时候都必须能用（故意不加任务保护）。"""
    node = _stack_node(running=True)
    node.stack_stop()
    node._stack_manager.stop.assert_called_once()


