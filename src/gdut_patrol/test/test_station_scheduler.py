"""工位叫车调度测试：与真实 PatrolRuntime 串起来跑完整链路（不依赖 ROS）。"""
import tempfile
from pathlib import Path

import pytest

from gdut_patrol.runtime import PatrolRuntime
from gdut_patrol.station_scheduler import StationScheduler
from gdut_patrol.stations import StationError, StationStore


POINT_A = {
    'id': 'p1', 'name': '停车点 1', 'label': '一号位',
    'x': -4.213, 'y': -0.03, 'yaw': 0.0, 'wait_seconds': 1.0,
}
POINT_B = {
    'id': 'p2', 'name': '停车点 2', 'label': '',
    'x': -8.383, 'y': 2.02, 'yaw': 3.14, 'wait_seconds': 1.0,
}


def _points():
    return {'p1': dict(POINT_A), 'p2': dict(POINT_B)}


def _station(station_id, name, **overrides):
    payload = {
        'id': station_id,
        'name': name,
        'username': name,
        'mode': 'manual',
        'threshold': 0,
        'cooldown_seconds': 0,
        'point_ids': ['p1'],
        'items': [{'id': 'item-1', 'name': '料箱', 'count': 0, 'threshold': 2}],
    }
    payload.update(overrides)
    return payload


class Clock(object):
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


class Harness(object):
    """把调度器、运行时和一次完整导航串起来的最小环境。"""

    def __init__(self, stations, points=None, clock=None, hold_timeout=None):
        self.directory = tempfile.TemporaryDirectory()
        self.store = StationStore(Path(self.directory.name) / 'stations.json')
        self.store.replace_all(stations, set((points or _points()).keys()))
        self.runtime = PatrolRuntime()
        self.points = points or _points()
        self.clock = clock or Clock()
        extra = {} if hold_timeout is None else {'hold_timeout': hold_timeout}
        self.scheduler = StationScheduler(
            self.store, 'my_map', lambda: dict(self.points),
            clock=self.clock, **extra)

    def submit(self, mission, await_ack=True):
        return self.runtime.start(mission, await_ack=await_ack)

    def tick(self):
        self.scheduler.tick(self.runtime, self.submit)

    # --- 模拟 Nav2 ---

    def drive_to_arrival(self):
        """把运行时推进到“已到站（holding）”。"""
        token, _point = self.runtime.begin_goal()
        self.runtime.goal_response(token, True)
        self.runtime.goal_result(token, True)

    def close(self):
        self.directory.cleanup()


# ── 自动模式 ──

def test_auto_mode_fires_only_when_threshold_reached():
    harness = Harness([_station('s1', '工位1', mode='auto')])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 1)
        harness.tick()
        assert harness.runtime.status == 'idle'
        harness.scheduler.adjust_count('s1', 'item-1', 1)
        harness.tick()
        assert harness.runtime.status == 'running'
        jobs = harness.scheduler.admin_snapshot()['jobs']
        assert len(jobs) == 1
        assert jobs[0]['point_id'] == 'p1'
        assert jobs[0]['sources'] == {'s1': 'auto'}
    finally:
        harness.close()


def test_counts_keep_climbing_without_duplicate_jobs():
    harness = Harness([_station('s1', '工位1', mode='auto')])
    try:
        for _ in range(4):
            harness.scheduler.adjust_count('s1', 'item-1', 1)
            harness.tick()
        active = harness.scheduler.admin_snapshot()['active_jobs']
        assert len(active) == 1
    finally:
        harness.close()


# ── 手动模式 ──

def test_manual_mode_waits_for_explicit_request():
    harness = Harness([_station('s1', '工位1', mode='manual')])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        assert harness.runtime.status == 'idle'
        state = harness.scheduler.station_state('s1')
        assert state['phase'] == 'ready'
        assert [point['id'] for point in state['ready_points']] == ['p1']
        harness.scheduler.request_navigation('s1')
        harness.tick()
        assert harness.runtime.status == 'running'
        assert harness.scheduler.station_state('s1')['phase'] == 'heading'
    finally:
        harness.close()


def test_manual_mode_can_call_car_without_threshold():
    harness = Harness([_station('s1', '工位1', mode='manual')])
    try:
        harness.scheduler.request_navigation('s1')
        harness.tick()
        assert harness.runtime.status == 'running'
    finally:
        harness.close()


# ── 到站确认（核心流程）──

def test_arrival_waits_for_acknowledge_then_resets_counts():
    harness = Harness([_station('s1', '工位1', mode='auto')])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        harness.drive_to_arrival()
        assert harness.runtime.status == 'holding'

        harness.tick()
        state = harness.scheduler.station_state('s1')
        assert state['phase'] == 'arrived'
        assert state['can_ack'] is True
        # 等待确认期间不会自己走，也不会清零
        assert harness.runtime.status == 'holding'
        assert harness.store.get('s1')['items'][0]['count'] == 2

        harness.scheduler.acknowledge('s1')
        harness.tick()
        assert harness.scheduler.station_state('s1')['phase'] == 'idle'
        assert harness.runtime.status == 'completed'
        assert harness.store.get('s1')['items'][0]['count'] == 0
    finally:
        harness.close()


def test_required_pickup_qr_holds_after_ack_timeout_and_stale_match():
    harness = Harness([_station('s1', '工位1')], hold_timeout=1)
    try:
        def submit(mission, await_ack):
            mission['pickup_qr_expected'] = '一号位'
            return harness.submit(mission, await_ack)

        job, = harness.scheduler.request_navigation('s1')
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.scheduler.tick(harness.runtime, submit)
        harness.drive_to_arrival()
        target = harness.runtime.pickup_qr_target()
        harness.tick()
        assert harness.scheduler.station_state('s1')['can_ack'] is False
        assert harness.scheduler.station_state('s1')['hold_remaining_seconds'] is None
        harness.scheduler.acknowledge('s1', job['id'])
        harness.clock.now += 2
        for stale in (None, ('old-mission', '一号位'), (target[0], '错误物资')):
            harness.scheduler.tick(harness.runtime, submit, stale)
            assert harness.runtime.status == 'holding'
            assert harness.store.get('s1')['items'][0]['count'] == 2
        with pytest.raises(RuntimeError):
            harness.runtime.complete_hold()
        with pytest.raises(RuntimeError):
            harness.runtime.skip()
        with pytest.raises(RuntimeError):
            harness.runtime.cancel()
        with pytest.raises(StationError):
            harness.scheduler.force_complete(job['id'], target)

        harness.runtime.pause()
        harness.scheduler.tick(harness.runtime, submit, target)
        assert harness.runtime.status == 'paused'
        harness.runtime.resume()
        next_mission = {'id': 'next', 'name': '下一任务', 'repeat': 1, 'points': [POINT_B]}
        harness.runtime.start(next_mission)
        harness.scheduler.tick(harness.runtime, submit, target)
        assert harness.runtime.ready_for_goal()
        assert harness.runtime.mission['id'] == 'next'
        assert harness.store.get('s1')['items'][0]['count'] == 0
        next_goal, _ = harness.runtime.begin_goal()
        harness.scheduler.tick(harness.runtime, submit, target)
        assert harness.runtime.goal_token == next_goal
    finally:
        harness.close()


def test_admin_cancel_pickup_qr_takes_priority_and_preserves_following_goal():
    harness = Harness([_station('s1', '工位1')])
    try:
        def submit(mission, await_ack):
            mission['pickup_qr_expected'] = '一号位'
            return harness.submit(mission, await_ack)

        job, = harness.scheduler.request_navigation('s1')
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.scheduler.tick(harness.runtime, submit)
        harness.drive_to_arrival()
        target = harness.runtime.pickup_qr_target()
        next_mission = {'id': 'return', 'name': '回初始点', 'repeat': 1, 'points': [POINT_B]}
        harness.runtime.start(next_mission)
        harness.scheduler.admin_cancel(job['id'])
        assert harness.scheduler.tick(harness.runtime, submit, target) is True
        assert harness.runtime.ready_for_goal()
        assert harness.runtime.mission['id'] == 'return'
        assert harness.runtime.pickup_qr_target() is None
        assert harness.store.get('s1')['items'][0]['count'] == 2
        assert harness.scheduler.admin_snapshot()['jobs'][-1]['phase'] == 'aborted'
    finally:
        harness.close()


def test_acknowledge_rejected_before_arrival():
    harness = Harness([_station('s1', '工位1', mode='auto')])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        try:
            harness.scheduler.acknowledge('s1')
        except StationError:
            pass
        else:
            raise AssertionError('未到站就允许确认')
    finally:
        harness.close()


# ── 共用停车点合并 ──

def test_shared_point_merges_into_one_visit():
    harness = Harness([
        _station('s1', '工位1', mode='auto'),
        _station('s2', '工位2', mode='auto'),
    ])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.scheduler.adjust_count('s2', 'item-1', 2)
        harness.tick()
        jobs = harness.scheduler.admin_snapshot()['active_jobs']
        assert len(jobs) == 1
        assert sorted(jobs[0]['stations']) == ['s1', 's2']

        harness.drive_to_arrival()
        harness.tick()
        # 一个工位确认后车辆不能走
        harness.scheduler.acknowledge('s1')
        harness.tick()
        assert harness.runtime.status == 'holding'
        assert harness.store.get('s1')['items'][0]['count'] == 2
        # 两个工位都确认后才放行，并各自清零
        harness.scheduler.acknowledge('s2')
        harness.tick()
        assert harness.runtime.status == 'completed'
        assert harness.store.get('s1')['items'][0]['count'] == 0
        assert harness.store.get('s2')['items'][0]['count'] == 0
    finally:
        harness.close()


def test_shared_notice_for_other_station():
    harness = Harness([
        _station('s1', '工位1', mode='auto'),
        _station('s2', '工位2', mode='auto'),
    ])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        harness.drive_to_arrival()
        harness.tick()
        notice = harness.scheduler.station_state('s2')['shared_notice']
        assert notice is not None
        assert notice['station_names'] == ['工位1']
    finally:
        harness.close()


def test_different_points_are_separate_jobs():
    harness = Harness([
        _station('s1', '工位1', mode='auto'),
        _station('s2', '工位2', mode='auto', point_ids=['p2']),
    ])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.scheduler.adjust_count('s2', 'item-1', 2)
        harness.tick()
        jobs = harness.scheduler.admin_snapshot()['active_jobs']
        assert len(jobs) == 2
        assert harness.runtime.status != 'idle'
    finally:
        harness.close()


# ── 与巡逻任务共存 ──

def test_station_job_queues_behind_running_patrol():
    harness = Harness([_station('s1', '工位1', mode='auto')])
    try:
        patrol = {
            'id': 'patrol-1', 'name': '日常巡逻', 'map_id': 'my_map',
            'repeat': 1,
            'points': [dict(POINT_A), dict(POINT_B)],
        }
        harness.runtime.start(patrol)
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        # 不打断巡逻：工位任务排在其后
        job = harness.scheduler.admin_snapshot()['active_jobs'][0]
        assert job['phase'] == 'queued'
        assert job['submitted'] is True
        state = harness.scheduler.station_state('s1')
        assert state['phase'] == 'queued'
        assert harness.runtime.status == 'running'
    finally:
        harness.close()


def test_admin_cancel_releases_station_job():
    harness = Harness([_station('s1', '工位1', mode='auto')])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        job = harness.scheduler.admin_snapshot()['active_jobs'][0]
        harness.scheduler.admin_cancel(job['id'])
        harness.tick()
        assert harness.scheduler.admin_snapshot()['active_jobs'] == []
        assert harness.store.get('s1')['items'][0]['count'] == 2  # 未清零
    finally:
        harness.close()


def test_force_complete_job_by_admin():
    harness = Harness([_station('s1', '工位1', mode='auto')])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        harness.drive_to_arrival()
        harness.tick()
        job = harness.scheduler.admin_snapshot()['active_jobs'][0]
        harness.scheduler.force_complete(job['id'])
        harness.tick()
        assert harness.runtime.status == 'completed'
        assert harness.store.get('s1')['items'][0]['count'] == 0
    finally:
        harness.close()


def test_cancel_before_dispatch_drops_job():
    harness = Harness([_station('s1', '工位1', mode='manual')])
    try:
        harness.scheduler.request_navigation('s1')
        job = harness.scheduler.station_state('s1')['job']
        assert job['submitted'] is False
        harness.scheduler.cancel_request('s1', job['id'])
        harness.tick()
        assert harness.scheduler.admin_snapshot()['active_jobs'] == []
        assert harness.runtime.status == 'idle'
    finally:
        harness.close()


def test_cooldown_blocks_repeat_auto_requests():
    harness = Harness([
        _station('s1', '工位1', mode='auto', cooldown_seconds=3600)])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        harness.drive_to_arrival()
        harness.tick()
        harness.scheduler.acknowledge('s1')
        harness.tick()
        assert harness.runtime.status == 'completed'
        # 冷却期内即使再次达到阈值也不会自动再次叫车
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        assert harness.runtime.status == 'completed'
        assert harness.scheduler.admin_snapshot()['active_jobs'] == []
    finally:
        harness.close()


def test_cancelled_mission_aborts_station_job():
    """导航任务被管理员取消后，作业必须结束，不能永久卡住该工位。"""
    harness = Harness([_station('s1', '工位1', mode='auto')])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        assert harness.runtime.status == 'running'
        harness.runtime.cancel()
        harness.tick()
        assert harness.scheduler.admin_snapshot()['active_jobs'] == []
        state = harness.scheduler.station_state('s1')
        # 计数不清零，工位可以再次呼叫
        assert state['phase'] == 'ready'
        assert harness.store.get('s1')['items'][0]['count'] == 2
    finally:
        harness.close()


def test_auto_retry_guard_prevents_flapping():
    """作业中止后自动模式不会立刻反复重发，过了保护窗口才重试。"""
    clock = Clock()
    harness = Harness([_station('s1', '工位1', mode='auto')], clock=clock)
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        harness.runtime.cancel()
        harness.tick()
        assert harness.scheduler.admin_snapshot()['active_jobs'] == []
        clock.now += 5.0
        for _ in range(6):
            harness.tick()
        assert harness.scheduler.admin_snapshot()['active_jobs'] == []
        clock.now += 30.0
        for _ in range(6):
            harness.tick()
        assert harness.scheduler.admin_snapshot()['active_jobs'] != []
    finally:
        harness.close()


def test_station_can_request_again_after_abort():
    harness = Harness([_station('s1', '工位1', mode='auto')])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        harness.runtime.cancel()
        harness.tick()
        harness.scheduler.request_navigation('s1')
        harness.tick()
        assert harness.runtime.status == 'running'
        job = harness.scheduler.admin_snapshot()['active_jobs'][0]
        assert job['stations'] == ['s1']
    finally:
        harness.close()


def test_mode_switch_to_auto_triggers_existing_count():
    harness = Harness([_station('s1', '工位1', mode='manual')])
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)
        harness.tick()
        assert harness.runtime.status == 'idle'
        harness.scheduler.set_mode('s1', 'auto')
        harness.tick()
        assert harness.runtime.status == 'running'
    finally:
        harness.close()


def test_missing_point_is_reported_clearly():
    harness = Harness([_station('s1', '工位1', mode='manual')])
    try:
        harness.points = {}
        try:
            harness.scheduler.request_navigation('s1')
        except StationError as error:
            assert '停车点' in str(error)
        else:
            raise AssertionError('停车点缺失时没有报错')
    finally:
        harness.close()


# ── 撤回与到站超时（2026-09-28 修的两个"卡死"缺陷）──

PATROL = {
    'id': 'patrol-1', 'name': '日常巡逻', 'map_id': 'my_map', 'repeat': 1,
    'points': [dict(POINT_B)],
}


def test_runtime_drop_queued_contract():
    """runtime.drop_queued 的契约：只摘队列、不碰正在执行的任务。

    这个方法在 2026-09-28 之前**缺失**（调度器一直在调用它），
    这里把契约固定下来，避免再被误删。
    """
    runtime = PatrolRuntime()
    assert runtime.drop_queued('ghost') is False          # 不存在的 id
    assert runtime.drop_queued('') is False               # 空 id
    runtime.start(dict(PATROL), await_ack=False)          # 占住车
    second = dict(PATROL)
    second['id'] = 'patrol-2'
    assert runtime.start(second, await_ack=False) == 'queued'
    assert [entry['id'] for entry in runtime.snapshot()['queue']] == ['patrol-2']

    assert runtime.drop_queued('patrol-2') is True
    assert runtime.snapshot()['queue'] == []
    assert runtime.status == 'running'                    # 正在跑的不受影响
    assert runtime.drop_queued('patrol-2') is False       # 重复摘除返回 False
    assert runtime.drop_queued('patrol-1') is False       # 正在执行的不在队列里


def test_cancel_queued_job_really_removes_it_from_queue():
    """撤回一个已派发、还在排队的工位作业：必须真的从运行时队列里摘掉。

    旧代码在这里调用 runtime.drop_queued()，而那个方法**根本不存在**：
    撤回会抛 AttributeError，被 patrol_node 里包着 tick 的 try/except 吞掉、
    只留一行日志。结果是"点了撤回，车以后还是会去"，同时工位因为作业仍未
    终态而被"已有叫车任务在进行中"卡住。
    """
    harness = Harness([_station('s1', '工位1', mode='manual')])
    try:
        harness.submit(PATROL, await_ack=False)      # 先占住车，让工位作业只能排队
        harness.scheduler.request_navigation('s1')
        harness.tick()                               # 派发 -> 进入运行时队列
        queued = [entry['id'] for entry in harness.runtime.snapshot()['queue']]
        assert 'station-job-1' in queued, queued

        harness.scheduler.cancel_request('s1')
        harness.tick()

        queued = [entry['id'] for entry in harness.runtime.snapshot()['queue']]
        assert 'station-job-1' not in queued, queued
        jobs = {item['id']: item for item in harness.scheduler.admin_snapshot()['jobs']}
        assert jobs['job-1']['phase'] == 'aborted'
        # 工位必须被放开，可以重新叫车
        assert harness.scheduler.admin_snapshot()['active_jobs'] == []
    finally:
        harness.close()


def test_cancel_active_job_is_refused_and_job_stays_alive():
    """车已在路上/已在点上时撤回：必须拒绝并**保留作业为进行中**。

    旧代码把这个作业直接标成 aborted，但导航仍在继续 —— 车照样开到停车点，
    工位任务 await_ack=True 会让运行时停在点上等确认，而 acknowledge() 与
    force_complete() 都只认非终态作业，于是**没有任何入口能放行**：
    车永久占住队列，后面的任务全部堵死。
    """
    harness = Harness([_station('s1', '工位1', mode='manual')])
    try:
        harness.scheduler.request_navigation('s1')
        harness.tick()
        harness.drive_to_arrival()                   # 到站 -> holding
        harness.tick()
        assert harness.scheduler.admin_snapshot(
        )['active_jobs'][0]['phase'] == 'arrived'

        harness.scheduler.cancel_request('s1')
        harness.tick()

        # 作业必须仍然活着（否则确认链路断了）
        job = harness.scheduler.admin_snapshot()['active_jobs'][0]
        assert job['phase'] == 'arrived', job
        assert job.get('notice'), job
        assert harness.runtime.holding is True

        # 正常确认仍然能走完
        harness.scheduler.acknowledge('s1')
        harness.tick()
        assert harness.runtime.holding is False
        assert harness.scheduler.admin_snapshot()['jobs'][-1]['phase'] == 'done'
    finally:
        harness.close()


def test_hold_timeout_releases_robot_without_resetting_counts():
    """工位一直不点“已完成”：超时后必须放行车，且**不能**清零计数。"""
    clock = Clock()
    harness = Harness([_station('s1', '工位1', mode='manual')],
                      clock=clock, hold_timeout=60.0)
    try:
        harness.scheduler.adjust_count('s1', 'item-1', 2)   # 达到阈值
        harness.scheduler.request_navigation('s1')
        harness.tick()
        harness.drive_to_arrival()
        harness.tick()
        assert harness.runtime.holding is True

        clock.now += 61.0                                   # 超时
        harness.tick()

        assert harness.runtime.holding is False, '超时后车必须被放行'
        snapshot = harness.scheduler.admin_snapshot()
        job = snapshot['jobs'][-1]
        assert job['phase'] == 'aborted', job
        assert '超时' in job['message'], job
        # 计数不清零（货可能没被取走），工位也不再被卡住
        assert harness.store.get('s1')['items'][0]['count'] == 2
        assert snapshot['active_jobs'] == []
    finally:
        harness.close()

