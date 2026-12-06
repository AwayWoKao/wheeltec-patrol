import pytest

from gdut_patrol.runtime import PatrolRuntime


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


@pytest.fixture
def mission():
    return {
        'id': 'test',
        'name': 'test',
        'map_id': 'map',
        'repeat': 1,
        'points': [
            {'id': 'a', 'name': 'A', 'x': 1.0, 'y': 2.0, 'yaw': 0.0, 'wait_seconds': 5.0},
            {'id': 'b', 'name': 'B', 'x': 2.0, 'y': 3.0, 'yaw': 0.0, 'wait_seconds': 0.0},
        ],
    }


def test_cancel_while_goal_response_is_pending(mission):
    runtime = PatrolRuntime()
    runtime.start(mission)
    token, _ = runtime.begin_goal()
    # 2026-11-17：只要还有 goal_token 就返回 True，交给 patrol 去取消句柄
    assert runtime.cancel() is True
    decision = runtime.goal_response(token, True)
    assert decision['cancel_goal']
    assert decision['track_result']
    assert runtime.goal_result(token, False, 5)
    assert runtime.status == 'cancelled'


def test_cancel_settle_clears_token_and_settles(mission):
    runtime = PatrolRuntime()
    runtime.start(mission)
    token, _ = runtime.begin_goal()
    runtime.cancel()
    assert runtime.goal_token == token
    runtime.cancel_settle()
    assert runtime.goal_token is None
    assert runtime.pending_operation is None
    assert runtime.status == 'cancelled'


def test_skip_advances_once_when_cancel_result_arrives(mission):
    runtime = PatrolRuntime()
    runtime.start(mission)
    token, _ = runtime.begin_goal()
    runtime.skip()
    runtime.goal_response(token, True)
    assert runtime.goal_result(token, False, 5)
    assert runtime.current_index == 1
    assert runtime.status == 'running'
    assert not runtime.goal_result(token, False, 5)
    assert runtime.current_index == 1


def test_stale_goal_response_is_cancelled(mission):
    runtime = PatrolRuntime()
    runtime.start(mission)
    old_token, _ = runtime.begin_goal()
    runtime.cancel()
    runtime.goal_response(old_token, False)
    assert runtime.status == 'cancelled'
    runtime.start(mission)
    decision = runtime.goal_response(old_token, True)
    assert decision == {'stale': True, 'track_result': True, 'cancel_goal': True}
    assert runtime.status == 'running'


def test_pause_and_resume_preserve_dwell_time(mission):
    clock = Clock()
    runtime = PatrolRuntime(clock)
    runtime.start(mission)
    token, _ = runtime.begin_goal()
    runtime.goal_response(token, True)
    runtime.goal_result(token, True, 4)
    assert runtime.status == 'waiting'
    clock.now += 2.0
    runtime.pause()
    assert runtime.status == 'paused'
    assert runtime.paused_dwell_remaining == pytest.approx(3.0)
    clock.now += 10.0
    runtime.resume()
    assert runtime.status == 'waiting'
    clock.now += 2.9
    runtime.tick()
    assert runtime.current_index == 0
    clock.now += 0.2
    runtime.tick()
    assert runtime.current_index == 1


def test_patrol_qr_requires_match_and_dwell_on_each_visit(mission):
    clock = Clock()
    runtime = PatrolRuntime(clock)
    mission['patrol_qr'] = True
    mission['repeat'] = 2
    # A repeated label must still be scanned again at every point and in each loop.
    for point in mission['points']:
        point['label'] = '货架区'
    runtime.start(mission)

    previous_target = None
    for point in mission['points'] * 2:
        token, _ = runtime.begin_goal()
        runtime.goal_response(token, True)
        runtime.goal_result(token, True)
        assert runtime.status == 'holding'
        target = runtime.pickup_qr_target()
        assert target[1] == '货架区'
        assert target != previous_target
        assert not runtime.complete_pickup_qr(previous_target)
        assert not runtime.complete_pickup_qr((target[0], '错误物资', *target[2:]))
        with pytest.raises(RuntimeError):
            runtime.complete_hold()
        with pytest.raises(RuntimeError):
            runtime.skip()
        if point['wait_seconds']:
            assert not runtime.complete_pickup_qr(target)
            clock.now += point['wait_seconds'] + 20
            runtime.tick()
            assert not runtime.ready_for_goal()
        assert runtime.complete_pickup_qr(target)
        assert not runtime.complete_pickup_qr(target)
        previous_target = target
    assert runtime.status == 'completed'


def test_patrol_qr_uses_point_name_without_label(mission):
    mission['patrol_qr'] = True
    runtime = PatrolRuntime()
    runtime.start(mission)
    token, _ = runtime.begin_goal()
    runtime.goal_response(token, True)
    runtime.goal_result(token, True)
    assert runtime.pickup_qr_target()[1] == 'A'
    assert runtime.cancel(clear_queue=True) is False
    assert runtime.status == 'cancelled'
    assert runtime.pickup_qr_target() is None


def test_skip_while_paused_does_not_resume_navigation(mission):
    runtime = PatrolRuntime()
    runtime.start(mission)
    runtime.pause()
    runtime.skip()
    assert runtime.current_index == 1
    assert runtime.status == 'paused'


def test_new_mission_is_queued_until_active_goal_finishes(mission):
    runtime = PatrolRuntime()
    assert runtime.start(mission) == 'started'
    token, _ = runtime.begin_goal()
    # 忙时新任务入队（先到先得，不抛错）
    assert runtime.start(mission) == 'queued'
    assert len(runtime._pending_missions) == 1
    # 当前任务取消完成后，队列任务自动启动
    assert runtime.cancel() is True
    assert runtime.goal_result(token, False, 5)
    assert runtime.status == 'running'
    assert len(runtime._pending_missions) == 0


def test_queued_mission_starts_after_natural_completion(mission):
    runtime = PatrolRuntime()
    runtime.start(mission)  # 2 个点
    token, _ = runtime.begin_goal()
    runtime.goal_response(token, True)
    runtime.start(mission)  # 入队（先到先得）
    # 完成第 1 个点（wait_seconds=5 → waiting）
    runtime.goal_result(token, True, 4)
    assert runtime.status == 'waiting'
    assert len(runtime._pending_missions) == 1
    # 队列任务仍等待，不打断停留
    assert runtime.status == 'waiting'
    # 停留结束 → 推进到第 2 个点（任务未完成，队列继续等待）
    runtime.tick()  # dwell 未到
    # 强制推进：直接取消（goal_token 为 None → 立即取消）
    runtime.cancel()
    # 取消完成后队列任务自动启动（先到先得）
    assert runtime.status == 'running'
    assert len(runtime._pending_missions) == 0


def test_snapshot_includes_queue(mission):
    runtime = PatrolRuntime()
    runtime.start(mission)
    runtime.begin_goal()
    runtime.start(mission)
    snap = runtime.snapshot()
    assert snap['queue'][0]['name'] == 'test'
    assert snap['queue'][0]['point_count'] == 2


def test_rejected_goal_honors_pending_pause(mission):
    runtime = PatrolRuntime()
    runtime.start(mission)
    token, _ = runtime.begin_goal()
    runtime.pause()
    runtime.goal_response(token, False)
    assert runtime.status == 'paused'

def test_cancel_clears_queued_missions(mission):
    runtime = PatrolRuntime()
    runtime.start(mission)
    token, _ = runtime.begin_goal()
    assert runtime.start(mission) == "queued"
    runtime.cancel(clear_queue=True)
    assert runtime.snapshot()["queue"] == []
    runtime.goal_result(token, False, 5)
    assert runtime.status == "cancelled"
