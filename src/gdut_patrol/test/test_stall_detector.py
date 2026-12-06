from gdut_patrol.stall_detector import StallDetector


def test_no_cmd_no_stall():
    d = StallDetector()
    assert d.update(0.0, 0.0, 0.0, 0.0, 0.0) is False


def test_blocked_forward_triggers_after_window():
    d = StallDetector()
    assert d.update(0.2, 0.0, 0.0, 0.0, 0.0) is False
    assert d.update(0.2, 0.0, 0.0, 0.0, 0.29) is False
    assert d.update(0.2, 0.0, 0.0, 0.0, 0.31) is True


def test_moving_is_not_stall():
    d = StallDetector()
    for t in (0.0, 0.2, 0.4, 0.6):
        assert d.update(0.2, 0.0, 0.18, 0.0, t) is False


def test_hold_keeps_event_after_recovery():
    d = StallDetector()
    d.update(0.2, 0.0, 0.0, 0.0, 0.0)
    assert d.update(0.2, 0.0, 0.0, 0.0, 0.4) is True
    assert d.update(0.2, 0.0, 0.2, 0.0, 0.5) is True   # 保持期内
    assert d.update(0.2, 0.0, 0.2, 0.0, 1.0) is False  # 保持结束


def test_spin_blocked():
    d = StallDetector()
    assert d.update(0.0, 1.0, 0.0, 0.0, 0.0) is False
    assert d.update(0.0, 1.0, 0.0, 0.0, 0.35) is True


def test_disabled_never_triggers():
    d = StallDetector(enabled=False)
    assert d.update(0.2, 0.0, 0.0, 0.0, 5.0) is False

def _feed_pose(d, x, y, yaw, t0, t1, step=0.1):
    t = t0
    while t <= t1:
        d.record_pose(x, y, yaw, t)
        t += step


def test_displacement_stall_when_blocked():
    d = StallDetector(disp_seconds=2.0)
    _feed_pose(d, 0.0, 0.0, 0.0, 0.0, 2.5)
    assert d.update(0.1, 0.0, 0.099, 0.0, 2.5) is False   # 速度比不成立
    _feed_pose(d, 0.0, 0.0, 0.0, 2.6, 2.9)
    assert d.update(0.1, 0.0, 0.099, 0.0, 2.9) is True    # 位移判据成立


def test_displacement_moving_is_not_stall():
    d = StallDetector(disp_seconds=2.0)
    for i in range(30):
        d.record_pose(0.05 * i, 0.0, 0.0, i * 0.1)
    assert d.update(0.1, 0.0, 0.099, 0.0, 2.9) is False


def test_spin_in_place_is_not_displacement_stall():
    d = StallDetector(disp_seconds=2.0)
    for i in range(30):
        d.record_pose(0.0, 0.0, 0.1 * i, i * 0.1)
    assert d.update(0.0, 1.0, 0.0, 0.99, 2.9) is False
