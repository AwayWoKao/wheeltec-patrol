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
