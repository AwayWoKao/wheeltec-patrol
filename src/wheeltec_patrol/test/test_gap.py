"""gap.choose_gap 的纯函数测试（不依赖 ROS）。"""
import math

import pytest

from wheeltec_patrol.gap import choose_gap, ramp_value


def _scan(default=4.0, overrides=None):
    inc = math.radians(1.0)
    ranges = [default] * 360
    for center_deg, half_deg, value in (overrides or []):
        for index in range(360):
            angle = -180 + index
            delta = ((angle - center_deg + 180) % 360) - 180
            if abs(delta) <= half_deg:
                ranges[index] = value
    return ranges, -math.pi, inc


def _call(ranges, angle_min, inc, **kwargs):
    return choose_gap(ranges, angle_min, inc, 0.05, 12.0, **kwargs)


def test_ramp_value_limits_each_step():
    assert ramp_value(0.0, 0.12, 0.02) == pytest.approx(0.02)
    assert ramp_value(0.12, 0.0, 0.02) == pytest.approx(0.10)
    assert ramp_value(0.0, 0.01, 0.02) == pytest.approx(0.01)
    assert ramp_value(0.5, 0.1, 0.0) == pytest.approx(0.5)


def test_open_space_picks_straight_ahead():
    ranges, amin, inc = _scan(default=5.0)
    gap = _call(ranges, amin, inc)
    assert gap["found"] is True
    assert abs(gap["angle"]) < math.radians(5.0)
    assert gap["width_m"] > 3.0


def test_wall_ahead_turns_to_the_side():
    ranges, amin, inc = _scan(overrides=[(0, 25, 0.5)])
    gap = _call(ranges, amin, inc)
    assert gap["found"] is True
    assert abs(gap["angle"]) > math.radians(20.0)
    assert gap["range_m"] >= 1.0


def test_dead_end_reports_no_gap():
    ranges, amin, inc = _scan(default=0.4)
    gap = _call(ranges, amin, inc)
    assert gap["found"] is False
    assert math.isfinite(gap["fallback_angle"])


def test_corridor_gap_wide_enough():
    ranges, amin, inc = _scan(default=0.5, overrides=[(0, 10, 3.0)])
    gap = _call(ranges, amin, inc)
    assert gap["found"] is True
    assert abs(gap["angle"]) < math.radians(5.0)
    assert gap["width_m"] >= 1.0


def test_narrow_gap_is_rejected():
    ranges, amin, inc = _scan(default=0.5, overrides=[(0, 3, 2.0)])
    gap = _call(ranges, amin, inc)
    assert gap["found"] is False


def test_all_nonfinite_reports_no_gap():
    ranges = [float("inf")] * 360
    gap = _call(ranges, -math.pi, math.radians(1.0))
    assert gap["found"] is False


def test_single_bad_beam_does_not_break_open_space():
    ranges, amin, inc = _scan(default=5.0)
    ranges[180] = float("nan")
    gap = _call(ranges, amin, inc)
    assert gap["found"] is True
    assert gap["width_m"] > 3.0