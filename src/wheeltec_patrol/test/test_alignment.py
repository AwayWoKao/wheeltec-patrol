"""alignment 纯函数测试。"""
import math

import pytest

from wheeltec_patrol.alignment import needs_alignment, normalize_angle, spin_delta


def test_normalize_wraps_to_pi():
    assert normalize_angle(math.pi) == pytest.approx(math.pi)
    assert normalize_angle(-math.pi) == pytest.approx(-math.pi)
    assert normalize_angle(3 * math.pi) == pytest.approx(math.pi)


def test_spin_delta_wraps_around():
    assert spin_delta(0.0, math.radians(179.0)) == pytest.approx(math.radians(-179.0))
    assert spin_delta(math.radians(-170.0), math.radians(170.0)) == pytest.approx(math.radians(20.0))
    assert abs(spin_delta(math.radians(10.0), math.radians(4.0)) - math.radians(6.0)) < 1e-9


def test_needs_alignment_tolerance():
    assert needs_alignment(math.radians(6.0), math.radians(5.0)) is True
    assert needs_alignment(math.radians(4.9), math.radians(5.0)) is False
    assert needs_alignment(math.radians(-6.0), math.radians(5.0)) is True