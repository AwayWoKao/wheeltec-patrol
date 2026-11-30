"""choose_escape_pose 的纯函数测试。"""
import math

from wheeltec_patrol.escape import choose_escape_pose


class FakeGrid(object):
    def __init__(self, blocked=()):
        self.blocked = set(blocked)

    def cell_of(self, x, y):
        return (int(round(y / 0.05)), int(round(x / 0.05)))

    def is_occupied(self, row, col):
        return (row, col) in self.blocked


def test_open_space_picks_behind():
    pose = (0.0, 0.0, 0.0)
    result = choose_escape_pose(pose, FakeGrid())
    assert result is not None
    assert result["x"] < -0.5
    assert abs(result["y"]) < 1e-6
    assert result["yaw"] == math.pi


def test_wall_behind_picks_side():
    pose = (0.0, 0.0, 0.0)
    blocked = [(0, col) for col in range(-40, 5)]
    result = choose_escape_pose(pose, FakeGrid(blocked))
    assert result is not None
    assert abs(result["y"]) > 0.3


def test_fully_blocked_returns_none():
    blocked = [(row, col) for row in range(-40, 41) for col in range(-40, 41)]
    assert choose_escape_pose((0.0, 0.0, 0.0), FakeGrid(blocked)) is None


def test_target_near_obstacle_is_skipped():
    blocked = [(row, col) for row in range(-20, 21) for col in range(-30, -10)]
    result = choose_escape_pose((0.0, 0.0, 0.0), FakeGrid(blocked))
    assert result is not None