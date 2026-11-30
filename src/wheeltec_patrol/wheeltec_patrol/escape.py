"""逃逸目标点：导航失败时，在地图上选一个附近的空闲位姿。

纯函数，不依赖 ROS；地图用 localization_check.MapGrid（有 cell_of / is_occupied）。
"""
import math

DEFAULT_DISTANCES = (0.8, 1.2)
DEFAULT_OFFSETS = (math.pi, math.pi / 2, -math.pi / 2, 3 * math.pi / 4, -3 * math.pi / 4)
STEP_M = 0.1
CLEARANCE_M = 0.25


def _free(grid, x, y):
    cell = grid.cell_of(x, y)
    if cell is None:
        return False
    return not grid.is_occupied(cell[0], cell[1])


def _clear(grid, x, y, radius=CLEARANCE_M):
    for dx in (-radius, 0.0, radius):
        for dy in (-radius, 0.0, radius):
            if not _free(grid, x + dx, y + dy):
                return False
    return True


def choose_escape_pose(pose, grid, distances=DEFAULT_DISTANCES, offsets=DEFAULT_OFFSETS):
    """返回 {x, y, yaw, distance} 或 None。

    候选顺序：正后方 → 左 → 右 → 后左 → 后右；距离由近到远。
    要求目标点周围 clearance 内全空闲，且从当前位置到目标的直线逐点空闲。
    """
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    for distance in distances:
        for offset in offsets:
            target_yaw = yaw + offset
            tx = x + distance * math.cos(target_yaw)
            ty = y + distance * math.sin(target_yaw)
            steps = max(2, int(distance / STEP_M))
            ok = True
            for index in range(1, steps + 1):
                sx = x + (tx - x) * index / steps
                sy = y + (ty - y) * index / steps
                if not _free(grid, sx, sy):
                    ok = False
                    break
            if not ok:
                continue
            if _clear(grid, tx, ty):
                return {"x": tx, "y": ty, "yaw": target_yaw, "distance": distance}
    return None