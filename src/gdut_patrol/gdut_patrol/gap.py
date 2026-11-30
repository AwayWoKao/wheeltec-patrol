"""探索用几何工具：从激光里挑一个车能安全进去的间隙。

纯函数、不依赖 rclpy，和 relocalization.py 一样可以直接单测。
对应 ISSUE-001 / 31-探索行为调研（方案 B+D）。
"""
import math

DEFAULT_FOV_DEG = 160.0
DEFAULT_BIN_DEG = 5.0
DEFAULT_MIN_GAP_WIDTH_M = 0.8
DEFAULT_MIN_RANGE_M = 1.0
DEFAULT_ROBOT_WIDTH_M = 0.6
DEFAULT_SAFETY_MARGIN_M = 0.2


def _bin_min_ranges(ranges, angle_min, angle_increment, range_min, range_max,
                    fov_deg, bin_deg):
    half = math.radians(fov_deg) / 2.0
    step = math.radians(bin_deg)
    count = max(1, int(round(2.0 * half / step)))
    bins = [math.inf] * count
    for index, value in enumerate(ranges or []):
        angle = angle_min + index * angle_increment
        if angle < -half or angle > half:
            continue
        try:
            distance = float(value)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(distance) or distance < range_min or distance > range_max:
            continue
        slot = int((angle + half) / step)
        slot = 0 if slot < 0 else count - 1 if slot >= count else slot
        if distance < bins[slot]:
            bins[slot] = distance
    return bins, count, half, step


def ramp_value(current, target, limit):
    """把 current 朝 target 限速逼近（每周期最多变化 limit），用于速度平滑。"""
    limit = abs(float(limit))
    delta = float(target) - float(current)
    if delta > limit:
        delta = limit
    elif delta < -limit:
        delta = -limit
    return float(current) + delta


def choose_gap(ranges, angle_min, angle_increment, range_min, range_max,
               fov_deg=DEFAULT_FOV_DEG, bin_deg=DEFAULT_BIN_DEG,
               min_gap_width_m=DEFAULT_MIN_GAP_WIDTH_M,
               min_range_m=DEFAULT_MIN_RANGE_M,
               robot_width_m=DEFAULT_ROBOT_WIDTH_M,
               safety_margin_m=DEFAULT_SAFETY_MARGIN_M):
    """在车头 ±fov/2 内找最宽的安全间隙。

    返回 dict：
      found           是否有满足宽度要求的间隙
      angle           间隙中心相对车头的角度（弧度），正值向左
      width_m         间隙宽度（最近距离处的弦长）
      range_m         间隙内最近回波距离
      score           评分（宽度 - 0.5*|角度|）
      fallback_angle  不满足时的最空旷方向，用于原地转向重扫
    """
    bins, count, half, step = _bin_min_ranges(
        ranges, angle_min, angle_increment, range_min, range_max, fov_deg, bin_deg)
    required = max(min_gap_width_m, robot_width_m + safety_margin_m)
    best = None
    index = 0
    while index < count:
        if not (math.isfinite(bins[index]) and bins[index] >= min_range_m):
            index += 1
            continue
        start = index
        while (index < count and math.isfinite(bins[index])
               and bins[index] >= min_range_m):
            index += 1
        span = (index - start) * step
        distance = min(bins[start:index])
        width = 2.0 * distance * math.sin(span / 2.0)
        center = -half + (start + (index - start) / 2.0) * step
        if width < required:
            continue
        score = width - 0.5 * abs(center)
        if best is None or score > best["score"]:
            best = {"found": True, "angle": center, "width_m": width,
                    "range_m": distance, "score": score}
    if best is not None:
        best["fallback_angle"] = best["angle"]
        return best
    fallback_angle = 0.0
    widest = -1.0
    for slot, distance in enumerate(bins):
        if math.isfinite(distance) and distance > widest:
            widest = distance
            fallback_angle = -half + (slot + 0.5) * step
    return {"found": False, "angle": fallback_angle, "width_m": 0.0,
            "range_m": 0.0, "score": 0.0, "fallback_angle": fallback_angle}