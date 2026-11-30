"""到点后的朝向对齐：纯数学，方便单测。"""
import math


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def spin_delta(target_yaw, current_yaw):
    """返回从 current_yaw 转到 target_yaw 的相对角度（-pi..pi）。"""
    return normalize_angle(float(target_yaw) - float(current_yaw))


def needs_alignment(delta, tolerance_rad):
    return abs(normalize_angle(delta)) > abs(float(tolerance_rad))