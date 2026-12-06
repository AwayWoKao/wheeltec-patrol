#!/usr/bin/env python3
"""巡逻场景布局 —— 唯一数据源 (single source of truth)

Gazebo 世界文件 (patrol_world.sdf) 与 Nav2 静态地图 (patrol_world.pgm) 都由本文件
生成，因此「仿真环境」与「建图结果」严格一致，不会出现地图与现实不符的问题。

修改场景只需要改本文件，然后执行：
    python3 src/s300_sim/tools/build_patrol_assets.py

布局说明（俯视，单位 m）：
    x ∈ [-10, 10], y ∈ [-7, 7]，层高 1.2 m 的墙体（15 cm 厚）
    ┌──────────┬──────────┬──────────┬──────────┐
    │  room A  │  room B  │  room C  │  room D  │   y ∈ [ 1.4, 6.4]
    ├── 门 ────┼── 门 ────┼── 门 ────┼── 门 ────┤
    │            中央走廊 (y ∈ [-1.27, 1.27])      │
    ├── 门 ────┼── 门 ────┼── 门 ────┼── 门 ────┤
    │  room A2 │  room B2 │  room C2 │  room D2 │   y ∈ [-6.4, -1.4]
    └──────────┴──────────┴──────────┴──────────┘
    门宽 1.4 m（机器人 0.80 × 0.60 m，够宽但需要规划器真正绕行）
"""

# ---------------------------------------------------------------- 全局参数
WALL_THICKNESS = 0.15
WALL_HEIGHT = 1.2
DOOR_WIDTH = 1.8   # 与真车场地一致：门要留出「膨胀 0.65 + 车宽 0.6」的余量，否则局部控制器会贴门框犹豫

WORLD_NAME = "patrol_world"
ROBOT_NAME = "s300_robot"

# 地图范围 / 栅格分辨率
MAP_RESOLUTION = 0.05
MAP_XMIN, MAP_XMAX = -10.0, 10.0
MAP_YMIN, MAP_YMAX = -7.0, 7.0

# 机器人出生点（走廊西端，朝 +x，也就是正对走廊）
SPAWN = {"x": -8.8, "y": 0.0, "z": 0.10, "yaw": 0.0}

# ---------------------------------------------------------------- 墙体
# 每面墙用轴对齐矩形表示 (xmin, ymin, xmax, ymax)。
# 注意：所有墙体都是轴对齐的，这样地图栅格化不会有斜边锯齿问题。
#
# 建筑外轮廓 (墙体中心线 x=±9.5, y=±6.5)
PERIMETER_WALLS = [
    (-9.575, 6.425, 9.575, 6.575),      # 北
    (-9.575, -6.575, 9.575, -6.425),    # 南
    (-9.575, -6.575, -9.425, 6.575),    # 西
    (9.425, -6.575, 9.575, 6.575),      # 东
]

# 中央走廊两侧的墙 (y = ±1.35)，按 1.4 m 门洞切开。
# 门洞中心 x = -7.35 / -2.60 / 2.60 / 7.35，对应四个房间的中心。
_DOOR_CENTERS = (-7.35, -2.60, 2.60, 7.35)
_CORRIDOR_Y = 1.35
_CORRIDOR_INNER = 9.425            # 东西外墙内表面
_HALF_DOOR = DOOR_WIDTH / 2.0

def _corridor_wall_segments():
    """把走廊墙按门洞切成若干段，返回 [(xmin, xmax), ...]。"""
    gaps = sorted((c - _HALF_DOOR, c + _HALF_DOOR) for c in _DOOR_CENTERS)
    segments, cursor = [], -_CORRIDOR_INNER
    for g0, g1 in gaps:
        if g0 > cursor:
            segments.append((cursor, g0))
        cursor = g1
    if cursor < _CORRIDOR_INNER:
        segments.append((cursor, _CORRIDOR_INNER))
    return segments

_Y0 = _CORRIDOR_Y - WALL_THICKNESS / 2.0   # 1.275
_Y1 = _CORRIDOR_Y + WALL_THICKNESS / 2.0   # 1.425

CORRIDOR_WALLS = (
    [(x0, _Y0, x1, _Y1) for x0, x1 in _corridor_wall_segments()] +   # 北侧
    [(x0, -_Y1, x1, -_Y0) for x0, x1 in _corridor_wall_segments()]   # 南侧
)

# 房间之间的隔墙 (x = -5.2 / 0 / 5.2)，从走廊墙一直顶到外墙
DIVIDER_WALLS = []
for _cx in (-5.2, 0.0, 5.2):
    _x0, _x1 = _cx - WALL_THICKNESS / 2.0, _cx + WALL_THICKNESS / 2.0
    DIVIDER_WALLS.append((_x0, _Y1, _x1, 6.425))       # 上半区
    DIVIDER_WALLS.append((_x0, -6.425, _x1, -_Y1))     # 下半区

WALLS = PERIMETER_WALLS + CORRIDOR_WALLS + DIVIDER_WALLS

# ---------------------------------------------------------------- 室内障碍物
# 让规划器有活干：拐角、窄通道、贴墙箱子、立柱。
# kind='box' 时用 sx/sy/sz + yaw；kind='cylinder' 时用 radius/height。
OBSTACLES = [
    # 走廊：接待台，逼着机器人从南侧绕过
    dict(name="corridor_reception_desk", kind="box", x=0.0, y=0.62,
         sx=1.20, sy=0.50, sz=0.75, yaw=0.0),
    # 走廊西段：贴北墙的木箱，留出 1.9 m 通道
    dict(name="corridor_crate_west", kind="box", x=-4.5, y=0.95,
         sx=0.60, sy=0.60, sz=0.70, yaw=0.0),
    # 走廊东段：贴南墙的货箱
    dict(name="corridor_crate_east", kind="box", x=6.0, y=-0.90,
         sx=0.65, sy=0.60, sz=0.55, yaw=0.15),

    # room A：斜放的桌子
    dict(name="room_a_table", kind="box", x=-6.20, y=5.20,
         sx=1.20, sy=0.80, sz=0.50, yaw=0.35),
    # room B：靠北墙的货架
    dict(name="room_b_shelf", kind="box", x=-2.60, y=5.60,
         sx=2.00, sy=0.40, sz=1.00, yaw=0.0),
    # room C：两个箱子
    dict(name="room_c_box_1", kind="box", x=1.20, y=5.40,
         sx=0.80, sy=0.80, sz=0.80, yaw=0.0),
    dict(name="room_c_box_2", kind="box", x=4.20, y=2.60,
         sx=0.60, sy=0.60, sz=0.50, yaw=0.60),
    # room D：长桌
    dict(name="room_d_table", kind="box", x=7.00, y=5.40,
         sx=1.40, sy=0.90, sz=0.50, yaw=-0.30),

    # room A2：靠南墙的柜子
    dict(name="room_a2_cabinet", kind="box", x=-7.40, y=-5.20,
         sx=1.60, sy=0.50, sz=0.90, yaw=0.0),
    # room B2：立柱
    dict(name="room_b2_pillar", kind="cylinder", x=-3.60, y=-2.60,
         radius=0.20, height=1.2),
    # room C2：立柱
    dict(name="room_c2_pillar", kind="cylinder", x=2.60, y=-4.60,
         radius=0.22, height=1.2),
    # room D2：托盘
    dict(name="room_d2_pallet", kind="box", x=8.10, y=-3.00,
         sx=0.80, sy=0.80, sz=0.40, yaw=0.0),
]

# ---------------------------------------------------------------- 巡逻路径点
# 与 s300_patrol/config/patrol_waypoints.yaml 保持一致（绕场一圈 10 点）
PATROL_WAYPOINTS = [
    dict(name="room_A", x=-7.40, y=3.30, yaw=0.0),
    dict(name="room_B", x=-2.60, y=3.60, yaw=0.0),
    dict(name="room_C", x=2.60, y=3.60, yaw=0.0),
    dict(name="room_D", x=7.00, y=3.60, yaw=0.0),
    dict(name="corridor_east", x=8.40, y=-0.60, yaw=3.1416),
    dict(name="room_D2", x=7.00, y=-3.60, yaw=3.1416),
    dict(name="room_C2", x=2.60, y=-3.60, yaw=3.1416),
    dict(name="room_B2", x=-2.60, y=-3.60, yaw=3.1416),
    dict(name="room_A2", x=-7.40, y=-3.60, yaw=3.1416),
    dict(name="corridor_west", x=-8.00, y=0.40, yaw=0.0),
]

# 墙体配色（按组，方便在 RViz/Gazebo 里区分区域）
WALL_COLORS = {
    "perimeter": "0.75 0.78 0.82 1",
    "corridor": "0.85 0.86 0.88 1",
    "divider": "0.70 0.74 0.80 1",
}
