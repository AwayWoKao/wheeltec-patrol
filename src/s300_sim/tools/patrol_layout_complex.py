#!/usr/bin/env python3
"""复杂测试场地布局（complex layout）—— 与 patrol_layout.py 同结构。

由 build_complex_assets.py 生成：
    worlds/patrol_complex.sdf  +  maps/patrol_complex.pgm/.yaml

设计目标（比 patrol_world 更难）：
  * 中央 2.4 x 1.8 环岛，形成 1.7 m 宽的环形通道（必须绕行，且两侧都窄）
  * 三组 1.4 m / 1.6 m / 2.0 m 的错位门洞（最小门洞只有车宽 + 0.8 m）
  * 东侧立柱阵（4 根 0.36 m 立柱，间距 1.4 m）
  * 两处需要掉头的死胡同（东北、东南）
  * 障碍物更密：桌子、货架、托盘
注意：墙体必须是轴对齐矩形，地图栅格化才不会出现斜边锯齿。
"""
WALL_THICKNESS = 0.15
WALL_HEIGHT = 1.2

WORLD_NAME = "patrol_world"      # 保持 world 名不变，桥接话题 /world/patrol_world/* 不用改
ROBOT_NAME = "s300_robot"

MAP_RESOLUTION = 0.05
MAP_XMIN, MAP_XMAX = -10.0, 10.0
MAP_YMIN, MAP_YMAX = -7.0, 7.0

SPAWN = {"x": -8.2, "y": 2.60, "z": 0.10, "yaw": 0.0}

# ---------------------------------------------------------------- 外墙
PERIMETER_WALLS = [
    (-9.575, 6.425, 9.575, 6.575),
    (-9.575, -6.575, 9.575, -6.425),
    (-9.575, -6.575, -9.425, 6.575),
    (9.425, -6.575, 9.575, 6.575),
]

# ---------------------------------------------------------------- 内墙
# 三段纵向隔断 + 两段横向隔断，门洞错位，迫使路径多次转弯。
CORRIDOR_WALLS = [
    # x = -3.0 纵墙：两个 1.4 m 门（y=+3.4 / -3.4）
    (-3.075, -6.425, -2.925, -4.10),
    (-3.075, -2.70, -2.925, 2.70),
    (-3.075, 4.10, -2.925, 6.425),
    # x = +3.0 纵墙：1.6 m 门（y=-1.1）+ 1.4 m 门（y=+4.3）
    (2.925, -6.425, 3.075, -1.90),
    (2.925, -0.30, 3.075, 3.60),
    (2.925, 5.00, 3.075, 6.425),
    # 西区 y=0 横墙：1.4 m 门（x=-6.2）
    (-9.425, -0.075, -6.90, 0.075),
    (-5.50, -0.075, -3.075, 0.075),
    # 西北储物间：只有一扇 0.70 m 门（车宽 0.60 + 0.10，压力测试点）
    (-5.675, 4.525, -5.525, 5.00),
    (-5.675, 5.70, -5.525, 6.425),
    (-5.525, 4.525, -3.075, 4.675),
    # 中区 y=3.6 横墙：1.6 m 门（x=0），把中央环岛与北侧房间隔开
    (-2.925, 3.525, -0.80, 3.675),
    (0.80, 3.525, 2.925, 3.675),
    # 东区 y=+2.2 横墙：1.4 m 门（x=4.6）
    (3.075, 2.125, 3.90, 2.275),
    (5.30, 2.125, 9.425, 2.275),
    # 东区 y=-2.6 横墙：1.4 m 门（x=7.9）—— 门后是东南死胡同
    (3.075, -2.675, 7.20, -2.525),
    (8.60, -2.675, 9.425, -2.525),
    # 东北角小隔断（x=6.2，2.0 m 开口）
    (6.125, 2.275, 6.275, 3.30),
]

DIVIDER_WALLS = []

WALLS = PERIMETER_WALLS + CORRIDOR_WALLS + DIVIDER_WALLS

# ---------------------------------------------------------------- 室内障碍
OBSTACLES = [
    # 中央环岛：2.4 x 1.8，两侧各留 1.7 m
    dict(name="center_island", kind="box", x=0.0, y=0.0,
         sx=2.40, sy=1.80, sz=1.00, yaw=0.0),
    # 西区：斜桌 + 货箱
    dict(name="west_desk", kind="box", x=-7.9, y=4.9, sx=1.30, sy=0.75, sz=0.55, yaw=0.30),
    dict(name="west_cabinet", kind="box", x=-4.6, y=-5.0, sx=1.20, sy=0.50, sz=0.90, yaw=0.0),
    # 中北房间：长货架
    dict(name="north_shelf", kind="box", x=1.2, y=5.9, sx=2.40, sy=0.40, sz=1.10, yaw=0.0),
    # 中区南侧：货箱
    dict(name="south_crate", kind="box", x=-1.0, y=-4.6, sx=0.80, sy=0.80, sz=0.60, yaw=0.0),
    # 东区立柱阵（半径 0.18，间距 1.4 m）
    dict(name="east_pillar_1", kind="cylinder", x=4.60, y=0.20, radius=0.18, height=1.2),
    dict(name="east_pillar_2", kind="cylinder", x=6.00, y=1.10, radius=0.18, height=1.2),
    dict(name="east_pillar_3", kind="cylinder", x=7.40, y=0.20, radius=0.18, height=1.2),
    dict(name="east_pillar_4", kind="cylinder", x=8.80, y=1.10, radius=0.18, height=1.2),
    # 东北死胡同：托盘
    dict(name="ne_pallet", kind="box", x=8.60, y=5.30, sx=1.00, sy=0.80, sz=0.45, yaw=0.0),
    # 东南死胡同：柜子
    dict(name="se_cabinet", kind="box", x=8.40, y=-5.20, sx=1.20, sy=0.50, sz=0.90, yaw=0.0),
]

# ---------------------------------------------------------------- 测试路径点
PATROL_WAYPOINTS = [
    dict(name="west_north", x=-7.60, y=3.80, yaw=0.0),
    dict(name="west_south", x=-7.60, y=-3.80, yaw=0.0),
    dict(name="west_door", x=-6.90, y=1.00, yaw=0.0),
    dict(name="center_west", x=-1.90, y=0.00, yaw=1.57),
    dict(name="center_north", x=0.00, y=2.80, yaw=1.57),
    dict(name="north_room", x=1.20, y=5.00, yaw=1.57),
    dict(name="center_east", x=2.00, y=0.00, yaw=0.0),
    dict(name="east_mid", x=7.90, y=-0.60, yaw=0.0),
    dict(name="east_ne", x=8.40, y=4.20, yaw=1.57),
    dict(name="east_se", x=7.60, y=-4.40, yaw=-1.57),
]

WALL_COLORS = {
    "perimeter": "0.75 0.78 0.82 1",
    "corridor": "0.85 0.86 0.88 1",
    "divider": "0.70 0.74 0.80 1",
}
