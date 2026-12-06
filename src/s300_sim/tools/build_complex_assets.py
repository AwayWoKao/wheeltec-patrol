#!/usr/bin/env python3
"""由 patrol_layout.py 同时生成 Gazebo 世界 与 Nav2 静态地图，并做可通行性自检。

用法（在任意目录）：
    python3 src/s300_sim/tools/build_complex_assets.py

产物：
    src/s300_sim/worlds/patrol_complex.sdf      Gazebo Harmonic 世界文件
    src/s300_nav/maps/patrol_complex.pgm        Nav2 占据栅格地图 (P5)
    src/s300_nav/maps/patrol_complex.yaml       地图元数据
    src/s300_nav/maps/patrol_complex_preview.png  仅供人眼检查的预览图

自检内容：
    1. 每个巡逻路径点在栅格上必须是自由空间，且离障碍物 >= 机器人内切半径；
    2. 依次对相邻路径点（含首尾闭合）在「内切半径腐蚀后的自由空间」上做 BFS，
       确认 Nav2 一定存在一条可行路径（否则直接报错，避免等到仿真里才发现）。
"""
import math
import os
import sys

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import patrol_layout_complex as L  # noqa: E402

REPO_SRC = os.path.abspath(os.path.join(HERE, "..", ".."))          # ros2_ws/src
SIM_DIR = os.path.join(REPO_SRC, "s300_sim")
NAV_DIR = os.path.join(REPO_SRC, "s300_nav")

ROBOT_INSCRIBED_RADIUS = 0.30   # 机器人 0.80 x 0.60 的内切半径
ROBOT_CIRCUMSCRIBED_RADIUS = 0.50


# =====================================================================  世界文件
def _material(color, name):
    ambient, diffuse = color, color
    return f"""          <material>
            <ambient>{ambient}</ambient>
            <diffuse>{diffuse}</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>"""


def _box_model(name, xmin, ymin, xmax, ymax, height, color, z0=0.0):
    sx, sy = xmax - xmin, ymax - ymin
    cx, cy = (xmin + xmax) / 2.0, (ymin + ymax) / 2.0
    cz = z0 + height / 2.0
    return f"""
    <!-- {name}: {sx:.3f} x {sy:.3f} m -->
    <model name="{name}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
      <link name="body">
        <collision name="collision">
          <geometry><box><size>{sx:.4f} {sy:.4f} {height:.4f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.4f} {sy:.4f} {height:.4f}</size></box></geometry>
{_material(color, name)}
        </visual>
      </link>
    </model>
"""


def build_world():
    wall_color = {k: v for k, v in L.WALL_COLORS.items()}
    parts = [
        '<?xml version="1.0" ?>',
        "<!-- 本文件由 src/s300_sim/tools/build_complex_assets.py 自动生成，请勿手改 -->",
        "<!-- 场景定义见 src/s300_sim/tools/patrol_layout.py -->",
        f'<sdf version="1.8">',
        f'  <world name="{L.WORLD_NAME}">',
        "    <scene>",
        "      <ambient>0.55 0.55 0.58 1</ambient>",
        "      <background>0.72 0.76 0.82 1</background>",
        "      <shadows>true</shadows>",
        "    </scene>",
        "    <physics name=\"default_physics\" type=\"dart\">",
        "      <max_step_size>0.004</max_step_size>",
        "      <real_time_update_rate>250</real_time_update_rate>",
        "    </physics>",
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>',
        "",
        "    <light type=\"directional\" name=\"sun\">",
        "      <cast_shadows>true</cast_shadows>",
        "      <pose>0 0 20 0 0 0</pose>",
        "      <diffuse>0.9 0.9 0.9 1</diffuse>",
        "      <specular>0.2 0.2 0.2 1</specular>",
        "      <direction>-0.4 0.3 -0.9</direction>",
        "    </light>",
        "",
        # 地面
        """    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material>
            <ambient>0.35 0.35 0.36 1</ambient>
            <diffuse>0.45 0.45 0.46 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
""",
        "    <!-- ==================== 墙体 ==================== -->",
    ]

    idx = 0
    for group, walls in (("perimeter", L.PERIMETER_WALLS),
                         ("corridor", L.CORRIDOR_WALLS),
                         ("divider", L.DIVIDER_WALLS)):
        parts.append(f"    <!-- ---- {group} ---- -->")
        for xmin, ymin, xmax, ymax in walls:
            parts.append(_box_model(f"wall_{idx:03d}_{group}", xmin, ymin, xmax, ymax,
                                    L.WALL_HEIGHT, wall_color[group]))
            idx += 1

    parts.append("    <!-- ==================== 室内障碍物 ==================== -->")
    obstacle_colors = ["0.28 0.45 0.72 1", "0.80 0.45 0.18 1", "0.35 0.62 0.40 1",
                       "0.72 0.30 0.35 1", "0.55 0.42 0.70 1"]
    for i, ob in enumerate(L.OBSTACLES):
        color = obstacle_colors[i % len(obstacle_colors)]
        if ob["kind"] == "box":
            sx, sy, sz = ob["sx"], ob["sy"], ob["sz"]
            z = ob["sz"] / 2.0
            parts.append(f"""
    <!-- {ob['name']} -->
    <model name="{ob['name']}">
      <static>true</static>
      <pose>{ob['x']:.4f} {ob['y']:.4f} {z:.4f} 0 0 {ob['yaw']:.4f}</pose>
      <link name="body">
        <collision name="collision">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
{_material(color, ob['name'])}
        </visual>
      </link>
    </model>
""")
        else:  # cylinder
            r, h = ob["radius"], ob["height"]
            parts.append(f"""
    <!-- {ob['name']} -->
    <model name="{ob['name']}">
      <static>true</static>
      <pose>{ob['x']:.4f} {ob['y']:.4f} {h/2.0:.4f} 0 0 0</pose>
      <link name="body">
        <collision name="collision">
          <geometry><cylinder><radius>{r:.4f}</radius><length>{h:.4f}</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>{r:.4f}</radius><length>{h:.4f}</length></cylinder></geometry>
{_material(color, ob['name'])}
        </visual>
      </link>
    </model>
""")

    parts.append("  </world>\n</sdf>\n")
    path = os.path.join(SIM_DIR, "worlds", "patrol_complex.sdf")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(parts))
    return path


# =====================================================================  地图
def _world_to_pixel(x, y):
    """世界坐标 -> (col, row)，row 以 ymin 为 0（写入 PGM 时再翻转）。"""
    col = (x - L.MAP_XMIN) / L.MAP_RESOLUTION
    row = (y - L.MAP_YMIN) / L.MAP_RESOLUTION
    return col, row


def _raster_polygon(mask, corners):
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    c0 = max(0, int(math.floor((xmin - L.MAP_XMIN) / L.MAP_RESOLUTION)) - 1)
    c1 = min(mask.shape[1], int(math.ceil((xmax - L.MAP_XMIN) / L.MAP_RESOLUTION)) + 2)
    r0 = max(0, int(math.floor((ymin - L.MAP_YMIN) / L.MAP_RESOLUTION)) - 1)
    r1 = min(mask.shape[0], int(math.ceil((ymax - L.MAP_YMIN) / L.MAP_RESOLUTION)) + 2)
    if c1 <= c0 or r1 <= r0:
        return
    cols = np.arange(c0, c1) + 0.5
    rows = np.arange(r0, r1) + 0.5
    px = L.MAP_XMIN + cols * L.MAP_RESOLUTION          # (nc,)
    py = L.MAP_YMIN + rows * L.MAP_RESOLUTION          # (nr,)
    gx, gy = np.meshgrid(px, py)                       # (nr, nc)

    inside = np.zeros(gx.shape, dtype=bool)
    n = len(corners)
    for i in range(n):
        x1, y1 = corners[i]
        x2, y2 = corners[(i + 1) % n]
        cond = ((y1 > gy) != (y2 > gy))
        with np.errstate(divide="ignore", invalid="ignore"):
            xint = x1 + (gy - y1) * (x2 - x1) / (y2 - y1)
        inside ^= cond & (gx < xint)
    mask[r0:r1, c0:c1] |= inside


def _raster_circle(mask, cx, cy, radius):
    c0 = max(0, int((cx - radius - L.MAP_XMIN) / L.MAP_RESOLUTION) - 1)
    c1 = min(mask.shape[1], int((cx + radius - L.MAP_XMIN) / L.MAP_RESOLUTION) + 2)
    r0 = max(0, int((cy - radius - L.MAP_YMIN) / L.MAP_RESOLUTION) - 1)
    r1 = min(mask.shape[0], int((cy + radius - L.MAP_YMIN) / L.MAP_RESOLUTION) + 2)
    if c1 <= c0 or r1 <= r0:
        return
    cols = np.arange(c0, c1) + 0.5
    rows = np.arange(r0, r1) + 0.5
    gx = L.MAP_XMIN + cols * L.MAP_RESOLUTION
    gy = L.MAP_YMIN + rows * L.MAP_RESOLUTION
    gxx, gyy = np.meshgrid(gx, gy)
    mask[r0:r1, c0:c1] |= ((gxx - cx) ** 2 + (gyy - cy) ** 2) <= radius ** 2


def build_map():
    nx = int(round((L.MAP_XMAX - L.MAP_XMIN) / L.MAP_RESOLUTION))
    ny = int(round((L.MAP_YMAX - L.MAP_YMIN) / L.MAP_RESOLUTION))
    occupied = np.zeros((ny, nx), dtype=bool)

    for xmin, ymin, xmax, ymax in L.WALLS:
        _raster_polygon(occupied, [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)])

    for ob in L.OBSTACLES:
        if ob["kind"] == "box":
            hx, hy = ob["sx"] / 2.0, ob["sy"] / 2.0
            c, s = math.cos(ob["yaw"]), math.sin(ob["yaw"])
            corners = []
            for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)):
                corners.append((ob["x"] + c * dx - s * dy, ob["y"] + s * dx + c * dy))
            _raster_polygon(occupied, corners)
        else:
            _raster_circle(occupied, ob["x"], ob["y"], ob["radius"])

    # 膨胀 1 像素：把墙体从 15 cm (3 px) 补到 25 cm，防止栅格化漏光
    occupied = ndimage.binary_dilation(occupied, structure=np.ones((3, 3), dtype=bool))

    img = np.full((ny, nx), 254, dtype=np.uint8)
    img[occupied] = 0

    # 可通行性自检：欧氏距离场 + 腐蚀
    free = ~occupied
    dist = ndimage.distance_transform_edt(free) * L.MAP_RESOLUTION
    passable = dist >= ROBOT_INSCRIBED_RADIUS

    # ---------------- 写 PGM (row 0 = 图像顶部 = ymax) ----------------
    pgm = np.flipud(img)
    pgm_path = os.path.join(NAV_DIR, "maps", "patrol_complex.pgm")
    with open(pgm_path, "wb") as f:
        f.write(b"P5\n# patrol_world generated by build_complex_assets.py\n")
        f.write(f"{nx} {ny}\n255\n".encode())
        f.write(pgm.tobytes())

    yaml_path = os.path.join(NAV_DIR, "maps", "patrol_complex.yaml")
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(f"""image: patrol_complex.pgm
mode: trinary
resolution: {L.MAP_RESOLUTION}
origin: [{L.MAP_XMIN}, {L.MAP_YMIN}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
""")

    _write_preview(img, occupied, passable)
    return pgm_path, yaml_path, occupied, dist, passable, (nx, ny)


def _write_preview(img, occupied, passable):
    """生成 PNG 预览：白=自由，黑=障碍，灰=可通行但离墙太近，红十字=路径点。"""
    from PIL import Image, ImageDraw

    rgb = np.zeros((img.shape[0], img.shape[1], 3), dtype=np.uint8)
    rgb[..., :] = 245
    rgb[~passable & ~occupied] = (215, 215, 215)
    rgb[occupied] = (25, 25, 25)
    im = Image.fromarray(np.flipud(rgb)).resize(
        (img.shape[1] * 2, img.shape[0] * 2), Image.NEAREST)
    draw = ImageDraw.Draw(im)
    for i, wp in enumerate(L.PATROL_WAYPOINTS):
        cx, row = _world_to_pixel(wp["x"], wp["y"])
        px = cx * 2
        py = (img.shape[0] - row) * 2
        draw.ellipse([px - 5, py - 5, px + 5, py + 5], outline=(200, 0, 0), width=2)
        draw.text((px + 8, py - 6), f"{i+1}:{wp['name']}", fill=(150, 0, 0))
    out = os.path.join(NAV_DIR, "maps", "patrol_complex_preview.png")
    im.save(out)
    return out


# =====================================================================  自检
def _bfs(passable, start, goal):
    """8 邻域 BFS，返回路径长度 (m)，不可达返回 None。"""
    h, w = passable.shape
    sc, sr = _world_to_pixel(*start)
    gc, gr = _world_to_pixel(*goal)
    sc, sr, gc, gr = int(round(sc)), int(round(sr)), int(round(gc)), int(round(gr))
    if not (0 <= sr < h and 0 <= sc < w and 0 <= gr < h and 0 <= gc < w):
        return None
    if not passable[sr, sc] or not passable[gr, gc]:
        return None
    seen = np.zeros_like(passable, dtype=bool)
    seen[sr, sc] = True
    frontier = [(sr, sc)]
    steps = 0
    moves = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    while frontier:
        steps += 1
        nxt = []
        for r, c in frontier:
            for dr, dc in moves:
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w and passable[rr, cc] and not seen[rr, cc]:
                    if rr == gr and cc == gc:
                        return steps * L.MAP_RESOLUTION
                    seen[rr, cc] = True
                    nxt.append((rr, cc))
        frontier = nxt
    return None


def validate(dist, passable):
    ok = True
    print("\n[自检] 巡逻路径点间隙与可通行性：")
    for i, wp in enumerate(L.PATROL_WAYPOINTS):
        c, r = _world_to_pixel(wp["x"], wp["y"])
        c, r = int(round(c)), int(round(r))
        clearance = dist[r, c]
        reachable = passable[r, c]
        flag = "OK " if (clearance >= ROBOT_INSCRIBED_RADIUS and reachable) else "BAD"
        if flag == "BAD":
            ok = False
        print(f"  [{flag}] {i+1:2d} {wp['name']:<14s} clearance={clearance:.2f} m")

    print("\n[自检] 相邻路径点之间的可通行路径（腐蚀到内切半径后 BFS）：")
    n = len(L.PATROL_WAYPOINTS)
    for i in range(n):
        a = L.PATROL_WAYPOINTS[i]
        b = L.PATROL_WAYPOINTS[(i + 1) % n]
        length = _bfs(passable, (a["x"], a["y"]), (b["x"], b["y"]))
        if length is None:
            ok = False
            print(f"  [BAD] {a['name']} -> {b['name']}: 不可达")
        else:
            print(f"  [OK ] {a['name']:<14s} -> {b['name']:<14s} 路径长度 ≈ {length:.2f} m")
    return ok


def main():
    os.makedirs(os.path.join(NAV_DIR, "maps"), exist_ok=True)
    world_path = build_world()
    pgm_path, yaml_path, occupied, dist, passable, (nx, ny) = build_map()
    print(f"[OK] world : {world_path}")
    print(f"[OK] map   : {pgm_path}  ({nx} x {ny} @ {L.MAP_RESOLUTION} m, "
          f"origin=({L.MAP_XMIN}, {L.MAP_YMIN}))")
    print(f"[OK] yaml  : {yaml_path}")
    ok = validate(dist, passable)
    print("\n结论：" + ("场景与巡逻路线自检通过 ✔" if ok else "存在不可达/过窄的路径点 ✘"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
