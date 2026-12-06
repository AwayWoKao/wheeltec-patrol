#!/usr/bin/env python3
"""分析巡逻轨迹安全性：穿墙检查 / 离障碍最近距离 / 速度 / 覆盖率，并画出轨迹图。

用法：
    python3 src/s300_nav/tools/analyze_patrol_trajectory.py \
        /tmp/patrol_run_traj.csv /tmp/patrol_trajectory.png

依赖：numpy、scipy、Pillow（仿真环境里已装）。
退出码：0 = 安全；1 = 没有数据；2 = 发现穿墙 / 离障碍过近 / 越界。
"""
import argparse
import os

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

ROBOT_INSCRIBED = 0.30      # 机器人内切半径 (0.80 × 0.60)


def load_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    idx, fields = 0, []
    while len(fields) < 4:
        if data[idx:idx + 1] == b'#':
            while data[idx:idx + 1] not in (b'\n', b''):
                idx += 1
            continue
        if data[idx:idx + 1].isspace():
            idx += 1
            continue
        start = idx
        while data[idx:idx + 1] and not data[idx:idx + 1].isspace():
            idx += 1
        fields.append(data[start:idx].decode())
    idx += 1
    width, height = int(fields[1]), int(fields[2])
    arr = np.frombuffer(data[idx:idx + width * height], dtype=np.uint8)
    return np.flipud(arr.reshape(height, width)), width, height


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('traj_csv')
    ap.add_argument('out_png', nargs='?', default='/tmp/patrol_trajectory.png')
    ap.add_argument('--map', default=None, help='地图 pgm（默认用包内 maps/patrol_world.pgm）')
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--origin', type=float, nargs=2, default=(-10.0, -7.0))
    args = ap.parse_args()

    map_path = args.map
    if map_path is None:
        map_path = os.path.join(os.path.dirname(os.path.dirname(
            os.path.abspath(__file__))), 'maps', 'patrol_world.pgm')
    res, (ox, oy) = args.resolution, args.origin

    img, w, h = load_pgm(map_path)
    occupied = img < 50
    dist = ndimage.distance_transform_edt(~occupied) * res

    pts = []
    with open(args.traj_csv) as f:
        next(f, None)
        for line in f:
            try:
                t, x, y, yaw = (float(v) for v in line.strip().split(','))
            except ValueError:
                continue
            pts.append((t, x, y, yaw))
    if not pts:
        print('NO TRAJECTORY DATA')
        return 1

    def to_px(x, y):
        return int(round((x - ox) / res - 0.5)), int(round((y - oy) / res - 0.5))

    collisions, too_close, offmap = [], [], []
    for t, x, y, _ in pts:
        c, r = to_px(x, y)
        if not (0 <= r < h and 0 <= c < w):
            offmap.append((t, x, y))
        elif occupied[r, c]:
            collisions.append((t, x, y))
        elif dist[r, c] < ROBOT_INSCRIBED:
            too_close.append((t, x, y, dist[r, c]))

    steps = [np.hypot(pts[i][1] - pts[i - 1][1], pts[i][2] - pts[i - 1][2])
             for i in range(1, len(pts))]
    dts = [pts[i][0] - pts[i - 1][0] for i in range(1, len(pts))]
    speeds = [d / dt for d, dt in zip(steps, dts) if dt > 1e-6]
    path_len = float(np.sum(steps))
    cells = {(int((x - ox) // 1.0), int((y - oy) // 1.0)) for _, x, y, _ in pts}

    print(f'轨迹点: {len(pts)}   时长: {pts[-1][0]:.1f}s')
    print(f'路径总长: {path_len:.2f} m')
    if speeds:
        print(f'速度: 平均 {np.mean(speeds):.2f} m/s, 最大 {np.max(speeds):.2f} m/s')
    print(f'穿墙点: {len(collisions)}')
    print(f'离障碍 < {ROBOT_INSCRIBED} m 的点: {len(too_close)}')
    if too_close:
        worst = min(too_close, key=lambda p: p[3])
        print(f'  最近距离 {worst[3]:.3f} m @ t={worst[0]:.1f}s ({worst[1]:.2f}, {worst[2]:.2f})')
    print(f'越界点: {len(offmap)}')
    print(f'覆盖 1m×1m 网格数: {len(cells)}')

    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[~occupied] = (245, 245, 245)
    rgb[occupied] = (30, 30, 30)
    im = Image.fromarray(np.flipud(rgb)).resize((w * 2, h * 2), Image.NEAREST)
    draw = ImageDraw.Draw(im)
    px = [((x - ox) / res) * 2 for _, x, y, _ in pts]
    py = [(h - ((y - oy) / res)) * 2 for _, x, y, _ in pts]
    if len(px) > 1:
        draw.line(list(zip(px, py)), fill=(0, 120, 255), width=3)
    draw.ellipse([px[0] - 6, py[0] - 6, px[0] + 6, py[0] + 6], fill=(0, 180, 0))
    draw.ellipse([px[-1] - 6, py[-1] - 6, px[-1] + 6, py[-1] + 6], fill=(200, 0, 0))
    im.save(args.out_png)
    print(f'轨迹图: {args.out_png}')

    ok = not collisions and not offmap and not too_close
    print('SAFETY: ' + ('PASS' if ok else 'CHECK'))
    return 0 if ok else 2


if __name__ == '__main__':
    raise SystemExit(main())
