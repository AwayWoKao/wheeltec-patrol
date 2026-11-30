"""把候选位姿画成字符地图，便于人工核对。"""
import math
import sys

sys.path.insert(0, '/home/gdut/ros2_ws/src/wheeltec_patrol')
from wheeltec_patrol.map_store import MapStore

MAP_DIR = '/home/gdut/ros2_ws/maps'
MAP_ID = 'my_map'
COLS = 96

MARKERS = {
    'U': (-3.358, -0.011),      # 用户设置的位置
    'A': (-4.094, 0.266),       # AMCL 最初收敛的位置
    '1': (0.79, 0.97),
    '2': (-18.21, -1.03),
    '3': (0.79, -0.03),
    '4': (1.79, 1.97),
    '5': (1.79, 2.97),
    '6': (-0.21, -0.03),
    '7': (-0.21, 1.97),
}


def main():
    store = MapStore(MAP_DIR)
    item = store.grid_item(MAP_ID)
    width, height = item['width'], item['height']
    res = item['resolution']
    ox, oy = item['origin'][0], item['origin'][1]
    pixels = item['pixels']
    maximum = item['maximum']
    negate = item['negate']
    occ_thresh = item['occupied_thresh']
    free_thresh = item['free_thresh']

    scale = max(1, width // COLS)
    rows = height // scale

    # 标记落到的字符格
    grid_marks = {}
    for key, (x, y) in MARKERS.items():
        col = int((x - ox) / res) // scale
        row = (height - 1 - int((y - oy) / res)) // scale
        if 0 <= col < COLS and 0 <= row < rows:
            grid_marks.setdefault((row, col), []).append(key)

    print('地图 %s  %d x %d 格  %.3fm/格' % (MAP_ID, width, height, res))
    print('x 范围 %.2f ~ %.2f   y 范围 %.2f ~ %.2f'
          % (ox, ox + width * res, oy, oy + height * res))
    print('字符: #=障碍 .=空地 ?=未知   数字/字母=候选位姿')
    print()
    for row in range(rows):
        line = []
        for col in range(COLS):
            mark = grid_marks.get((row, col))
            if mark:
                line.append(mark[0])
                continue
            r0, c0 = row * scale, col * scale
            value = pixels[r0 * width + c0]
            prob = (value / maximum) if negate else (1.0 - value / maximum)
            if prob >= occ_thresh:
                line.append('#')
            elif prob > free_thresh:
                line.append('?')
            else:
                line.append('.')
        print(''.join(line))
    print()
    print('候选位姿（地图坐标 x, y）:')
    for key in sorted(MARKERS):
        x, y = MARKERS[key]
        print('  %s: x=%8.2f  y=%8.2f' % (key, x, y))
    return 0


if __name__ == '__main__':
    sys.exit(main())
