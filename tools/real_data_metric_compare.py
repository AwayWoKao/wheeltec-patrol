"""在真实数据上比较不同统计量的分辨力：哪个能把候选簇分得最开。

背景：当前判据是"端点落在障碍 15 cm 内算一次命中"的二值投票。真实数据实测
第一名 0.85、第二名 0.76，只差 0.09。二值投票丢掉了"离墙多远"的连续性信息，
而这正是区分"正好贴合"和"勉强贴上"的关键。这里在真实扫描上逐个比较：

  * 中位距离（当前主指标，但被距离变换量化到 0.05 m 一格，区分度差）
  * 平均距离（对尾部敏感）
  * 不同容差下的命中率（5 / 10 / 15 cm）
  * 似然场打分 sum(exp(-d^2/(2 sigma^2)))，sigma 取几个档

评价标准：**真值簇与其余簇的分离度**（越大越好），以及真值簇是否排第一。
真值用人工标定的停车点（与几何无关）。
"""
import json
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / 'src' / 'wheeltec_patrol'))

from wheeltec_patrol.localization_check import MapGrid  # noqa: E402
from wheeltec_patrol.map_store import MapStore  # noqa: E402
from wheeltec_patrol.self_localization import (  # noqa: E402
    SelfLocalizationConfig, cloud_from_scan, make_scorer)

DATA = REPO_ROOT / 'real_data'
TRUTH = (11.574, 7.048, math.radians(-29.0))
SIGMAS = (0.05, 0.10, 0.20, 0.40)
TOLERANCES = (0.03, 0.05, 0.10, 0.15)

config = SelfLocalizationConfig(good_median_m=0.20, good_hit_ratio=0.70,
                                min_beams=40, max_range_m=10.0,
                                hit_tolerance_m=0.15)
scan = json.load(open(DATA / 'realscan.json'))['/scan']
grid = MapGrid(MapStore(str(DATA)).grid_item('my_map_20260922'))
scorer = make_scorer(grid, config)
distance = grid.distance_transform()
width = grid.width


def residuals(cloud, pose):
    """每个端点到最近障碍的距离（米）。"""
    x, y, yaw = pose
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    values = []
    for px, py in cloud:
        wx = x + px * cos_y - py * sin_y
        wy = y + px * sin_y + py * cos_y
        cell = grid.cell_of(wx, wy)
        if cell is None:
            continue
        values.append(distance[cell[0] * width + cell[1]])
    return values


def statistics(values):
    if not values:
        return None
    ordered = sorted(values)
    count = len(ordered)
    out = {
        'median': ordered[count // 2],
        'mean': sum(ordered) / count,
        'p90': ordered[min(count - 1, int(count * 0.9))],
        'used': count,
    }
    for tolerance in TOLERANCES:
        out['hit_%.2f' % tolerance] = (
            sum(1 for value in ordered if value <= tolerance) / float(count))
    for sigma in SIGMAS:
        out['like_%.2f' % sigma] = sum(
            math.exp(-(value ** 2) / (2.0 * sigma * sigma))
            for value in ordered) / count
    return out


def main():
    cloud = cloud_from_scan(
        scan['frames'][len(scan['frames']) // 2], scan['angle_min'],
        scan['angle_increment'], scan['range_min'], scan['range_max'],
        laser_dx=0.278, laser_dy=0.200, beam_step=4)
    candidates = scorer.search(cloud)
    # 关键：**每个候选都取它自己的局部最优**再比较统计量。
    # 拿人工停车点（本身可能偏几十厘米）去和"已精化到最优"的对手比是不公平的，
    # 上一版就是这么比错的：停车点每个指标都输给错误候选。
    rows = []
    truth_index = None
    for index, cluster in enumerate(candidates.clusters):
        top = cluster[0]
        is_truth = math.hypot(top.x - TRUTH[0], top.y - TRUTH[1]) < 1.5
        if is_truth and truth_index is None:
            truth_index = len(rows)
        rows.append(('候选#%d%s' % (index + 1, '(真值簇)' if is_truth else ''),
                     (top.x, top.y, top.yaw),
                     statistics(residuals(cloud, (top.x, top.y, top.yaw)))))
    # 人工停车点单独列一行作参照
    rows.append(('人工停车点(未精化)', TRUTH, statistics(residuals(cloud, TRUTH))))
    keys = (['median', 'mean', 'p90']
            + ['hit_%.2f' % t for t in TOLERANCES]
            + ['like_%.2f' % s for s in SIGMAS])
    print('=== 各候选在**自己的最优处**的统计量（真实数据）===')
    print('%-20s %s' % ('位姿', ' '.join('%9s' % key for key in keys)))
    for label, pose, stats in rows:
        print('%-20s %s' % (label,
                            ' '.join('%9.3f' % stats[key] for key in keys)))
    if truth_index is None:
        print('没找到真值簇')
        return 0
    print()
    print('=== 分离度：真值簇 vs 其余各簇 ===')
    truth_stats = rows[truth_index][2]
    for key in keys:
        lower_is_better = key in ('median', 'mean', 'p90')
        others = [stats[key] for i, (_, _, stats) in enumerate(rows)
                  if i != truth_index and '人工停车点' not in rows[i][0]]
        if not others:
            continue
        best_other = min(others) if lower_is_better else max(others)
        margin = (best_other - truth_stats[key] if lower_is_better
                  else truth_stats[key] - best_other)
        ratio = (best_other / truth_stats[key] if truth_stats[key] > 1e-9
                 else float('inf')) if lower_is_better else (
            truth_stats[key] / best_other if best_other > 1e-9 else float('inf'))
        flag = '  <== 方向正确' if margin > 0 else ''
        print('  %-10s 真值 %8.3f  最好对手 %8.3f  差 %+8.3f  倍数 %.2f%s'
              % (key, truth_stats[key], best_other, margin, ratio, flag))
    return 0


if __name__ == '__main__':
    sys.exit(main())
