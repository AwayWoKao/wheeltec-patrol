"""真实数据判据体检：用已知停车点当参考，量判据在真实数据上的真实分辨力。

真值来源：是车上保存的路线里的人工标点（停车点 3 = 11.574, 7.048, -29.0 度），
与几何无关，因此可以当独立参考。

回答三个问题：
  1. 真实数据下，**正确位姿自己的分数**是多少？（合成数据里恒为 0.000 / 1.00）
  2. 正确位姿所在簇是不是第一名？**领先幅度**多大？
  3. 有多少个候选"和正确位姿一样好"？—— 这个数才是"要不要探索"的依据。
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
# 人工标定的停车点（独立于几何的真值参考）
TRUTH = (11.574, 7.048, math.radians(-29.0))

config = SelfLocalizationConfig(
    good_median_m=0.20, good_hit_ratio=0.70, min_beams=40,
    max_range_m=10.0, hit_tolerance_m=0.15)

scan = json.load(open(DATA / 'realscan.json'))['/scan']
grid = MapGrid(MapStore(str(DATA)).grid_item('my_map_20260922'))
scorer = make_scorer(grid, config)


def cloud_of(index):
    return cloud_from_scan(scan['frames'][index], scan['angle_min'],
                           scan['angle_increment'], scan['range_min'],
                           scan['range_max'], laser_dx=0.278, laser_dy=0.200,
                           beam_step=4)


print('=== 1. 正确位姿（人工停车点）在真实数据上的分数 ===')
pose = TRUTH
medians, hits, useds = [], [], []
for index in range(0, len(scan['frames']), 3):
    cloud = cloud_of(index)
    result = scorer.evaluate(cloud, pose)
    median = result.get('median_distance_m')
    if median is None:
        continue
    medians.append(median)
    hits.append(result['hit_ratio'])
    useds.append(result['in_map'] / max(1, result['considered']))
    print('  帧 %2d: 中位=%.3f 命中=%.2f 端点利用=%.2f 判定=%s'
          % (index, median, result['hit_ratio'],
             result['in_map'] / max(1, result['considered']), result['verdict']))
if medians:
    print('  汇总: 中位 %.3f~%.3f，命中 %.2f~%.2f，端点利用 %.2f~%.2f'
          % (min(medians), max(medians), min(hits), max(hits),
             min(useds), max(useds)))
    print('  ← 合成数据里这里恒为 0.000 / 1.00，真实数据不是')

print()
print('=== 2. 全图搜索：正确位姿落在哪个簇、领先多少 ===')
cloud = cloud_of(len(scan['frames']) // 2)
candidates = scorer.search(cloud)
truth_cluster = None
for index, cluster in enumerate(candidates.clusters):
    top = cluster[0]
    if math.hypot(top.x - TRUTH[0], top.y - TRUTH[1]) < 1.5:
        truth_cluster = index
        break
print('  簇数 %d，候选数 %d' % (len(candidates.clusters), len(candidates.hypotheses)))
print('  正确位姿所在簇: %s' % ('第 %d 名' % (truth_cluster + 1) if truth_cluster is not None else '没被找到'))
for index, cluster in enumerate(candidates.clusters[:8]):
    top = cluster[0]
    mark = ' <== 真值所在簇' if index == truth_cluster else ''
    print('    #%d (%7.2f,%7.2f,%6.1f°) 中位=%.3f 命中=%.2f 成员=%d%s'
          % (index + 1, top.x, top.y, math.degrees(top.yaw),
             top.median_m, top.hit_ratio, len(cluster), mark))
if truth_cluster is not None and candidates.clusters:
    best_hit = candidates.clusters[0][0].hit_ratio
    truth_hit = candidates.clusters[truth_cluster][0].hit_ratio
    print('  第一名命中 %.2f，真值簇命中 %.2f，差 %.2f' % (best_hit, truth_hit, best_hit - truth_hit))

print()
print('=== 3. 有多少候选"和真值一样好"（这才是要不要探索的依据）===')
if truth_cluster is not None:
    truth_hit = candidates.clusters[truth_cluster][0].hit_ratio
    for band in (0.02, 0.05, 0.10):
        peers = [cluster for cluster in candidates.clusters
                 if cluster[0].hit_ratio >= truth_hit - band]
        print('  命中率不低于真值 - %.2f 的簇数: %d' % (band, len(peers)))
    print('  真值簇命中 %.2f；要唯一确定，判据必须能把其余 %d 个簇排除掉'
          % (truth_hit, len(candidates.clusters) - 1))
