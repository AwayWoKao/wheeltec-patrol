"""用独立度量裁决：beluga 全局定位失败是"图真歧义"还是"管线/约定有问题"。

背景：beluga（2.1.1，均匀 SE(2) 全局初始化）在真实地图+真实扫描上收敛到
(5.18, 8.16, 165.1°)，而真值是 (11.574, 7.048, -29°)——偏 6.5 m、朝向差约 168°，
且粒子散布收敛得很自信（sd_xy 9 cm）。可疑点是那个 ~168°≈180° 的朝向误差：
它既可能是这张图的真实对称歧义，也可能是验证程序里扫描方位角约定偏了 180°。

本脚本用**与 beluga 无关**的独立度量（距离变换残差：中位/均值/多容差命中率/
似然场）回答三件事：

  1. 真值位姿本身在这套度量下好不好（能否被"看见"）；
  2. beluga 选出的错误位姿在同一尺子上是好是坏——若它也好甚至更好，说明
     **图确实歧义**（beluga 的失败不是程序问题）；若它明显更差，说明
     beluga 的传感器模型/配置/输入约定有问题；
  3. 把扫描方位角整体旋转 0/90/180/270° 后，真值位姿的分数如何变化——
     若 180° 明显更好，就是**方位角约定**问题（整份 beluga 结果作废）。

所有数字都来自真实数据；不掺合成。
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
# beluga 在真实数据上给出的答案（best-scoring particle / cluster mode）
BELUGA_BEST = (5.1802, 8.1591, math.radians(165.1093))
BELUGA_CLUSTER = (5.1213, 8.1528, math.radians(173.0027))
LASER_DX, LASER_DY = 0.278, 0.200
TOLERANCES = (0.03, 0.05, 0.10, 0.15)
SIGMAS = (0.05, 0.10, 0.20, 0.40)

config = SelfLocalizationConfig(good_median_m=0.20, good_hit_ratio=0.70,
                               min_beams=40, max_range_m=10.0,
                               hit_tolerance_m=0.15)
scan = json.load(open(DATA / 'realscan.json'))['/scan']
grid = MapGrid(MapStore(str(DATA)).grid_item('my_map_20260922'))
scorer = make_scorer(grid, config)
distance = grid.distance_transform()
WIDTH = grid.width
MID = len(scan['frames']) // 2


def make_cloud(yaw_offset_deg=0.0, beam_step=4):
    """从真实扫描建点云；yaw_offset 用来检验方位角约定。"""
    frame = scan['frames'][MID]
    cloud = cloud_from_scan(
        frame, scan['angle_min'], scan['angle_increment'],
        scan['range_min'], scan['range_max'],
        laser_dx=LASER_DX, laser_dy=LASER_DY, beam_step=beam_step)
    if yaw_offset_deg:
        angle = math.radians(yaw_offset_deg)
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        cloud = [(px * cos_a - py * sin_a, px * sin_a + py * cos_a)
                 for px, py in cloud]
    return cloud


def residuals(cloud, pose):
    x, y, yaw = pose
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    out = []
    for px, py in cloud:
        wx = x + px * cos_y - py * sin_y
        wy = y + px * sin_y + py * cos_y
        cell = grid.cell_of(wx, wy)
        if cell is None:
            continue
        out.append(distance[cell[0] * WIDTH + cell[1]])
    return out


def statistics(values):
    if not values:
        return None
    ordered = sorted(values)
    count = len(ordered)
    out = {
        'used': count,
        'median': ordered[count // 2],
        'mean': sum(ordered) / count,
        'p90': ordered[min(count - 1, int(count * 0.9))],
    }
    for tolerance in TOLERANCES:
        out['hit_%.2f' % tolerance] = (
            sum(1 for v in ordered if v <= tolerance) / float(count))
    for sigma in SIGMAS:
        out['like_%.2f' % sigma] = sum(
            math.exp(-(v ** 2) / (2.0 * sigma * sigma))
            for v in ordered) / float(count)
    return out


def refine(cloud, pose, span_m=1.0, span_deg=12.0, steps=9):
    """在给定位姿附近找局部最优（按中位距离，再按命中率）。"""
    best, best_key = pose, None
    for i in range(steps):
        dx = -span_m + 2 * span_m * i / (steps - 1)
        for j in range(steps):
            dy = -span_m + 2 * span_m * j / (steps - 1)
            for k in range(steps):
                dyaw = math.radians(-span_deg + 2 * span_deg * k / (steps - 1))
                candidate = (pose[0] + dx, pose[1] + dy, pose[2] + dyaw)
                stats = statistics(residuals(cloud, candidate))
                if stats is None:
                    continue
                key = (stats['median'], -stats['hit_0.05'])
                if best_key is None or key < best_key:
                    best_key, best = key, candidate
    return best


def show(label, pose, stats):
    print('  %-26s (%7.3f,%7.3f,%8.2f°)  med %.3f  mean %.3f  hit@.05 %.3f  '
          'hit@.15 %.3f  like.10 %.3f  used %d'
          % (label, pose[0], pose[1], math.degrees(pose[2]), stats['median'],
             stats['mean'], stats['hit_0.05'], stats['hit_0.15'],
             stats['like_0.10'], stats['used']))


def main():
    cloud = make_cloud()
    print('=== 真实数据：帧 %d/%d，beam_step=4，端点 %d 个 ==='
          % (MID, len(scan['frames']), len(cloud)))
    print()
    print('--- A. 三个位姿在同一把尺子上 ---')
    truth_stats = statistics(residuals(cloud, TRUTH))
    beluga_best_stats = statistics(residuals(cloud, BELUGA_BEST))
    beluga_cluster_stats = statistics(residuals(cloud, BELUGA_CLUSTER))
    show('真值（人工停车点）', TRUTH, truth_stats)
    show('beluga best particle', BELUGA_BEST, beluga_best_stats)
    show('beluga cluster mode', BELUGA_CLUSTER, beluga_cluster_stats)

    print()
    print('--- B. 各自精化到局部最优后再比（避免"人工点偏几十厘米"的不公平）---')
    truth_ref = refine(cloud, TRUTH)
    beluga_ref = refine(cloud, BELUGA_BEST)
    truth_ref_stats = statistics(residuals(cloud, truth_ref))
    beluga_ref_stats = statistics(residuals(cloud, beluga_ref))
    show('真值→局部最优', truth_ref, truth_ref_stats)
    show('beluga→局部最优', beluga_ref, beluga_ref_stats)
    d_truth_beluga = math.hypot(truth_ref[0] - beluga_ref[0],
                                truth_ref[1] - beluga_ref[1])
    print('  两个局部最优相距 %.3f m，朝向差 %.1f°'
          % (d_truth_beluga,
             abs(math.degrees(truth_ref[2] - beluga_ref[2]))))

    print()
    print('--- C. 方位角约定检验：把扫描整体旋转后，真值位姿的分数 ---')
    for offset in (0, 90, 180, 270):
        stats = statistics(residuals(make_cloud(offset), TRUTH))
        print('  旋转 %3d°: med %.3f  hit@.05 %.3f  hit@.15 %.3f  like.10 %.3f'
              % (offset, stats['median'], stats['hit_0.05'],
                 stats['hit_0.15'], stats['like_0.10']))

    print()
    print('--- D. 独立搜索：真值在候选里排第几，beluga 的答案排第几 ---')
    candidates = scorer.search(cloud)
    clusters = candidates.clusters
    print('  候选簇数 %d' % len(clusters))
    truth_rank = beluga_rank = None
    for index, cluster in enumerate(clusters):
        top = cluster[0]
        d_truth = math.hypot(top.x - TRUTH[0], top.y - TRUTH[1])
        d_beluga = math.hypot(top.x - BELUGA_BEST[0], top.y - BELUGA_BEST[1])
        stats = statistics(residuals(cloud, (top.x, top.y, top.yaw)))
        tag = ''
        if d_truth < 1.5 and truth_rank is None:
            truth_rank, tag = index + 1, '  <== 真值簇'
        if d_beluga < 1.5 and beluga_rank is None:
            beluga_rank, tag = index + 1, '  <== beluga 的答案'
        if index < 10 or tag:
            print('   #%-2d (%7.3f,%7.3f,%8.2f°) med %.3f hit@.05 %.3f%s'
                  % (index + 1, top.x, top.y, math.degrees(top.yaw),
                     stats['median'], stats['hit_0.05'], tag))
    print('  真值簇排名: %s    beluga 答案所在簇排名: %s'
          % (truth_rank, beluga_rank))

    print()
    print('=== 结论依据（不代替判断，只给数字）===')
    print('  真值 med %.3f vs beluga med %.3f  → %s'
          % (truth_ref_stats['median'], beluga_ref_stats['median'],
             '真值更好' if truth_ref_stats['median'] < beluga_ref_stats['median']
             else 'beluga 的答案更好（说明图有歧义）'))
    print('  真值 hit@.05 %.3f vs beluga hit@.05 %.3f  → %s'
          % (truth_ref_stats['hit_0.05'], beluga_ref_stats['hit_0.05'],
             '真值更好' if truth_ref_stats['hit_0.05'] > beluga_ref_stats['hit_0.05']
             else 'beluga 的答案更好（说明图有歧义）'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
