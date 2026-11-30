"""合成激光预筛：这张地图的几何本身是否允许"候选位姿唯一"？

为什么先做这一步
----------------
"车能不能自己找到位置"取决于两件互相独立的事：

  1. **地图几何**是否允许唯一解 —— 结构性问题，与传感器无关
  2. **传感器噪声 / 遮挡 / 里程计误差**下判据还稳不稳 —— 只能靠真实数据回答

本脚本回答第 1 件。做法：在已知真值位姿上从地图射线投射得到"理想激光"，
再**调用生产同一个判据** `localization_check.evaluate_localization`
（端点到最近障碍的中位距离 + 命中率 + 图外比例，见该函数文档）粗搜全图，
看有多少个位姿能被判为 good、它们空间上是一个点还是一簇一簇的。

合成数据是**无噪声上界**：没有遮挡、没有人/料车、没有里程计误差、没有角度
裁剪造成的盲区。所以：

  * 合成下就已经并列  ->  该地图必须靠动作消歧，真实数据只会更差（结论可靠）
  * 合成下唯一        ->  只是**必要**条件，真实数据仍可能失败（结论不可外推）

脚本同时对比两种视场，用来量化"为什么必须转圈"：

  * 单帧 180 度：本车驱动裁掉 90~270 度后的真实能力
  * 整圈 360 度：原地转一圈、多帧拼接后的信息量

两个坑（第一版踩过，已修）
--------------------------
1. **证据量必须可比**：落在图外的端点会被丢弃，只按"中位距离最小"排序时，
   一个把大部分点丢掉的垃圾位姿反而能拿高分（实测第一名只用了 20/38 个点）。
   所以这里用生产的完整判据（含 min_beams、hit_ratio、off_ratio）。
2. **角度累加不要用浮点**：`angle += step` 会让最后一项落在 π-ε 而不是 π，
   于是 ±π 变成两个重复候选。这里用整数下标算角度。

不依赖 ROS，本地即可运行：

    python tools/pose_ambiguity_probe.py
    python tools/pose_ambiguity_probe.py --poses 20 --grid-step 0.5
"""
import argparse
import math
import random
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / 'src' / 'wheeltec_patrol'))

from wheeltec_patrol.localization_check import (  # noqa: E402
    DEFAULT_GOOD_HIT_RATIO, DEFAULT_GOOD_MEDIAN_M, VERDICT_GOOD, MapGrid,
    evaluate_localization)
from wheeltec_patrol.map_store import MapStore  # noqa: E402

# base_footprint -> laser 的实测偏移（与 tools/sweep_analysis.py 保持一致）
LASER_DX, LASER_DY = 0.278, 0.200

# 打分口径与生产一致：每 4 条光束取 1 条。
# 注意：生产 MIN_BEAMS=40 是对 2000 线雷达下采样后的 500 个点说的，而合成扫描
# 只有 45（180 度）/ 90（360 度）个点，直接照搬会把绝大多数位姿误判成"证据不足"。
# 所以探针用自己的阈值，默认 20，作用在同样下采样的点集上，两个条件口径一致。
BEAM_STEP = 4
DEFAULT_MIN_BEAMS = 20
DEFAULT_ROBOT_RADIUS_M = 0.22


class Caster(object):
    """在 MapGrid 上做射线投射，并用**生产判据**给任意候选位姿打分。"""

    def __init__(self, grid, max_range=12.0, march=0.05,
                 robot_radius_m=DEFAULT_ROBOT_RADIUS_M):
        self.grid = grid
        self.distance = grid.distance_transform()
        self.occupied = grid.occupied_mask()
        self.width = grid.width
        self.height = grid.height
        self.resolution = grid.resolution
        self.origin_x = grid.origin[0]
        self.origin_y = grid.origin[1]
        self.inv_res = 1.0 / grid.resolution
        self.max_range = float(max_range)
        self.march = float(march)
        self.clearance_cells = max(0, int(round(robot_radius_m / grid.resolution)))

    # ---------- 栅格 ----------

    def _cell(self, x, y):
        """世界坐标 -> 一维栅格下标；出界返回 -1（内联版 cell_of，避免逐点三角函数）。"""
        col = int((x - self.origin_x) * self.inv_res)
        if not 0 <= col < self.width:
            return -1
        row = self.height - 1 - int((y - self.origin_y) * self.inv_res)
        if not 0 <= row < self.height:
            return -1
        return row * self.width + col

    def pose_clear(self, x, y):
        """位姿是否离障碍足够远（生产的硬判据：落在障碍里一定是错的）。"""
        cell = self._cell(x, y)
        if cell < 0:
            return False
        return not self.grid.occupied_within(cell // self.width,
                                             cell % self.width,
                                             self.clearance_cells)

    # ---------- 激光 ----------

    def cast(self, pose, fov_deg, beams):
        """从位姿 (x,y,yaw) 投射，返回机体坐标系下的端点云。

        光束方位角按激光坐标系（与 base_footprint 平行、仅平移偏移）给出，
        与 sweep_analysis.build_cloud 的约定一致。无回波的光束直接丢弃，
        与真实激光的 inf 等效。
        """
        x, y, yaw = pose
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        lx = x + LASER_DX * cos_y - LASER_DY * sin_y
        ly = y + LASER_DX * sin_y + LASER_DY * cos_y
        fov = math.radians(fov_deg)
        cloud = []
        for index in range(0, beams, BEAM_STEP):
            bearing = -fov / 2.0 + fov * index / float(beams)
            dir_x = math.cos(yaw + bearing)
            dir_y = math.sin(yaw + bearing)
            hit = None
            distance = 0.0
            while distance <= self.max_range:
                distance += self.march
                cell = self._cell(lx + dir_x * distance, ly + dir_y * distance)
                if cell < 0:
                    break
                if self.occupied[cell]:
                    hit = distance
                    break
            if hit is None:
                continue
            cloud.append((LASER_DX + hit * math.cos(bearing),
                          LASER_DY + hit * math.sin(bearing)))
        return cloud

    def evaluate(self, cloud, pose, min_beams):
        """把机体点云按候选位姿投到地图，交给生产判据给出结论。"""
        x, y, yaw = pose
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        endpoints = [(x + bx * cos_y - by * sin_y, y + bx * sin_y + by * cos_y)
                     for bx, by in cloud]
        return evaluate_localization(
            self.grid, endpoints, self.pose_clear(x, y), min_beams=min_beams)


def angle_grid(step_deg):
    """用整数下标生成角度，避免浮点累加让 ±π 变成两个重复候选。"""
    count = max(1, int(round(360.0 / step_deg)))
    step = 2.0 * math.pi / count
    return [-math.pi + index * step for index in range(count)]


def free_poses(caster, count, min_beams, clearance_cells=8, seed=20260922):
    """随机取有净空的自由位姿作为"真值"，要求合成激光有效光束足够多。"""
    grid = caster.grid
    random.seed(seed)
    poses = []
    attempts = 0
    while len(poses) < count and attempts < count * 400:
        attempts += 1
        col = random.randrange(grid.width)
        row = random.randrange(grid.height)
        if grid.occupied_within(row, col, clearance_cells):
            continue
        x = grid.origin[0] + (col + 0.5) * grid.resolution
        y = grid.origin[1] + (grid.height - 1 - row + 0.5) * grid.resolution
        yaw = random.uniform(-math.pi, math.pi)
        if len(caster.cast((x, y, yaw), 180.0, 180)) < min_beams:
            continue
        poses.append((x, y, yaw))
    return poses


def coarse_search(caster, cloud, grid_step, angles, min_beams):
    """全图粗搜：返回所有判据有效的候选 [(median, x, y, yaw, result), ...]。"""
    grid = caster.grid
    candidates = []
    height_m = grid.height * grid.resolution
    width_m = grid.width * grid.resolution
    y = 0.5
    while y < height_m:
        x = 0.5
        while x < width_m:
            wx = grid.origin[0] + x
            wy = grid.origin[1] + y
            if caster.pose_clear(wx, wy):
                for angle in angles:
                    result = caster.evaluate(cloud, (wx, wy, angle), min_beams)
                    median = result.get('median_distance_m')
                    if median is not None:
                        candidates.append((median, wx, wy, angle, result))
            x += grid_step
        y += grid_step
    candidates.sort(key=lambda item: item[0])
    return candidates


def cluster(items, link_m):
    """按空间单链接聚簇；items 为 [(x, y, ...)]，返回 [[item, ...], ...]。"""
    clusters = []
    for item in items:
        placed = False
        for group in clusters:
            if any(math.hypot(item[1] - other[1], item[2] - other[2]) <= link_m
                   for other in group):
                group.append(item)
                placed = True
                break
        if not placed:
            clusters.append([item])
    merged = True
    while merged:
        merged = False
        for i in range(len(clusters)):
            for j in range(i + 1, len(clusters)):
                if any(math.hypot(a[1] - b[1], a[2] - b[2]) <= link_m
                       for a in clusters[i] for b in clusters[j]):
                    clusters[i].extend(clusters[j])
                    del clusters[j]
                    merged = True
                    break
            if merged:
                break
    clusters.sort(key=lambda group: min(entry[0] for entry in group))
    return clusters


def analyse_pose(caster, truth, fov_deg, beams, args, angles):
    """对一个真值位姿做完整体检，返回结果字典。"""
    cloud = caster.cast(truth, fov_deg, beams)
    if len(cloud) < args.min_beams:
        return None
    truth_result = caster.evaluate(cloud, truth, args.min_beams)
    candidates = coarse_search(caster, cloud, args.grid_step, angles, args.min_beams)
    if not candidates:
        return None
    good = [item for item in candidates if item[4]['verdict'] == VERDICT_GOOD]
    groups = cluster(good, args.link_m)
    truth_group = None
    for index, group in enumerate(groups):
        if any(math.hypot(item[1] - truth[0], item[2] - truth[1]) <= args.link_m
               for item in group):
            truth_group = index
            break
    second_gap_m = None
    if len(groups) >= 2:
        second_gap_m = math.hypot(groups[0][0][1] - groups[1][0][1],
                                  groups[0][0][2] - groups[1][0][2])
    return {
        'truth': truth,
        'truth_result': truth_result,
        'candidates': candidates,
        'good_count': len(good),
        'groups': groups,
        'truth_group': truth_group,
        'unique': len(groups) == 1 and truth_group == 0,
        'second_gap_m': second_gap_m,
    }


def null_test(caster, truth, fov_deg, beams, samples, args):
    """零假设检验：把真值点云随机乱放，量出判据的**假阳性率**。

    这是整个预筛里最重要的一个数：判据认不认得对答案不难（真值必然满分），
    难的是它会不会在别处也喊 good。全图粗搜每评估一个位姿就是一次这样的抽样，
    所以 假阳性率 × 搜索点数 = 每次搜索会冒出多少个假候选。
    """
    grid = caster.grid
    cloud = caster.cast(truth, fov_deg, beams)
    total_points = len(cloud)
    results = []
    random.seed(args.null_seed)
    tried = 0
    while len(results) < samples and tried < samples * 40:
        tried += 1
        col = random.randrange(grid.width)
        row = random.randrange(grid.height)
        if grid.occupied_within(row, col, 4):
            continue
        x = grid.origin[0] + (col + 0.5) * grid.resolution
        y = grid.origin[1] + (grid.height - 1 - row + 0.5) * grid.resolution
        angle = random.uniform(-math.pi, math.pi)
        result = caster.evaluate(cloud, (x, y, angle), args.min_beams)
        if result.get('median_distance_m') is None:
            continue
        results.append(result)
    if not results:
        return None
    medians = sorted(item['median_distance_m'] for item in results)
    hits = sorted(item['hit_ratio'] for item in results)

    def percentile(values, fraction):
        return values[min(len(values) - 1, int(fraction * len(values)))]

    def false_positive(cap):
        count = 0
        for item in results:
            if (item['median_distance_m'] <= args.good_median_m
                    and item['hit_ratio'] >= args.good_hit_ratio
                    and item['off_map'] / float(total_points) <= cap):
                count += 1
        return count / float(len(results)) * 100.0

    return {
        'points': total_points,
        'samples': len(results),
        'median_p50': percentile(medians, 0.5),
        'median_p10': percentile(medians, 0.1),
        'hit_p50': percentile(hits, 0.5),
        'false_positive_caps': [(cap, false_positive(cap))
                                for cap in args.off_map_caps],
    }


def print_null_report(label, report, args):
    if report is None:
        print('  %s：样本不足，跳过' % label)
        return
    print('  %s：端点 %d 个，随机位姿样本 %d 个'
          % (label, report['points'], report['samples']))
    print('    中位距离 p10=%.3f p50=%.3f（越小越像对上了）'
          % (report['median_p10'], report['median_p50']))
    print('    命中率   p50=%.2f' % report['hit_p50'])
    for cap, rate in report['false_positive_caps']:
        print('    图外比例 <= %.2f 时误判为 good 的比例 = %.3f%%'
              % (cap, rate))


def print_pose_report(result, args):
    truth = result['truth']
    truth_result = result['truth_result']
    best = result['candidates'][0]
    truth_median = truth_result.get('median_distance_m')
    truth_hit = truth_result.get('hit_ratio')
    print('  真值 (%7.2f, %7.2f, %6.1f 度)  判定=%s  中位=%s  命中率=%s'
          % (truth[0], truth[1], math.degrees(truth[2]),
             truth_result['verdict'],
             '%.3f' % truth_median if truth_median is not None else 'None',
             '%.2f' % truth_hit if truth_hit is not None else 'None'))
    print('  全图最优 (%7.2f, %7.2f, %6.1f 度)  判定=%s  中位=%.3f  命中率=%.2f  图外=%.0f%%'
          % (best[1], best[2], math.degrees(best[3]), best[4]['verdict'],
             best[0], best[4]['hit_ratio'], best[4]['off_map'] / max(1, best[4]['considered']) * 100))
    print('  判为 good 的候选 %d 个，聚成 %d 簇：'
          % (result['good_count'], len(result['groups'])))
    for index, group in enumerate(result['groups'][:5]):
        top = group[0]
        mark = ' <-- 真值所在簇' if index == result['truth_group'] else ''
        print('    #%d 中位=%.3f  x=%7.2f y=%7.2f yaw=%6.1f 度  簇内 %d 个%s'
              % (index + 1, top[0], top[1], top[2], math.degrees(top[3]),
                 len(group), mark))
    if result['second_gap_m'] is not None:
        print('  第 1 / 第 2 簇相距 %.2f m' % result['second_gap_m'])
    if not result['groups']:
        print('    （没有任何位姿达到 good —— 判据过于严格或合成激光量程不足）')
    print('  判定：%s' % ('唯一解 ✓' if result['unique']
                        else '并列 -> 必须动作消歧'))


def main():
    parser = argparse.ArgumentParser(
        description='合成激光预筛：地图几何是否允许候选位姿唯一')
    parser.add_argument('--maps-dir', default=str(REPO_ROOT / 'maps'))
    parser.add_argument('--map-id', default='my_map')
    parser.add_argument('--poses', type=int, default=8,
                        help='随机真值位姿个数（另加一个已知实测位姿）')
    parser.add_argument('--grid-step', type=float, default=1.0,
                        help='粗搜位置步长（米）')
    parser.add_argument('--angle-step', type=float, default=30.0,
                        help='粗搜角度步长（度）')
    parser.add_argument('--max-range', type=float, default=12.0,
                        help='合成激光最大量程（米）')
    parser.add_argument('--link-m', type=float, default=1.5,
                        help='候选聚类的单链接距离（米）')
    parser.add_argument('--min-beams', type=int, default=DEFAULT_MIN_BEAMS,
                        help='有效端点下限（探针口径，见文件头说明）')
    parser.add_argument('--robot-radius', type=float, default=DEFAULT_ROBOT_RADIUS_M,
                        help='硬判据用的车身半径（米），与生产一致')
    parser.add_argument('--null-test', type=int, default=0,
                        help='零假设检验的随机位姿样本数（0 = 跳过；建议 2000）')
    parser.add_argument('--null-seed', type=int, default=11)
    parser.add_argument('--off-map-caps', type=float, nargs='+',
                        default=[0.40, 0.25, 0.15, 0.10],
                        help='要对比的"图外端点比例"上限（生产默认 0.40）')
    parser.add_argument('--good-median-m', type=float, default=DEFAULT_GOOD_MEDIAN_M)
    parser.add_argument('--good-hit-ratio', type=float, default=DEFAULT_GOOD_HIT_RATIO)
    args = parser.parse_args()

    store = MapStore(args.maps_dir)
    grid = MapGrid(store.grid_item(args.map_id))
    caster = Caster(grid, max_range=args.max_range,
                    robot_radius_m=args.robot_radius)
    print('地图 %s  %dx%d  分辨率 %.3f m  原点 %s'
          % (args.map_id, grid.width, grid.height, grid.resolution, grid.origin))
    print('范围 x∈[%.2f, %.2f]  y∈[%.2f, %.2f]  硬判据半径 %.2f m'
          % (grid.origin[0], grid.origin[0] + grid.width * grid.resolution,
             grid.origin[1], grid.origin[1] + grid.height * grid.resolution,
             args.robot_radius))

    # 已知实测位姿：9/18 那次实验里用户设置的位姿（见 sweep_analysis.py）
    known = [(-3.358, -0.011, math.radians(177.4))]
    truths = known + free_poses(caster, args.poses, args.min_beams)
    angles = angle_grid(args.angle_step)
    print('测试位姿 %d 个（含 1 个已知实测位姿）；角度步长 %.0f 度 -> %d 个朝向'
          % (len(truths), args.angle_step, len(angles)))

    conditions = [('单帧 180 度', 180.0, 180), ('整圈 360 度', 360.0, 360)]
    summary = {}
    for label, fov, beams in conditions:
        print()
        print('=' * 70)
        print('条件：%s（每 %d 条取 1，量程 %.0f m，粗搜 %.1f m / %.0f 度）'
              % (label, BEAM_STEP, args.max_range, args.grid_step, args.angle_step))
        print('=' * 70)
        results = []
        for index, truth in enumerate(truths):
            result = analyse_pose(caster, truth, fov, beams, args, angles)
            if result is None:
                print('  位姿 #%d 有效光束不足，跳过' % (index + 1))
                continue
            results.append(result)
            print()
            print('--- 位姿 #%d%s ---' % (index + 1,
                                          '（已知实测位姿）' if index == 0 else ''))
            print_pose_report(result, args)
        unique = sum(1 for item in results if item['unique'])
        true_in_best = sum(1 for item in results if item['truth_group'] == 0)
        summary[label] = (unique, true_in_best, len(results))
        print()
        print('小结：%d/%d 个位姿判为唯一解；%d/%d 个位姿的最优簇就是真值所在簇'
              % (unique, len(results), true_in_best, len(results)))

    print()
    print('=' * 70)
    print('零假设检验（判据的假阳性率 —— 决定"唯一解"能不能成立）')
    print('=' * 70)
    if args.null_test <= 0:
        print('  未启用。用 --null-test 2000 运行；这是本工具最有信息量的一项。')
    else:
        for label, fov, beams in conditions:
            report = null_test(caster, truths[0], fov, beams, args.null_test, args)
            print_null_report(label, report, args)
        print()
        print('  怎么读：假阳性率 × 一次全图搜索评估的位姿数 = 每次搜索会冒出多少个假候选。')
        print('  例：粗搜 1.0m/30 度 在本图上约 1765 个位姿，0.15% 即每次约 3 个假 good。')

    print()
    print('=' * 70)
    print('总览')
    print('=' * 70)
    print('%-14s %-14s %-16s' % ('条件', '唯一解', '最优簇命中真值'))
    for label, (unique, hit, total) in summary.items():
        print('%-14s %-14s %-16s'
              % (label, '%d/%d' % (unique, total), '%d/%d' % (hit, total)))
    print()
    print('提醒：合成数据无噪声、无遮挡、无视场盲区，是**上界**。')
    print('"唯一解"只说明地图几何允许唯一，不能外推到真实传感器；')
    print('"并列"则说明该地图在真实数据上必然需要旋转/平移消歧。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
