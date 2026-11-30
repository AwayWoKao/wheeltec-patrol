"""探索式重定位的**可行性测量**：走一段到底能不能把并列候选消掉、要走多远。

为什么先测再写
--------------
"让车自己走一走找位置"听起来合理，但要先回答三个定量问题，否则写出来的东西
可能永远不收敛：

  1. 走一段之后，错误的候选能不能被**观测证伪**？（能证伪才有意义）
  2. **要走多远**？如果需要的距离超过允许上限（本项目定为 5 m），这条路就不通。
  3. "挑方向走"比"径直往前走"到底好多少？（决定要不要实现目标点选择）

测量方法（全部离线，不动车、不依赖 ROS）
----------------------------------------
以合成激光模拟真值位姿，然后：

  1. 初始全图搜索 -> 得到 K 个候选簇（必须包含真值，否则记为"搜索失败"）
  2. 模拟运动：转向某个方位角 beta、再直行 d 米，每 0.5 m 采一帧
  3. 每个候选按**实测里程计**外推（所有候选经历同样的运动量）
  4. 用新观测在候选的当前位置上套**验收判据**：不达标即被证伪、淘汰
  5. 记录"只剩一个候选（且就是真值）"所需的行驶距离

两种策略对比：

  * `straight`：径直沿当前朝向往前（最省事，扫地机式的"走一段看看"）
  * `smart`：枚举可行方位，用地图前向仿真挑"各候选预测差异最大"的方向
    （即 next-best-view / 信息增益的工程化版本）

用法：

    python tools/relocalization_exploration_probe.py --map my_map
    python tools/relocalization_exploration_probe.py --synthetic-corridor
"""
import argparse
import math
import random
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / 'src' / 'wheeltec_patrol'))

from wheeltec_patrol.localization_check import MapGrid  # noqa: E402
from wheeltec_patrol.map_store import MapStore  # noqa: E402
from wheeltec_patrol.self_localization import (  # noqa: E402
    SelfLocalizationConfig, backend_name, make_scorer, rank_key, simulate_cloud)


def compose(pose, dyaw, distance):
    """把机体运动量（先转 dyaw，再沿新朝向走 distance）作用到位姿上。"""
    x, y, yaw = pose
    new_yaw = yaw + dyaw
    return (x + distance * math.cos(new_yaw),
            y + distance * math.sin(new_yaw),
            new_yaw)


def segment_clear(grid, pose, bearing, distance, margin_m, step_m=0.25):
    """检查"从 pose 起沿 bearing 走 distance"这条直线是否可行（留有安全余量）。"""
    cells = max(2, int(round(margin_m / grid.resolution)))
    x, y, _yaw = pose
    travelled = 0.0
    while travelled <= distance + 1e-9:
        px = x + travelled * math.cos(bearing)
        py = y + travelled * math.sin(bearing)
        cell = grid.cell_of(px, py)
        if cell is None:
            return False
        if grid.occupied_within(cell[0], cell[1], cells):
            return False
        travelled += step_m
    return True


def free_poses(grid, config, count, seed=909):
    """在真实地图上挑几个有净空的自由位姿当真值。"""
    random.seed(seed)
    poses = []
    attempts = 0
    while len(poses) < count and attempts < count * 3000:
        attempts += 1
        col = random.randrange(grid.width)
        row = random.randrange(grid.height)
        if grid.occupied_within(row, col, 8):
            continue
        x = grid.origin[0] + (col + 0.5) * grid.resolution
        y = grid.origin[1] + (grid.height - 1 - row + 0.5) * grid.resolution
        yaw = random.uniform(-math.pi, math.pi)
        if len(simulate_cloud(grid, (x, y, yaw), config)) < config.min_beams:
            continue
        poses.append((x, y, yaw))
    return poses


def predicted_discrimination(scorer, hypotheses, bearing, distance, config):
    """预测"转到 bearing 再走 distance"之后，各候选之间还能不能互相解释。

    做法：让每个候选按同样的运动量动一下，用地图投射出"该假设下应该看到什么"，
    再拿这片点云到别的候选位置上打分。交叉中位距离越大越能区分。
    只用于比较方向，所以用稀疏一点的仿真（省时间）。
    """
    moved = [compose(item, bearing - item[2], distance) for item in hypotheses]
    clouds = [simulate_cloud(scorer.grid, pose, config, beams=45)
              for pose in moved]
    worst = None
    for index, cloud in enumerate(clouds):
        for other_index, other in enumerate(moved):
            if index == other_index:
                continue
            result = scorer.evaluate(cloud, other)
            median = result.get('median_distance_m')
            if median is None:
                median = config.min_discrimination_m * 10.0
            if worst is None or median < worst:
                worst = median
    return worst


def angle_diff(a, b):
    delta = (a - b) % (2.0 * math.pi)
    if delta > math.pi:
        delta -= 2.0 * math.pi
    return delta


def feasible_bearings(grid, pose, bearings, distance, clearance_m):
    return [item for item in bearings
            if segment_clear(grid, pose, item, distance, clearance_m)]


def choose_bearing(scorer, poses, config, args, policy):
    """挑一个可行方位。

    * `naive`：挑离当前朝向最近的可行方位 —— 相当于"往前走一段看看"，
      扫地机式的朴素做法，不带任何关于候选的推理。
    * `smart`：在所有可行方位里挑"各候选预测差异最大"的那个（next-best-view）。

    注意：两种策略都只在**可行**方位里挑。定位错误时 map->odom 不可信，
    不能用 Nav2 的全局规划去"走到目标点"，只能靠局部信息就地选一个能走的
    方向 —— 这正是实测里 `straight` 走 1.5 m 就被长廊立柱挡住的原因。
    """
    step = math.radians(args.bearing_step)
    bearings = [-math.pi + step * index
                for index in range(int(round(2.0 * math.pi / step)))]
    ok = feasible_bearings(scorer.grid, poses[0], bearings, args.segment_m,
                           args.clearance_m)
    if not ok:
        return None
    if policy == 'naive':
        heading = poses[0][2]
        return min(ok, key=lambda item: abs(angle_diff(item, heading)))
    best = None
    for bearing in ok:
        gap = predicted_discrimination(scorer, poses, bearing,
                                       args.probe_distance, config)
        if gap is None:
            continue
        if best is None or gap > best[1]:
            best = (bearing, gap)
    return None if best is None else best[0]


def prune(scorer, scan, alive, args):
    """按**相对比较**淘汰候选（MCL 式），而不是套静态验收线。

    实测教训一：验收判据（命中率 >= 0.95、中位 <= 0.12 m）是为"静止时接受一个
    位姿"设计的。车一动，远端 6~8 m 处的 2~3 度朝向误差就会让端点位移超过
    0.15 m 容差，于是**连真值的假设都会被证伪**。跟踪阶段比的是"谁解释得更好"，
    所以只淘汰明显不如最优的候选；最后再用验收判据把关。

    实测教训二（更重要）：**"证据不足"必须既不判决也不淘汰**。空旷处一帧可能
    只有十几个回波，这时所有候选都算不出分数；早期版本把它们一起丢掉，于是
    连真值都被杀掉了（表现为"走 0.5 m 后所有候选都不在"）。要区分两种情况：

      * 这一帧整体回波太少 -> 谁都不淘汰，交给上层"转一下再看"
      * 这一帧回波够多，但某个候选把它们投到地图外 -> 这才是**针对它**的证据
    """
    min_beams = args.min_beams
    scored = []
    unjudged = []
    for item in alive:
        result = scorer.evaluate(scan, item['pose'])
        total = result.get('considered', 0)
        if total < min_beams:
            unjudged.append(item)          # 整帧没信息量
            continue
        if result.get('in_map', 0) < min_beams:
            continue                       # 这片点云在这个假设下几乎全在图外 -> 证伪
        hypothesis = scorer.hypothesis(scan, item['pose'], result)
        if hypothesis is None:
            unjudged.append(item)
            continue
        scored.append((hypothesis, item))
    if not scored:
        return list(alive)
    best = min(scored, key=lambda entry: rank_key(entry[0].median_m,
                                                  entry[0].hit_ratio))[0]
    kept = []
    for hypothesis, item in scored:
        if (hypothesis.median_m <= best.median_m + args.prune_median_m
                and hypothesis.hit_ratio >= best.hit_ratio - args.prune_hit):
            item['last'] = hypothesis
            kept.append(item)
    kept.extend(unjudged)
    return kept


def verify(scorer, scan, pose, config):
    """剩下唯一候选时：先局部精化，再用验收判据确认（这才是可交付的位姿）。"""
    best = scorer._local_best(scan, pose, *config.correlation_refine)
    if best is None:
        return None
    hypothesis = scorer.hypothesis(scan, best[1], best[2])
    if hypothesis is None or not scorer.evidence_ok(hypothesis):
        return None
    return best[1]


def track(grid, truth, config, scorer, args, policy):
    """模拟一次探索过程，返回结果字典。

    PoseHypothesis 是不可变的，所以这里用"假设 + 它当前的位姿"的平行结构：
    每个候选是一个平行世界，按同样的实测运动量各自外推。
    """
    cloud = simulate_cloud(grid, truth, config)
    if len(cloud) < config.min_beams:
        return {'status': 'no_scan'}
    candidates = scorer.search(cloud)
    alive = [{'hyp': item, 'pose': (item.x, item.y, item.yaw)}
             for item in (cluster[0] for cluster in candidates.clusters)]
    initial = len(alive)
    clusters = len(candidates.clusters)
    if initial < 1:
        return {'status': 'no_candidates'}
    # 真值是否在初始候选里，本身就是一个要测的指标（搜索召回）。
    # 但"探索能不能消歧"是另一个独立问题，所以真值缺失时**显式注入**真值假设，
    # 否则测不了"要走多远才能把错误的候选淘汰掉"。
    injected = False
    if not any(math.hypot(item['pose'][0] - truth[0],
                          item['pose'][1] - truth[1]) < 0.5 for item in alive):
        injected = True
        alive.append({'hyp': None, 'pose': (truth[0], truth[1], truth[2])})
    travelled = 0.0
    truth_pose = truth
    log = []
    while travelled < args.max_distance - 1e-9 and len(alive) > 1:
        bearing = choose_bearing(scorer, [item['pose'] for item in alive],
                                 config, args, policy)
        if bearing is None:
            return {'status': 'blocked', 'travelled': travelled,
                    'survivors': len(alive), 'log': log,
                    'hypotheses': initial, 'clusters': clusters,
                    'injected': injected}
        for item in alive:
            item['pose'] = compose(item['pose'], angle_diff(bearing, item['pose'][2]),
                                   args.segment_m)
        truth_pose = compose(truth_pose, angle_diff(bearing, truth_pose[2]),
                             args.segment_m)
        travelled += args.segment_m
        scan = simulate_cloud(grid, truth_pose, config)
        alive = prune(scorer, scan, alive, args)
        log.append((round(travelled, 2), len(alive)))
        if not alive:
            return {'status': 'all_pruned', 'travelled': travelled, 'log': log,
                    'hypotheses': initial, 'clusters': clusters,
                    'injected': injected}
        if len(alive) == 1:
            break
    if len(alive) == 1:
        pose = verify(scorer, simulate_cloud(grid, truth_pose, config),
                      alive[0]['pose'], config)
        if pose is None:
            return {'status': 'single_unverified', 'travelled': travelled,
                    'log': log, 'hypotheses': initial, 'clusters': clusters,
                    'injected': injected}
        return {'status': 'resolved', 'travelled': travelled,
                'correct': math.hypot(pose[0] - truth_pose[0],
                                      pose[1] - truth_pose[1]) < 0.5,
                'log': log, 'hypotheses': initial, 'clusters': clusters,
                'injected': injected}
    return {'status': 'unresolved', 'travelled': travelled,
            'survivors': len(alive), 'log': log,
            'hypotheses': initial, 'clusters': clusters,
            'injected': injected}


def corridor_grid(resolution=0.05, length_m=24.0, width_m=5.0):
    """周期长廊：每 4 m 一根同样的立柱 —— 存在精确的平移对称解。"""
    cols = int(round(length_m / resolution))
    rows = int(round(width_m / resolution))
    pixels = [255] * (cols * rows)

    def fill(x_m, y_m, w_m, h_m):
        col0 = int(round(x_m / resolution))
        row0 = int(round(y_m / resolution))
        for col in range(col0, col0 + int(round(w_m / resolution))):
            for index in range(row0, row0 + int(round(h_m / resolution))):
                row = rows - 1 - index
                if 0 <= row < rows and 0 <= col < cols:
                    pixels[row * cols + col] = 0

    fill(0.0, 0.0, length_m, resolution)
    fill(0.0, width_m - resolution, length_m, resolution)
    fill(0.0, 0.0, resolution, width_m)
    fill(length_m - resolution, 0.0, resolution, width_m)
    for x in (10.0, 14.0, 18.0):
        fill(x, 2.3, 0.4, 0.4)
    return MapGrid({
        'id': 'corridor', 'width': cols, 'height': rows,
        'resolution': resolution, 'origin': [0.0, 0.0, 0.0], 'maximum': 255,
        'negate': 0, 'pixels': bytes(pixels),
        'occupied_thresh': 0.65, 'free_thresh': 0.196,
    })


def report(label, results):
    print()
    print('=== %s ===' % label)
    resolved = [item for item in results if item['status'] == 'resolved']
    correct = [item for item in resolved if item.get('correct')]
    print('  位姿 %d 个：%d 个在预算内收敛到唯一候选，其中 %d 个收敛到正确答案'
          % (len(results), len(resolved), len(correct)))
    for item in results:
        tag = '（真值搜索没给出，已注入）' if item.get('injected') else ''
        if item['status'] == 'resolved':
            print('    ✓ 走了 %.1f m 后唯一，答案%s（初始 %d 个候选 / %d 簇）%s；轨迹 %s'
                  % (item['travelled'], '正确' if item['correct'] else '**错误**',
                     item['hypotheses'], item['clusters'], tag, item['log']))
        elif item['status'] == 'unresolved':
            print('    ✗ 走满 %.1f m 仍有 %d 个候选活着%s；轨迹 %s'
                  % (item['travelled'], item['survivors'], tag, item['log']))
        elif item['status'] == 'single_unverified':
            print('    ✗ 走了 %.1f m 只剩一个候选，但**通不过验收判据**（不敢交付）%s；轨迹 %s'
                  % (item['travelled'], tag, item['log']))
        elif item['status'] == 'all_pruned':
            print('    ✗ 走了 %.1f m 后所有候选都不在了（含真值）——判据/建模有问题%s；轨迹 %s'
                  % (item['travelled'], tag, item['log']))
        elif item['status'] == 'blocked':
            print('    ✗ 走了 %.1f m 后没有任何可行方位（剩 %d 个候选）%s'
                  % (item['travelled'], item['survivors'], tag))
        elif item['status'] == 'all_dead':
            print('    ✗ 走了 %.1f m 后**所有候选都被证伪**（含真值）——判据太严或运动建模有误'
                  % item['travelled'])
        else:
            print('    ✗ %s' % item['status'])
    return len(correct), len(results)


def main():
    parser = argparse.ArgumentParser(description='探索式重定位可行性测量')
    parser.add_argument('--maps-dir', default=str(REPO_ROOT / 'maps'))
    parser.add_argument('--map', default='my_map')
    parser.add_argument('--poses', type=int, default=4)
    parser.add_argument('--max-distance', type=float, default=5.0,
                        help='探索距离上限（米）——本项目定为 5 m')
    parser.add_argument('--segment', type=float, default=0.5,
                        help='每段行驶距离（米）')
    parser.add_argument('--bearing-step', type=float, default=15.0,
                        help='smart 策略枚举方位的步长（度）')
    parser.add_argument('--probe-distance', type=float, default=1.5,
                        help='预估区分度时假设走多远（米）')
    parser.add_argument('--clearance', type=float, default=0.30,
                        help='可行路径检查用的净空余量（米）')
    parser.add_argument('--prune-median', type=float, default=0.15,
                        help='剪枝：中位距离比最优差多少米以内仍保留')
    parser.add_argument('--prune-hit', type=float, default=0.20,
                        help='剪枝：命中率比最优低多少以内仍保留')
    parser.add_argument('--synthetic-corridor', action='store_true')
    parser.add_argument('--good-hit-ratio', type=float, default=0.95,
                        help='合成数据的命中率门槛（生产 0.60 是对含噪真机标定的）')
    args = parser.parse_args()
    args.segment_m = args.segment
    args.clearance_m = args.clearance
    args.prune_median_m = args.prune_median
    args.prune_hit = args.prune_hit

    config = SelfLocalizationConfig(
        good_hit_ratio=args.good_hit_ratio,
        min_beams=20,
        max_range_m=8.0,
        sim_beams=180,
        total_timeout_s=600.0,
    )
    args.min_beams = config.min_beams
    print('搜索后端 = %s；探索上限 %.1f m，每段 %.1f m'
          % (backend_name(), args.max_distance, args.segment))

    if args.synthetic_corridor:
        grid = corridor_grid()
        truths = [(12.0, 2.5, 0.0), (8.0, 2.5, 0.0)]
        label = '合成周期长廊（存在精确平移对称解）'
    else:
        store = MapStore(args.maps_dir)
        grid = MapGrid(store.grid_item(args.map))
        truths = [(-3.358, -0.011, math.radians(177.4))]
        truths += free_poses(grid, config, args.poses)
        label = '真实地图 %s' % args.map
    print('地图 %dx%d 分辨率 %.3f；测试位姿 %d 个'
          % (grid.width, grid.height, grid.resolution, len(truths)))

    scorer = make_scorer(grid, config)
    for policy in ('naive', 'smart'):
        results = []
        for truth in truths:
            results.append(track(grid, truth, config, scorer, args, policy))
        report('%s —— 策略：%s' % (label, policy), results)
    return 0


if __name__ == '__main__':
    sys.exit(main())
