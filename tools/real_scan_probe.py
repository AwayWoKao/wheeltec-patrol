"""真实激光数据探针：采一帧（或几帧）真机扫描，量出真实几何与噪声。

为什么要它
----------
离线验证一直用的是"从地图射线投射"的合成激光，那套数据里正确位姿必然满分
（自证循环），所以必须在真机上量出：

  * 消息**声明**的视场角 vs **实测**有回波的角度覆盖（本车驱动裁掉 90~270 度）
  * 有效回波数、量程分布、有多少 inf
  * 与合成模型（45 个端点 / 180 度 / 8 m）的差距

同时把完整帧存成 JSON，供 Windows 侧离线分析（那里有地图与搜索器）。

用法（在车上）：
    python3 tools/real_scan_probe.py --frames 30 --save /tmp/realscan.json
"""
import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

TOPICS = ('/scan', '/scan_filtered')


class ScanProbe(Node):
    def __init__(self, topics=TOPICS, window=3.0):
        super().__init__('real_scan_probe')
        self.frames = {name: [] for name in topics}
        self.stamps = {name: [] for name in topics}
        self.window = window
        for name in topics:
            self.create_subscription(
                LaserScan, name,
                lambda msg, key=name: self._on_scan(key, msg), 10)

    def _on_scan(self, key, msg):
        now = time.monotonic()
        self.stamps[key].append(now)
        # 只留最近 window 秒的帧，避免占内存
        while self.stamps[key] and now - self.stamps[key][0] > self.window:
            self.stamps[key].pop(0)
            self.frames[key].pop(0)
        self.frames[key].append(msg)

    def rate(self, key):
        stamps = self.stamps[key]
        if len(stamps) < 2:
            return None
        span = stamps[-1] - stamps[0]
        return (len(stamps) - 1) / span if span > 0 else None


def describe(msg):
    """一帧扫描的几何与回波统计。"""
    ranges = list(msg.ranges)
    total = len(ranges)
    step = msg.angle_increment
    declared_fov = math.degrees(step * total)
    counts = [0] * 36
    valid = 0
    values = []
    invalid_spans = []
    span_start = None
    for index, value in enumerate(ranges):
        good = False
        if value is not None:
            try:
                value = float(value)
            except (TypeError, ValueError):
                value = None
            if value is not None and math.isfinite(value) and \
                    msg.range_min <= value < msg.range_max:
                good = True
        angle = msg.angle_min + index * step
        if good:
            valid += 1
            values.append(value)
            slot = int((angle % (2.0 * math.pi)) / (2.0 * math.pi) * 36) % 36
            counts[slot] += 1
            # 一段连续无效到此结束
            if span_start is not None:
                invalid_spans.append((span_start, index - 1))
                span_start = None
        elif span_start is None:
            span_start = index
    if span_start is not None:
        invalid_spans.append((span_start, total - 1))
    values.sort()
    # 只报告够长的连续无效段（真正"被裁掉"的区域应该是长段）
    long_spans = []
    for first, last in invalid_spans:
        length = last - first + 1
        if length < total * 0.05:
            continue
        a0 = msg.angle_min + first * step
        a1 = msg.angle_min + last * step
        long_spans.append({
            'beams': length,
            'from_deg': round(math.degrees(a0), 1),
            'to_deg': round(math.degrees(a1), 1),
            'span_deg': round(math.degrees(a1 - a0), 1),
        })
    long_spans.sort(key=lambda item: -item['beams'])
    stats = {
        'beams': total,
        'angle_min_deg': round(math.degrees(msg.angle_min), 1),
        'angle_max_deg': round(math.degrees(msg.angle_max), 1),
        'angle_increment_deg': round(math.degrees(step), 4),
        'declared_fov_deg': round(declared_fov, 1),
        'range_min': msg.range_min,
        'range_max': msg.range_max,
        'valid': valid,
        'valid_ratio': round(valid / total, 3) if total else 0.0,
        'covered_sectors': sum(1 for count in counts if count),
        'covered_deg': sum(1 for count in counts if count) * 10,
        'min_range_m': round(values[0], 3) if values else None,
        'median_range_m': round(values[len(values) // 2], 3) if values else None,
        'max_range_m': round(values[-1], 3) if values else None,
        'frame_id': msg.header.frame_id,
        'longest_invalid_spans': long_spans[:3],
    }
    return stats, counts, ranges


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=30,
                        help='每个话题等多少帧')
    parser.add_argument('--save', default='',
                        help='把帧存成 JSON 的路径（供离线分析）')
    parser.add_argument('--window', type=float, default=3.0,
                        help='保存最近多少秒的帧')
    args = parser.parse_args()

    rclpy.init()
    node = ScanProbe(window=args.window)
    deadline = time.time() + 60
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        ready = all(len(node.frames[name]) >= args.frames for name in TOPICS)
        if ready:
            break
    print('=== 真实激光几何 ===')
    payload = {}
    for name in TOPICS:
        frames = node.frames[name]
        if not frames:
            print('%s：没有数据' % name)
            continue
        rate = node.rate(name)
        stats, counts, ranges = describe(frames[-1])
        print('--- %s（%d 帧，约 %s Hz）---'
              % (name, len(frames),
                 '%.2f' % rate if rate else '未知'))
        for key in ('beams', 'frame_id', 'angle_min_deg', 'angle_max_deg',
                    'angle_increment_deg', 'declared_fov_deg',
                    'range_min', 'range_max', 'valid', 'valid_ratio',
                    'covered_sectors', 'covered_deg',
                    'min_range_m', 'median_range_m', 'max_range_m'):
            print('    %-22s %s' % (key, stats[key]))
        flag_pattern = ''.join('#' if count else '.' for count in counts)
        print('    扇区有无回波            %s' % flag_pattern)
        print('    扇区回波数(每格10度)    %s' % ' '.join(
            '%d' % count for count in counts))
        for span in stats['longest_invalid_spans']:
            print('    连续无回波段: %d 条  %s 度 ~ %s 度（%.1f 度）'
                  % (span['beams'], span['from_deg'], span['to_deg'],
                     span['span_deg']))
        payload[name] = {
            'stats': stats,
            'sectors': counts,
            'frames': [list(frame.ranges) for frame in frames],
            'angle_min': frames[-1].angle_min,
            'angle_increment': frames[-1].angle_increment,
            'range_min': frames[-1].range_min,
            'range_max': frames[-1].range_max,
            'frame_id': frames[-1].header.frame_id,
        }
    if args.save and payload:
        with open(args.save, 'w') as handle:
            json.dump(payload, handle)
        print('已保存到 %s' % args.save)
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
