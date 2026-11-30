import math, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class Probe(Node):
    def __init__(self):
        super().__init__('scan_probe')
        self.msg = None
        self.create_subscription(LaserScan, '/scan_filtered', self.cb, 10)

    def cb(self, msg):
        if self.msg is None:
            self.msg = msg


rclpy.init()
node = Probe()
deadline = time.time() + 20
while node.msg is None and time.time() < deadline:
    rclpy.spin_once(node, timeout_sec=0.5)
m = node.msg
if m is None:
    print('没有收到 /scan_filtered')
else:
    finite = [i for i, r in enumerate(m.ranges)
              if math.isfinite(r) and r >= m.range_min and r < m.range_max]
    print('frame_id          = %s' % m.header.frame_id)
    print('angle_min         = %.4f rad (%.2f deg)' % (m.angle_min, math.degrees(m.angle_min)))
    print('angle_max         = %.4f rad (%.2f deg)' % (m.angle_max, math.degrees(m.angle_max)))
    print('angle_increment   = %.6f rad (%.4f deg)' % (m.angle_increment, math.degrees(m.angle_increment)))
    print('光束总数           = %d' % len(m.ranges))
    print('range_min/max     = %.3f / %.3f' % (m.range_min, m.range_max))
    print('声明视场角         = %.1f deg' % math.degrees(m.angle_max - m.angle_min))
    print('有效回波数         = %d (%.1f%%)' % (len(finite), 100.0 * len(finite) / max(1, len(m.ranges))))
    if finite:
        angles = [m.angle_min + i * m.angle_increment for i in finite]
        print('有效角度范围       = %.2f deg ... %.2f deg' % (math.degrees(min(angles)), math.degrees(max(angles))))
        sectors = set()
        for a in angles:
            sectors.add(int((a % (2 * math.pi)) / (2 * math.pi) * 36) % 36)
        print('扇区覆盖           = %d/36  ->  实测覆盖 %.0f deg' % (len(sectors), len(sectors) * 10))
        ranges_used = [m.ranges[i] for i in finite]
        print('距离 min/max       = %.2f / %.2f m' % (min(ranges_used), max(ranges_used)))
rclpy.shutdown()
