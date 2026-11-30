#!/bin/bash
set -a; source ~/.config/wheeltec_patrol.env; set +a
H="Authorization: Bearer $WHEELTEC_PATROL_WEB_TOKEN"
J='Content-Type: application/json'
B=http://127.0.0.1:8080

show() {
  curl -s -H "$H" $B/api/localization | python3 -c "
import sys, json
d = json.load(sys.stdin)['localization']
print('    判定=%s  中位=%.3f  命中率=%.2f  覆盖=%.0f 度'
      % (d['verdict'], d.get('median_distance_m') or -1, d.get('hit_ratio') or 0,
         (d.get('scan') or {}).get('covered_deg', 0)))
"
}

echo '=== 设定前 ==='
show

echo
echo '=== 设置初始位姿到最优候选点 x=-4.21 y=1.97 yaw=30度 ==='
curl -s -X POST -H "$H" -H "$J" \
  -d '{"x":-4.21,"y":1.97,"yaw":0.5236}' $B/api/localization/initial-pose \
  | python3 -c "import sys,json; d=json.load(sys.stdin); print('   ', d.get('status'), '-', d.get('message'))"

for step in 3 4 5 6; do
  sleep $step
  echo
  echo "=== 再等 $step 秒后 ==="
  show
done

echo
echo '=== 最终 TF 上的位姿 ==='
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
timeout 10 ros2 run tf2_ros tf2_echo map base_footprint 2>&1 | grep -A2 'Translation' | head -3
echo
echo -n '=== 最近 3 分钟欠压次数: '
journalctl -k --since '-3 min' --no-pager 2>/dev/null | grep -ci undervoltage
