#!/bin/bash
# nav_goal.sh X Y [YAW]
X=$1; Y=$2; YAW=${3:-0.0}
[ -z "$X" ] && { echo '用法: nav_goal.sh X Y [YAW]'; exit 1; }
QZ=$(python3 -c "import math;print(math.sin($YAW/2))")
QW=$(python3 -c "import math;print(math.cos($YAW/2))")
echo "目标: ($X, $Y) yaw=$YAW"
exec ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: map}, pose: {position: {x: $X, y: $Y, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: $QZ, w: $QW}}}}" --feedback
