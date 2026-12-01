#!/usr/bin/env bash
# Source ROS and the built workspace before running. Requires an X desktop.
set -euo pipefail
record_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export SHOWCASE_COLLISION_DEVICE=${SHOWCASE_COLLISION_DEVICE:-cuda}
export SHOWCASE_CAPTURE_DIR=${SHOWCASE_CAPTURE_DIR:-/tmp/planner-avoidance-gpu}
mkdir -p "$SHOWCASE_CAPTURE_DIR"
export ROS_DOMAIN_ID=${SHOWCASE_ROS_DOMAIN:-127}
export ROS_LOG_DIR="$SHOWCASE_CAPTURE_DIR"/ros
record_display=${SHOWCASE_DISPLAY:-:98}
Xephyr "$record_display" -screen 1280x720 -ac -noreset -nolisten tcp > "$SHOWCASE_CAPTURE_DIR"/display.log 2>&1 &
record_x_pid=$!
export DISPLAY=$record_display
ros2 launch roscon_planner demo.launch.py rviz:=false collision_device:="$SHOWCASE_COLLISION_DEVICE" mdn_device:=cpu \
  initial_joints:="[-0.8,0.0,0.0,0.0,0.0,0.0]" \
  environment_file:="$record_dir/avoidance_environment.yaml" > "$SHOWCASE_CAPTURE_DIR"/node.log 2>&1 &
record_ros_pid=$!
cleanup() {
  kill -INT "$record_ros_pid" "${record_rviz_pid:-$record_ros_pid}" 2>/dev/null || true
  kill "$record_x_pid" 2>/dev/null || true
}
trap cleanup EXIT
sleep 3
rviz2 -d "$record_dir/avoidance.rviz" > "$SHOWCASE_CAPTURE_DIR"/rviz.log 2>&1 &
record_rviz_pid=$!
sleep 3
/usr/bin/python3 "$record_dir/capture_avoidance.py"
/usr/bin/python3 "$record_dir/render_avoidance.py"
