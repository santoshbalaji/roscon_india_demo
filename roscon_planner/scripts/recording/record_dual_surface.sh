#!/usr/bin/env bash
# Run from a sourced ROS 2 workspace with an X desktop.
set -euo pipefail
record_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export SHOWCASE_COLLISION_DEVICE=${SHOWCASE_COLLISION_DEVICE:-cuda}
export SHOWCASE_CAPTURE_DIR=${SHOWCASE_CAPTURE_DIR:-/tmp/dual-surface-gpu}
mkdir -p "$SHOWCASE_CAPTURE_DIR"
export ROS_DOMAIN_ID=${SHOWCASE_ROS_DOMAIN:-131}
export ROS_LOG_DIR="$SHOWCASE_CAPTURE_DIR"/ros
record_display=${SHOWCASE_DISPLAY:-:104}
/usr/bin/python3 "$record_dir/prepare_dual_surface.py"
Xephyr "$record_display" -screen 1280x720 -ac -noreset -nolisten tcp > "$SHOWCASE_CAPTURE_DIR"/display.log 2>&1 &
record_x_pid=$!
export DISPLAY=$record_display
ros2 run roscon_planner planning_node --ros-args --params-file "$SHOWCASE_CAPTURE_DIR"/parameters.yaml > "$SHOWCASE_CAPTURE_DIR"/node.log 2>&1 &
record_ros_pid=$!
ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file "$SHOWCASE_CAPTURE_DIR"/state_publisher.yaml > "$SHOWCASE_CAPTURE_DIR"/state.log 2>&1 &
record_state_pid=$!
cleanup() {
  kill -INT "$record_ros_pid" "$record_state_pid" "${record_rviz_pid:-$record_ros_pid}" 2>/dev/null || true
  kill "$record_x_pid" 2>/dev/null || true
}
trap cleanup EXIT
sleep 3
rviz2 -d "$record_dir/dual_avoidance.rviz" > "$SHOWCASE_CAPTURE_DIR"/rviz.log 2>&1 &
record_rviz_pid=$!
sleep 3
/usr/bin/python3 "$record_dir/capture_dual_surface.py"
/usr/bin/python3 "$record_dir/render_dual_surface.py"
