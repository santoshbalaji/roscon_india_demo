#!/usr/bin/env bash
# Run from a sourced ROS 2 workspace. Uses a dedicated nested X display.
set -euo pipefail
record_script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
record_package_dir=$(cd "$record_script_dir/../.." && pwd)
record_log_dir=$(mktemp -d /tmp/roscon-ik-recording.XXXXXX)
export ROS_DOMAIN_ID=${IK_RECORD_ROS_DOMAIN:-122}
export IK_RECORD_LOG_DIR="$record_log_dir"
export ROS_LOG_DIR="$record_log_dir/ros" QT_QPA_PLATFORM=xcb
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
record_display=":${IK_RECORD_DISPLAY:-94}"
Xephyr "$record_display" -screen 1600x900 -ac -noreset -nolisten tcp > "$record_log_dir/display.log" 2>&1 &
record_display_pid=$!
export DISPLAY="$record_display"
ros2 launch roscon_kinematics track_demo.launch.py rviz:=false mdn_device:=cuda collision_device:=cpu \
  learned_model:="$record_package_dir/models/track_mdn.json" \
  training_directory:="$record_log_dir/training" > "$record_log_dir/node.log" 2>&1 &
record_launch_pid=$!
cleanup() {
  kill -INT "$record_launch_pid" "${record_rviz_pid:-$record_launch_pid}" 2>/dev/null || true
  kill "$record_display_pid" 2>/dev/null || true
}
trap cleanup EXIT
sleep 3
rviz2 -d "$record_script_dir/recording.rviz" > "$record_log_dir/rviz.log" 2>&1 &
record_rviz_pid=$!
sleep 3
/usr/bin/python3 "$record_script_dir/capture_ik_demo.py" ${IK_RECORD_MODE:---record} > "$record_log_dir/capture.log" 2>&1
printf 'Videos and timing JSON: %s/docs/videos\nLogs: %s\n' "$record_package_dir" "$record_log_dir"
