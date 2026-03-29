#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PID_DIR="$ROOT_DIR/.demo_runtime/pids"
UI_HOST="${UI_HOST:-127.0.0.1}"
UI_PORT="${UI_PORT:-4173}"

log() {
  printf '[demo-stop] %s\n' "$*"
}

kill_pattern() {
  local label="$1"
  local pattern="$2"
  local pids

  pids="$(pgrep -f "$pattern" || true)"
  if [[ -z "$pids" ]]; then
    return 0
  fi

  log "stopping stale $label processes"
  while IFS= read -r pid; do
    [[ -n "$pid" ]] || continue
    kill "$pid" 2>/dev/null || true
  done <<< "$pids"

  sleep 1

  pids="$(pgrep -f "$pattern" || true)"
  if [[ -n "$pids" ]]; then
    while IFS= read -r pid; do
      [[ -n "$pid" ]] || continue
      kill -9 "$pid" 2>/dev/null || true
    done <<< "$pids"
  fi
}

stop_pid_file() {
  local name="$1"
  local pid_file="$PID_DIR/$name.pid"

  if [[ ! -f "$pid_file" ]]; then
    return 0
  fi

  local pid
  pid="$(cat "$pid_file")"
  if kill -0 "$pid" 2>/dev/null; then
    log "stopping $name (pid $pid)"
    kill "$pid" 2>/dev/null || true
    sleep 1
    if kill -0 "$pid" 2>/dev/null; then
      kill -9 "$pid" 2>/dev/null || true
    fi
  fi

  rm -f "$pid_file"
}

main() {
  stop_pid_file frontend
  stop_pid_file bridge
  stop_pid_file autonomy

  # Fallback cleanup for stale processes that were not launched by current pid files.
  kill_pattern bridge "backend/live_bridge.py"
  kill_pattern frontend "npm run dev -- --host .* --port ${UI_PORT}"
  kill_pattern frontend "vite .*--port ${UI_PORT}"
  kill_pattern gazebo "gz sim"
  kill_pattern ros_gz_bridge "ros_gz_bridge/parameter_bridge|rover_parameter_bridge"
  kill_pattern autonomy "ros2 launch rover_bringup full_autonomy.launch.py"
  kill_pattern rviz "rviz2"
  kill_pattern slam "async_slam_toolbox_node|slam_toolbox"
  kill_pattern nav2 "planner_server|controller_server|bt_navigator"
  kill_pattern nav2 "smoother_server|behavior_server|waypoint_follower|velocity_smoother|collision_monitor"
  kill_pattern nav2_lifecycle "lifecycle_manager_navigation|lifecycle_manager_slam"
  kill_pattern mission_manager "continuous_nav2_manager.py"
  kill_pattern ekf "robot_localization/ekf_node|ekf_filter_node"
  kill_pattern static_tf "tf2_ros/static_transform_publisher|static_lidar_link|static_imu_link|static_laser_alias|static_imu_alias|static_odom_rover"

  # Clear stale FastDDS shared-memory artifacts that can block new ROS participants.
  rm -f /dev/shm/fastrtps_* /dev/shm/fastrtps_port* /dev/shm/sem.fastrtps_port*_mutex 2>/dev/null || true

  log "stop sequence complete"
}

main "$@"
