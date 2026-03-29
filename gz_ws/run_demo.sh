#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UI_DIR="$ROOT_DIR/mission_control_ui"
RUNTIME_DIR="$ROOT_DIR/.demo_runtime"
LOG_DIR="$RUNTIME_DIR/logs"
PID_DIR="$RUNTIME_DIR/pids"

ROS_UNDERLAY="/opt/ros/jazzy/setup.bash"
ROS_OVERLAY="$ROOT_DIR/install/setup.bash"
AUTONOMY_LAUNCH="ros2 launch rover_bringup full_autonomy.launch.py"
BRIDGE_HOST="${BRIDGE_HOST:-127.0.0.1}"
BRIDGE_PORT="${BRIDGE_PORT:-8765}"
UI_HOST="${UI_HOST:-127.0.0.1}"
UI_PORT="${UI_PORT:-4173}"

ENV_SANITIZE='unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH COLCON_CURRENT_PREFIX ROS_PACKAGE_PATH PYTHONPATH'
ENV_SETUP="$ENV_SANITIZE; source \"$ROS_UNDERLAY\"; source \"$ROS_OVERLAY\""

STARTED_PIDS=()
LAUNCH_COMPLETE=0

log() {
  printf '[demo] %s\n' "$*"
}

fail() {
  printf '[demo][FAIL] %s\n' "$*" >&2
  exit 1
}

cleanup_on_error() {
  local rc=$?
  if [[ "$LAUNCH_COMPLETE" -eq 1 ]]; then
    return
  fi

  if [[ ${#STARTED_PIDS[@]} -gt 0 ]]; then
    printf '[demo] cleanup: stopping partial launch\n' >&2
    for pid in "${STARTED_PIDS[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then
        kill "$pid" 2>/dev/null || true
      fi
    done
    sleep 1
    for pid in "${STARTED_PIDS[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then
        kill -9 "$pid" 2>/dev/null || true
      fi
    done
  fi

  if [[ $rc -ne 0 ]]; then
    printf '[demo][FAIL] launch aborted. Inspect logs under %s\n' "$LOG_DIR" >&2
  fi
}
trap cleanup_on_error EXIT

require_file() {
  local path="$1"
  [[ -f "$path" ]] || fail "required file missing: $path"
}

require_cmd() {
  local cmd="$1"
  command -v "$cmd" >/dev/null 2>&1 || fail "required command not found: $cmd"
}

port_in_use() {
  local port="$1"
  ss -ltn "sport = :$port" | awk 'NR>1 {found=1} END {exit found ? 0 : 1}'
}

check_no_process() {
  local label="$1"
  local pattern="$2"
  local matches
  matches="$(pgrep -fa "$pattern" || true)"
  if [[ -n "$matches" ]]; then
    printf '[demo][FAIL] duplicate process check failed: %s\n' "$label" >&2
    printf '%s\n' "$matches" >&2
    exit 1
  fi
}

wait_for_port() {
  local label="$1"
  local port="$2"
  local timeout_sec="$3"
  local i

  for ((i = 1; i <= timeout_sec; i++)); do
    if port_in_use "$port"; then
      log "$label is listening on port $port"
      return 0
    fi
    sleep 1
  done

  fail "$label did not bind port $port within ${timeout_sec}s"
}

wait_for_process() {
  local label="$1"
  local pattern="$2"
  local timeout_sec="$3"
  local i

  for ((i = 1; i <= timeout_sec; i++)); do
    if pgrep -fa "$pattern" >/dev/null 2>&1; then
      log "$label process detected"
      return 0
    fi
    sleep 1
  done

  fail "$label process not detected within ${timeout_sec}s"
}

is_lan_ready_mode() {
  [[ "$BRIDGE_HOST" == "0.0.0.0" || "$UI_HOST" == "0.0.0.0" ]]
}

bridge_probe_host() {
  if [[ "$BRIDGE_HOST" == "0.0.0.0" ]]; then
    printf '127.0.0.1'
  else
    printf '%s' "$BRIDGE_HOST"
  fi
}

discover_lan_ipv4s() {
  local ips
  ips="$(hostname -I 2>/dev/null || true)"
  if [[ -z "$ips" ]]; then
    return 0
  fi

  for ip in $ips; do
    [[ "$ip" == "127."* ]] && continue
    [[ "$ip" == "169.254."* ]] && continue
    [[ "$ip" == *:* ]] && continue

    if [[ "$ip" == 10.* || "$ip" == 192.168.* ]]; then
      printf '%s\n' "$ip"
      continue
    fi

    if [[ "$ip" =~ ^172\.([1][6-9]|2[0-9]|3[0-1])\. ]]; then
      printf '%s\n' "$ip"
      continue
    fi

    printf '%s\n' "$ip"
  done | awk '!seen[$0]++'
}

run_clean_setup_check() {
  bash --noprofile --norc -c "$ENV_SETUP; ros2 pkg prefix rover_bringup >/dev/null"
}

start_bg() {
  local label="$1"
  local command="$2"
  local log_file="$3"
  local pid_file="$4"

  log "starting $label"
  bash --noprofile --norc -c "$command" >"$log_file" 2>&1 &
  local pid=$!
  STARTED_PIDS+=("$pid")
  echo "$pid" >"$pid_file"
  sleep 1
  kill -0 "$pid" 2>/dev/null || fail "$label exited early. log: $log_file"
}

probe_bridge_snapshot() {
  local probe_host
  probe_host="$(bridge_probe_host)"

  BRIDGE_PROBE_HOST="$probe_host" BRIDGE_PORT="$BRIDGE_PORT" \
  "$ROOT_DIR/.venv/bin/python" - <<'PY'
import asyncio
import json
import os
import sys

import websockets

async def main() -> int:
    host = os.environ.get("BRIDGE_PROBE_HOST", "127.0.0.1")
    port = os.environ.get("BRIDGE_PORT", "8765")
    uri = f"ws://{host}:{port}/ws"
    try:
        async with websockets.connect(uri, max_size=8_000_000) as ws:
            while True:
                raw = await asyncio.wait_for(ws.recv(), timeout=15)
                msg = json.loads(raw)
                if msg.get("type") != "snapshot":
                    continue
                snap = msg.get("data") or msg.get("payload") or {}
                required = ["missionState", "health", "telemetry", "lastUpdateIso"]
                missing = [k for k in required if k not in snap]
                if missing:
                    print(f"missing snapshot fields: {missing}")
                    return 1
                print(
                    "snapshot_ok",
                    snap.get("missionState"),
                    snap.get("health", {}).get("events"),
                )
                return 0
    except Exception as exc:
        print(f"bridge snapshot probe failed: {exc}")
        return 1

raise SystemExit(asyncio.run(main()))
PY
}

preflight() {
  log "preflight: validating files"
  require_file "$ROS_UNDERLAY"
  require_file "$ROS_OVERLAY"
  require_file "$ROOT_DIR/src/rover_bringup/launch/full_autonomy.launch.py"
  require_file "$UI_DIR/package.json"
  require_file "$ROOT_DIR/.venv/bin/python"

  log "preflight: validating required commands"
  require_cmd bash
  require_cmd ss
  require_cmd pgrep
  require_cmd npm
  require_cmd node

  log "preflight: checking duplicate processes"
  check_no_process "Gazebo" "gz sim"
  check_no_process "RViz" "rviz2"
  check_no_process "SLAM" "async_slam_toolbox_node|slam_toolbox"
  check_no_process "Nav2" "planner_server|controller_server|bt_navigator|smoother_server|behavior_server|waypoint_follower|velocity_smoother|collision_monitor|lifecycle_manager_navigation|lifecycle_manager_slam"
  check_no_process "EKF" "robot_localization/ekf_node|ekf_filter_node"
  check_no_process "Static TF" "tf2_ros/static_transform_publisher|static_lidar_link|static_imu_link|static_laser_alias|static_imu_alias|static_odom_rover"
  check_no_process "ROS-GZ Bridge" "ros_gz_bridge/parameter_bridge|rover_parameter_bridge"
  check_no_process "MissionManager" "continuous_nav2_manager.py"
  check_no_process "Bridge" "backend/live_bridge.py"
  check_no_process "Frontend" "vite .*--port ${UI_PORT}|npm run dev -- --host .* --port ${UI_PORT}"

  log "preflight: checking required ports"
  if port_in_use "$BRIDGE_PORT"; then
    ss -ltnp "sport = :$BRIDGE_PORT" >&2 || true
    fail "bridge port $BRIDGE_PORT is already in use"
  fi
  if port_in_use "$UI_PORT"; then
    ss -ltnp "sport = :$UI_PORT" >&2 || true
    fail "frontend port $UI_PORT is already in use"
  fi

  log "preflight: validating ROS package visibility in sanitized shell"
  run_clean_setup_check || fail "sanitized setup failed or rover_bringup package not visible"

  log "preflight: PASS"
}

launch_stack() {
  mkdir -p "$LOG_DIR" "$PID_DIR"

  local autonomy_cmd="$ENV_SETUP; cd \"$ROOT_DIR\"; exec $AUTONOMY_LAUNCH"
  local bridge_cmd="$ENV_SETUP; cd \"$UI_DIR\"; exec npm run bridge -- --host $BRIDGE_HOST --port $BRIDGE_PORT"
  local ui_cmd="cd \"$UI_DIR\"; exec npm run dev -- --host $UI_HOST --port $UI_PORT --strictPort"

  start_bg "autonomy" "$autonomy_cmd" "$LOG_DIR/autonomy.log" "$PID_DIR/autonomy.pid"
  wait_for_process "Gazebo" "gz sim" 60

  start_bg "bridge" "$bridge_cmd" "$LOG_DIR/bridge.log" "$PID_DIR/bridge.pid"
  wait_for_port "bridge" "$BRIDGE_PORT" 30

  start_bg "frontend" "$ui_cmd" "$LOG_DIR/frontend.log" "$PID_DIR/frontend.pid"
  wait_for_port "frontend" "$UI_PORT" 30

  log "post-launch: validating bridge snapshot"
  probe_bridge_snapshot >"$LOG_DIR/probe.log" 2>&1 || {
    cat "$LOG_DIR/probe.log" >&2 || true
    fail "bridge snapshot probe failed"
  }

  log "post-launch: checking duplicate critical processes"
  local bridge_listeners
  bridge_listeners="$(ss -ltnp "sport = :$BRIDGE_PORT" | awk 'NR>1' | wc -l | tr -d ' ')"
  [[ "$bridge_listeners" == "1" ]] || fail "expected exactly 1 bridge listener on port $BRIDGE_PORT, found $bridge_listeners"

  local frontend_listeners
  frontend_listeners="$(ss -ltnp "sport = :$UI_PORT" | awk 'NR>1' | wc -l | tr -d ' ')"
  [[ "$frontend_listeners" == "1" ]] || fail "expected exactly 1 frontend listener on port $UI_PORT, found $frontend_listeners"

  local gz_count
  gz_count="$(pgrep -fa "gz sim" | wc -l | tr -d ' ')"
  if [[ "$gz_count" -lt 1 || "$gz_count" -gt 3 ]]; then
    fail "expected 1-3 Gazebo processes in a single session, found $gz_count"
  fi

  log "launch complete"
  log "autonomy log: $LOG_DIR/autonomy.log"
  log "bridge log:   $LOG_DIR/bridge.log"
  log "frontend log: $LOG_DIR/frontend.log"
  log "probe log:    $LOG_DIR/probe.log"

  local mode
  if is_lan_ready_mode; then
    mode="LAN-ready"
  else
    mode="Local-only"
  fi
  log "Mode: $mode"

  log "Local UI: http://127.0.0.1:$UI_PORT"
  log "Bridge WS (local): ws://127.0.0.1:$BRIDGE_PORT/ws"

  if [[ "$UI_HOST" != "127.0.0.1" ]]; then
    log "Configured UI bind: http://$UI_HOST:$UI_PORT"
  fi
  if [[ "$BRIDGE_HOST" != "127.0.0.1" ]]; then
    log "Configured bridge bind: ws://$BRIDGE_HOST:$BRIDGE_PORT/ws"
  fi

  local lan_ips
  lan_ips="$(discover_lan_ipv4s || true)"
  if [[ -n "$lan_ips" ]]; then
    while IFS= read -r ip; do
      [[ -n "$ip" ]] || continue
      log "LAN UI: http://$ip:$UI_PORT"
      log "LAN Bridge WS: ws://$ip:$BRIDGE_PORT/ws"
    done <<< "$lan_ips"
  else
    log "LAN UI: not detected (no non-loopback IPv4 found)"
  fi

  LAUNCH_COMPLETE=1
}

main() {
  preflight
  launch_stack
}

main "$@"
