#!/usr/bin/env bash
# D1 / ROS 2 Humble navigation; the web console calls this same entry point.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
SESSION=ons2_d1
VARIANT="${D1_VARIANT-d1}"
case "$VARIANT" in
  d1|d1h) ;;
  *) echo 'D1_VARIANT must be d1 or d1h' >&2; exit 1 ;;
esac
PROFILE="${REPO_ROOT}/robots/${VARIANT}/robot.yaml"
PAIR=0
MAP_NAME=empty
NAVIGATION_MODE=replan_periodic
PERIODIC_REPLAN_SEC=2.0
ODIN_LAUNCH="${D1_ODIN_LAUNCH:-}"
NAMESPACE="${D1_CHASSIS_NAMESPACE:-}"
log() { printf '[ons2_d1] %s\n' "$*"; }
fail() { log "[FAIL] $*" >&2; exit 1; }
usage() {
  cat <<'EOF'
Usage: ons2_d1.sh [--map=LEGACY_NAME | --pair=NAME] [--navigation-mode=replan_periodic|escape|neupan_only]
                  [--periodic-replan-sec=2.0] [--chassis-namespace=NAME]
                  [--odin-launch=/absolute/path/to/odin1_ros2.launch.py]
Defaults: empty map; external Odin driver; NeuPAN; bridge starts software-disabled.
--pair=NAME verifies the paired BIN/grid and waits for Odin relocalization.
--map=NAME selects a legacy grid; localize Odin separately for nonempty maps.
This script never launches network_cmd_node.
D1_VARIANT: d1 (default, four wheel-legs) or d1h (two wheel-legs).
D1_ODIN_LAUNCH: optional driver launch path (driver configuration is managed externally).
D1_CHASSIS_NAMESPACE: match the actual chassis namespace, especially on a PC.
D1_REQUIRE_ENABLE: true (default) or false; does not change robots/d1/robot.yaml.
EOF
}
for arg in "$@"; do
  case "$arg" in
    --help|-h) usage; exit 0 ;;
    --map=*) PAIR=0; MAP_NAME="${arg#*=}" ;;
    --pair=*) PAIR=1; MAP_NAME="${arg#*=}" ;;
    --navigation-mode=*) NAVIGATION_MODE="${arg#*=}" ;;
    --periodic-replan-sec=*) PERIODIC_REPLAN_SEC="${arg#*=}" ;;
    --chassis-namespace=*) NAMESPACE="${arg#*=}" ;;
    --odin-launch=*) ODIN_LAUNCH="${arg#*=}" ;;
    --local-planner=neupan|--global-planner=map_planner) ;; # Web/API compatibility.
    *) fail "Unknown or unsupported argument: $arg" ;;
  esac
done
[[ "$MAP_NAME" =~ ^[A-Za-z0-9_-]+$ ]] || fail 'Invalid map name'
case "$NAVIGATION_MODE" in replan_periodic|escape|neupan_only) ;; *) fail 'Invalid navigation mode' ;; esac
python3 - "$PERIODIC_REPLAN_SEC" <<'PY' || fail 'Invalid replan interval'
import math, sys
v = float(sys.argv[1])
assert math.isfinite(v) and v > 0
PY
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export D1_CHASSIS_NAMESPACE="$NAMESPACE"
NAMESPACE="$(cd "$REPO_ROOT" && python3 -c 'from web_console.runtime import RobotRuntime; import os; print(RobotRuntime.resolve(os.getcwd(), "d1").namespace)')"
export D1_CHASSIS_NAMESPACE="$NAMESPACE"
REQUIRE_ENABLE="${D1_REQUIRE_ENABLE:-true}"
case "$REQUIRE_ENABLE" in true|false) ;; *) fail 'D1_REQUIRE_ENABLE must be true or false' ;; esac
MAP_DIR="${REPO_ROOT}/ddt_ws/src/map_planner/maps"
MAP_YAML="${MAP_DIR}/${MAP_NAME}.yaml"
if (( PAIR )); then
  MAP_YAML="${MAP_DIR}/pairs/${MAP_NAME}/grid.yaml"
  [[ -f "$MAP_YAML" ]] || fail "Missing paired map: $MAP_NAME"
  [[ "$REQUIRE_ENABLE" == true ]] || fail 'Paired navigation requires the chassis software gate'
else
  [[ -f "$MAP_YAML" && -f "${MAP_DIR}/${MAP_NAME}.pgm" ]] || fail "Missing map YAML/PGM: $MAP_NAME"
fi
[[ -f "$PROFILE" ]] || fail "Missing profile: $PROFILE"
log "Navigation profile: $PROFILE"
[[ -z "$ODIN_LAUNCH" || -f "$ODIN_LAUNCH" ]] || fail "Missing Odin launch: $ODIN_LAUNCH"
source "${REPO_ROOT}/ddt_ws/setup.bash" || fail 'Humble workspace not built'
command -v tmux >/dev/null || fail 'tmux is not installed'
if tmux has-session -t "=$SESSION" 2>/dev/null; then fail "Session $SESSION already exists"; fi
for pkg in nav2_map_server ons2_bringup user_command neupan_ros mission_manager atomic_move map_planner sliding_map pointcloud_to_laserscan; do
  ros2 pkg prefix "$pkg" >/dev/null || fail "Missing ROS package: $pkg"
done
# Global navigation topics must have a single stack owner, even if started outside tmux.
if timeout 5 ros2 action list 2>/dev/null | grep -qx '/neupan/nav_path'; then
  fail 'NeuPAN action already exists; stop the existing navigation stack first'
fi
if timeout 5 ros2 node list 2>/dev/null | grep -Eq '^/(map_server|map_planner|waypoint_manager)$|/user_command_node$'; then
  fail 'Navigation nodes or a chassis bridge already exist; refusing duplicate command sources'
fi
# Serialize startup (including legacy maps) against paired capture. Navigation
# node checks protect capture once startup releases this lock.
mkdir -p "${MAP_DIR}/pairs"
exec 9>>"${MAP_DIR}/pairs/.device.lock"
flock -n 9 || fail 'A map capture or navigation startup already owns Odin'
LOG_DIR="${D1_LOG_DIR:-${HOME}/d1_logs}"
mkdir -p "$LOG_DIR"
printf -v ENV_PREFIX 'source %q && export ROS_DOMAIN_ID=%q D1_CHASSIS_NAMESPACE=%q' \
  "${REPO_ROOT}/ddt_ws/setup.bash" "$ROS_DOMAIN_ID" "$NAMESPACE"
SESSION_CREATED=0
cleanup() {
  local rc=$?
  if (( rc != 0 && SESSION_CREATED )); then
    log 'Startup failed; closing only this D1 session'
    bash "${SCRIPT_DIR}/ons2_d1_stop.sh" || true
  fi
}
trap cleanup EXIT
window() {
  local name="$1" command="$2" wrapped logfile
  printf -v wrapped 'bash --norc -c %q' "${ENV_PREFIX} && ${command}"
  if (( SESSION_CREATED == 0 )); then
    tmux new-session -d -s "$SESSION" -n "$name" "$wrapped"
    SESSION_CREATED=1
    tmux set-environment -t "=$SESSION" D1_CHASSIS_NAMESPACE "$NAMESPACE"
    tmux set-environment -t "=$SESSION" ROS_DOMAIN_ID "$ROS_DOMAIN_ID"
  else
    tmux new-window -d -t "=${SESSION}:" -n "$name" "$wrapped"
  fi
  # remain-on-exit is a window option: a bare =SESSION is parsed as a window name.
  tmux set-option -w -t "=${SESSION}:=${name}" remain-on-exit on
  printf -v logfile 'cat >> %q' "${LOG_DIR}/${name}.log"
  tmux pipe-pane -o -t "=${SESSION}:=${name}" "$logfile"
  log "Starting $name"
}
wait_match() {
  local kind="$1" pattern="$2" label="$3" timeout_sec="${4:-60}" deadline=$((SECONDS + ${4:-60}))
  until timeout 5 ros2 "$kind" list 2>/dev/null | grep -Eq "$pattern"; do
    (( SECONDS < deadline )) || fail "$label timed out (${timeout_sec}s); inspect $LOG_DIR"
    sleep 1
  done
  log "[OK] $label"
}
if [[ -n "$ODIN_LAUNCH" ]]; then
  printf -v cmd 'exec ros2 launch %q' "$ODIN_LAUNCH"
  window odin "$cmd"
else
  log 'Using external Odin driver; not starting or stopping the chassis controller'
fi
wait_match topic '^/odin1/odometry$' 'Odin odometry discovery'
wait_match topic '^/odin1/cloud_slam$' 'Odin cloud discovery'
if (( PAIR )); then
  python3 "${SCRIPT_DIR}/odin_pair.py" preflight "$MAP_NAME" --lock-fd=9 || fail 'Paired map preflight failed'
fi
# Keep map-server lifecycle operations in the same sourced shell; terminate on failure.
printf -v map_cmd 'ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=%q -p topic_name:=map -p frame_id:=map & pid=$!; trap '\''kill -INT "$pid" 2>/dev/null; wait "$pid"'\'' INT TERM EXIT; sleep 2; for state in configure activate; do ok=0; for i in {1..30}; do if timeout 3 ros2 lifecycle set /map_server "$state"; then ok=1; break; fi; sleep 1; done; (( ok )) || exit 1; done; wait "$pid"' "$MAP_YAML"
window map_server "$map_cmd"
wait_match topic '^/map$' 'Map server discovery'
if (( PAIR )); then
  deadline=$((SECONDS + 45))
  until timeout 3 ros2 lifecycle get /map_server 2>/dev/null | grep -q '^active '; do
    (( SECONDS < deadline )) || fail 'Paired grid map server did not activate'
    sleep 0.5
  done
fi
printf -v cmd 'exec ros2 launch ons2_bringup bringup.launch.py profile:=%q local_planner:=neupan navigation_mode:=%q periodic_replan_sec:=%q bridge_namespace:=%q bridge_require_enable:=%q' \
  "$PROFILE" "$NAVIGATION_MODE" "$PERIODIC_REPLAN_SEC" "$NAMESPACE" "$REQUIRE_ENABLE"
window navigation "$cmd"
wait_match node "^/${NAMESPACE}/user_command_node$" 'D1 direct chassis bridge'
wait_match topic '^/scan$' 'Point cloud to scan'
wait_match topic '^/scan_360$' 'Sliding map'
wait_match action '^/neupan/nav_path$' 'NeuPAN action server'
printf -v cmd 'exec ros2 launch mission_manager mission_manager.launch.py local_planner:=neupan local_planner_mode:=action navigation_mode:=%q periodic_replan_sec:=%q' "$NAVIGATION_MODE" "$PERIODIC_REPLAN_SEC"
window mission "$cmd"
window atomic 'exec ros2 launch atomic_move atomic_move.launch.py'
printf -v cmd 'exec python3 %q' "${REPO_ROOT}/ddt_ws/scripts/waypoint_goal_bridge.py"
window waypoint "$cmd"
printf -v cmd 'exec python3 %q' "${REPO_ROOT}/ddt_ws/scripts/node_health_monitor.py"
window health "$cmd"
wait_match service '^/waypoint_manager/start_mission$' 'Mission service'
wait_match service '^/atomic_move/align$' 'Final alignment service'
log "D1 stack started: map=$MAP_NAME, namespace=$NAMESPACE, ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
log "Bridge require_enable=$REQUIRE_ENABLE; web '解除软件停止 / 允许运动指令' opens the software gate, not hardware authority"
log "Attach: tmux attach -t $SESSION; stop: bash ${SCRIPT_DIR}/ons2_d1_stop.sh"
log 'Discovery checks are not proof of sensor data, localization, or hardware motion readiness'
