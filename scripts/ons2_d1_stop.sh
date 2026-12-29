#!/usr/bin/env bash
# Stop only panes owned by ons2_d1; never pkill chassis/external drivers or other stacks.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
SESSION=ons2_d1
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo 'Usage: ons2_d1_stop.sh — software-disable bridge and SIGINT only ons2_d1 panes'; exit 0
fi
command -v tmux >/dev/null || { echo '[ons2_d1_stop] tmux is not installed' >&2; exit 1; }
if ! tmux has-session -t "=$SESSION" 2>/dev/null; then
  echo '[ons2_d1_stop] Session not found; no external processes touched'; exit 0
fi
# Use the session's actual coordinates, not a later console's default namespace/domain.
for key in ROS_DOMAIN_ID D1_CHASSIS_NAMESPACE; do
  value="$(tmux show-environment -t "=$SESSION" "$key" 2>/dev/null || true)"
  if [[ "$value" == "$key="* ]]; then export "$key=${value#*=}"; fi
done
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
# Startup may have failed in the first map/driver window, before a bridge existed.
if tmux list-windows -t "=$SESSION" -F '#{window_name}' 2>/dev/null | grep -qx navigation; then
  if source "${REPO_ROOT}/ddt_ws/setup.bash"; then
    NAMESPACE="$(cd "$REPO_ROOT" && python3 -c 'from web_console.runtime import RobotRuntime; import os; print(RobotRuntime.resolve(os.getcwd(), "d1").namespace)')"
    timeout 4 ros2 service call "/${NAMESPACE}/user_command_node/enable" std_srvs/srv/SetBool '{data: false}' \
      || echo '[ons2_d1_stop] WARN: software-disable unconfirmed; use hardware e-stop if needed'
  else
    echo '[ons2_d1_stop] WARN: cannot source workspace; software-disable unconfirmed; use hardware e-stop if needed'
  fi
  # Navigation includes the bridge, whose SIGINT path best-effort publishes zero.
  tmux send-keys -t "=${SESSION}:=navigation" C-c 2>/dev/null || true
  sleep 1
else
  echo '[ons2_d1_stop] No navigation window; skipping bridge service wait'
fi
# A failed pane can remove the last window/server while cleanup is in progress.
while read -r pane; do tmux send-keys -t "$pane" C-c 2>/dev/null || true; done \
  < <(tmux list-panes -s -t "=${SESSION}:" -F '#{pane_id}' 2>/dev/null || true)
for _ in {1..10}; do
  tmux list-panes -s -t "=${SESSION}:" -F '#{pane_dead}' 2>/dev/null | grep -qx 0 || break
  sleep 0.5
done
if ! tmux kill-session -t "=$SESSION" 2>/dev/null && tmux has-session -t "=$SESSION" 2>/dev/null; then
  echo '[ons2_d1_stop] WARN: could not close D1 session' >&2
  exit 1
fi
echo '[ons2_d1_stop] Done; only D1 session closed. Software stop is not a hardware e-stop.'
