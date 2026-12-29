#!/usr/bin/env bash
# Foreground web console; no navigation or chassis process is launched by opening the page.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo 'Usage: ons2_d1_web.sh [web-console options, e.g. --port 18090 --chassis-namespace d1]'
  echo 'Set D1_VARIANT=d1h for the two-wheel-leg profile (default: d1).'
  echo 'Navigation starts only after the web Start button; chassis bridge is direct, no network receiver.'
  exit 0
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
source "${REPO_ROOT}/ddt_ws/setup.bash"
cd "$REPO_ROOT"
exec python3 -m web_console.run --robot d1 --ros-version 2 "$@"
