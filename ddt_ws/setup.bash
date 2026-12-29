#!/usr/bin/env bash
# Source only. Loads Humble + this workspace and shared algorithms; starts no nodes.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo '请使用 source ddt_ws/setup.bash，而不是 bash 执行本文件。' >&2
  exit 1
fi

_ddt_ws_load_environment() {
  local workspace repo
  workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || return 1
  repo="$(cd -- "${workspace}/.." && pwd)" || return 1
  if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo '未找到 ROS2 Humble: /opt/ros/humble/setup.bash' >&2
    return 1
  fi
  if [[ ! -f "${workspace}/install/local_setup.bash" ]]; then
    echo '请先在 ddt_ws 中完成 colcon build。' >&2
    return 1
  fi
  if [[ ! -f "${repo}/scripts/lib/robot_profile.py" ||
        ! -f "${repo}/NeuPAN/neupan/ros/neupan_ros.py" ||
        ! -f "${repo}/sru/src/__init__.py" ]]; then
    echo '缺少共享源码：请保留仓库根目录的 scripts/lib/、NeuPAN/ 和 sru/。' >&2
    return 1
  fi
  source /opt/ros/humble/setup.bash || return 1
  # Avoid restoring any old build-time workspace underlays.
  source "${workspace}/install/local_setup.bash" || return 1
  export PYTHONPATH="${repo}/scripts/lib:${repo}/NeuPAN${PYTHONPATH:+:${PYTHONPATH}}"
  export NEUPAN_UPSTREAM_ROS_FILE="${NEUPAN_UPSTREAM_ROS_FILE:-${repo}/NeuPAN/neupan/ros/neupan_ros.py}"
}

# ROS setup scripts may reference unset variables; preserve caller's nounset setting.
_ddt_ws_had_nounset=false
[[ "$-" == *u* ]] && _ddt_ws_had_nounset=true
set +u
if _ddt_ws_load_environment; then
  unset -f _ddt_ws_load_environment
  if $_ddt_ws_had_nounset; then set -u; fi
  unset _ddt_ws_had_nounset
else
  unset -f _ddt_ws_load_environment
  if $_ddt_ws_had_nounset; then set -u; fi
  unset _ddt_ws_had_nounset
  return 1
fi
