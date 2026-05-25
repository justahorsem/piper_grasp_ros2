#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"
workspace_root="$(cd "${project_root}/../.." && pwd)"

# Keep ros2 CLI on the system Python side; py310 overlays are only for runtime nodes.
unset PYTHONPATH
unset AMENT_PREFIX_PATH
unset CMAKE_PREFIX_PATH
unset COLCON_PREFIX_PATH
unset LD_LIBRARY_PATH

restore_nounset=0
if [[ $- == *u* ]]; then
  restore_nounset=1
  set +u
fi
source /opt/ros/jazzy/setup.bash
source "${workspace_root}/piper_ros_humble/install_jazzy_sys/setup.bash"
if [[ "${restore_nounset}" -eq 1 ]]; then
  set -u
fi

exec ros2 "$@"
