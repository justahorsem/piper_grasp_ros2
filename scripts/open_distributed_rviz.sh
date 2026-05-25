#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"
rviz_config="${project_root}/rviz/distributed_grasp_pipeline.rviz"

if [[ ! -f "${rviz_config}" ]]; then
  echo "RViz config not found: ${rviz_config}" >&2
  exit 1
fi

restore_nounset=0
if [[ $- == *u* ]]; then
  restore_nounset=1
  set +u
fi
source /opt/ros/jazzy/setup.bash
source "${project_root}/../../piper_ros_humble/install_jazzy_sys/setup.bash"
if [[ "${restore_nounset}" -eq 1 ]]; then
  set -u
fi

exec rviz2 -d "${rviz_config}" "$@"
