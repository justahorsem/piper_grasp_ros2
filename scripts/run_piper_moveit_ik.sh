#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"
workspace_root="$(cd "${project_root}/../.." && pwd)"
piper_root="${PIPER_ROS_ROOT:-${workspace_root}/piper_ros_humble}"
grasp_root="${workspace_root}/grasp_ros"
build_base="${PIPER_BUILD_BASE:-build_jazzy_sys}"
install_base="${PIPER_INSTALL_BASE:-install_jazzy_sys}"

if [[ ! -d "${piper_root}" ]]; then
  echo "Piper ROS workspace not found: ${piper_root}" >&2
  exit 1
fi

export LC_NUMERIC="${LC_NUMERIC:-en_US.UTF-8}"

restore_nounset=0
if [[ $- == *u* ]]; then
  restore_nounset=1
  set +u
fi
source /opt/ros/jazzy/setup.bash
if [[ -f "${piper_root}/${install_base}/setup.bash" ]]; then
  source "${piper_root}/${install_base}/setup.bash"
fi
if [[ -f "${grasp_root}/install/setup.bash" ]]; then
  source "${grasp_root}/install/setup.bash"
fi
if [[ "${restore_nounset}" -eq 1 ]]; then
  set -u
fi

if ! ros2 pkg prefix piper_description >/dev/null 2>&1; then
  echo "piper_description is not in the current overlay. Building it first..."
  (
    cd "${piper_root}"
    colcon build \
      --merge-install \
      --build-base "${build_base}" \
      --install-base "${install_base}" \
      --packages-select piper_description \
      --cmake-clean-cache \
      --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
  )
  restore_nounset=0
  if [[ $- == *u* ]]; then
    restore_nounset=1
    set +u
  fi
  source "${piper_root}/${install_base}/setup.bash"
  if [[ -f "${grasp_root}/install/setup.bash" ]]; then
    source "${grasp_root}/install/setup.bash"
  fi
  if [[ "${restore_nounset}" -eq 1 ]]; then
    set -u
  fi
fi

echo "Starting MoveIt IK service via robot_grasp_ros2/piper_moveit_ik.launch.py"
echo "  piper_root: ${piper_root}"
echo "  grasp_root: ${grasp_root}"
echo "  install_base: ${install_base}"
echo "  LC_NUMERIC: ${LC_NUMERIC}"

exec ros2 launch robot_grasp_ros2 piper_moveit_ik.launch.py "$@"
