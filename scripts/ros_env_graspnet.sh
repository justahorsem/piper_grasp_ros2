#!/usr/bin/env bash
set -euo pipefail

_robot_grasp_ros2_setup_env() {
  local script_dir project_root workspace_root outer_workspace_root install_root env_root piper_overlay project_overlay
  local restore_nounset
  script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  project_root="$(cd "${script_dir}/.." && pwd)"
  workspace_root="$(cd "${project_root}/.." && pwd)"
  outer_workspace_root="$(cd "${workspace_root}/.." && pwd)"
  install_root="${outer_workspace_root}/piper_ros_humble/install_jazzy_sys"
  env_root="/home/justahorse/miniconda3/envs/sam3_grasp_piper"
  piper_overlay="${outer_workspace_root}/piper_ros_humble/install_jazzy_sys/setup.bash"
  project_overlay="${workspace_root}/install/setup.bash"

  if [[ ! -d "${env_root}" ]]; then
    echo "graspnet conda env not found: ${env_root}" >&2
    return 1
  fi
  if [[ ! -f "${piper_overlay}" ]]; then
    echo "piper overlay not found: ${piper_overlay}" >&2
    return 1
  fi

  export ROBOT_GRASP_ROS2_ROOT="${project_root}"
  export ROBOT_GRASP_WORKSPACE_ROOT="${workspace_root}"
  export ROBOT_GRASP_OUTER_WORKSPACE_ROOT="${outer_workspace_root}"
  export ROBOT_GRASP_INSTALL_ROOT="${install_root}"
  export ROBOT_GRASP_SYSTEM_PYTHON="/usr/bin/python3"
  export ROBOT_GRASP_CONDA_PYTHON="${env_root}/bin/python"
  export CONDA_PREFIX="${env_root}"
  export PATH="${env_root}/bin:${PATH}"
  export LD_LIBRARY_PATH="${env_root}/lib:${LD_LIBRARY_PATH:-}"

  restore_nounset=0
  if [[ $- == *u* ]]; then
    restore_nounset=1
    set +u
  fi
  source /opt/ros/jazzy/setup.bash
  source "${piper_overlay}"
  if [[ -f "${install_root}/setup.bash" ]]; then
    source "${install_root}/setup.bash"
  fi
  if [[ -f "${project_overlay}" ]]; then
    source "${project_overlay}"
  fi
  if [[ "${restore_nounset}" -eq 1 ]]; then
    set -u
  fi

  export PATH="${env_root}/bin:${PATH}"
  export PYTHONPATH="${project_root}:${PYTHONPATH:-}"
  export GRASPNET_BASELINE_ROOT="/home/justahorse/Document/sam3_grasp/graspnet-baseline"
  export GRASPNET_CHECKPOINT="${GRASPNET_BASELINE_ROOT}/checkpoint-rs.tar"
  export SAM3_CHECKPOINT="/home/justahorse/Document/sam3.pt"

  echo "robot_grasp_ros2 graspnet ROS env ready"
  echo "  python: $(command -v python)"
  echo "  ros python: ${ROBOT_GRASP_SYSTEM_PYTHON}"
  echo "  worker python: ${ROBOT_GRASP_CONDA_PYTHON}"
  echo "  ros2: $(command -v ros2)"
  echo "  project: ${project_root}"
  echo "  workspace: ${workspace_root}"
  echo "  piper install: ${install_root}"
  if [[ -f "${project_overlay}" ]]; then
    echo "  project install: ${workspace_root}/install"
  else
    echo "  project install: ${workspace_root}/install (missing; run colcon build in ${workspace_root})"
  fi
  echo "  graspnet checkpoint: ${GRASPNET_CHECKPOINT}"
  echo "  sam3 checkpoint: ${SAM3_CHECKPOINT}"
  echo "  note: use ${project_root}/scripts/ros2_system.sh for ros2 CLI commands"
}

if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  _robot_grasp_ros2_setup_env
  return 0
fi

echo "Use this file with: source /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/scripts/ros_env_graspnet.sh" >&2
exit 1
