#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${script_dir}/.." && pwd)"
workspace_root="$(cd "${project_root}/../.." && pwd)"
piper_driver_executable="${workspace_root}/piper_ros_humble/install_jazzy_sys/lib/piper/piper_single_ctrl"

can_port="${PIPER_CAN_PORT:-can0}"
auto_enable="${PIPER_AUTO_ENABLE:-false}"
gripper_exist="${PIPER_GRIPPER_EXIST:-true}"
gripper_val_mutiple="${PIPER_GRIPPER_VAL_MUTIPLE:-2}"
piper_sdk_root="${PIPER_SDK_ROOT:-/home/justahorse/Document/piper_sdk}"
python_can_site="${PIPER_PYTHON_CAN_SITE:-}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --can-port)
      can_port="$2"
      shift 2
      ;;
    --auto-enable)
      auto_enable="$2"
      shift 2
      ;;
    --gripper-exist)
      gripper_exist="$2"
      shift 2
      ;;
    --gripper-val-mutiple)
      gripper_val_mutiple="$2"
      shift 2
      ;;
    --help|-h)
      cat <<EOF
Usage: run_piper_driver.sh [options]

Options:
  --can-port <name>             CAN interface to use. Default: ${can_port}
  --auto-enable <true|false>    Whether to auto-enable the arm. Default: ${auto_enable}
  --gripper-exist <true|false>  Whether the gripper is present. Default: ${gripper_exist}
  --gripper-val-mutiple <int>   Gripper scaling. Default: ${gripper_val_mutiple}

Environment overrides:
  PIPER_SDK_ROOT=${piper_sdk_root}
  PIPER_PYTHON_CAN_SITE=<site-packages containing python-can>
EOF
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      exit 1
      ;;
  esac
done

if [[ ! -d "${piper_sdk_root}" ]]; then
  echo "piper_sdk root not found: ${piper_sdk_root}" >&2
  exit 1
fi
if [[ ! -x "${piper_driver_executable}" ]]; then
  echo "piper driver executable not found: ${piper_driver_executable}" >&2
  exit 1
fi

if [[ -z "${python_can_site}" ]]; then
  for candidate in \
    /home/justahorse/miniconda3/lib/python3.13/site-packages \
    /home/justahorse/miniconda3/envs/sam3_grasp_piper/lib/python3.10/site-packages \
    /home/justahorse/miniconda3/envs/piper_sdk_ui/lib/python3.10/site-packages
  do
    if [[ -f "${candidate}/can/__init__.py" ]]; then
      python_can_site="${candidate}"
      break
    fi
  done
fi

if [[ ! -f "${python_can_site}/can/__init__.py" ]]; then
  echo "python-can package not found. Set PIPER_PYTHON_CAN_SITE to a site-packages dir containing can/__init__.py" >&2
  exit 1
fi

export ROS_HOME="${ROS_HOME:-${workspace_root}/tmp/piper_ros_home}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${ROS_HOME}/log}"
mkdir -p "${ROS_LOG_DIR}"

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
export PYTHONPATH="${piper_sdk_root}:${python_can_site}:${PYTHONPATH:-}"

echo "Starting AgileX Piper driver"
echo "  can_port: ${can_port}"
echo "  auto_enable: ${auto_enable}"
echo "  gripper_exist: ${gripper_exist}"
echo "  gripper_val_mutiple: ${gripper_val_mutiple}"
echo "  piper_sdk_root: ${piper_sdk_root}"
echo "  python_can_site: ${python_can_site}"
echo "  driver: ${piper_driver_executable}"

exec "${piper_driver_executable}" --ros-args \
  -p "can_port:=${can_port}" \
  -p "auto_enable:=${auto_enable}" \
  -p "gripper_exist:=${gripper_exist}" \
  -p "gripper_val_mutiple:=${gripper_val_mutiple}"
