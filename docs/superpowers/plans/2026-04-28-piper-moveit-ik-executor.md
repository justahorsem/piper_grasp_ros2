# Piper MoveIt IK Executor Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Route `robot_executor` pose moves through ROS-side MoveIt IK and then execute the resulting joint target on the live Piper joint command topic, without globally replacing the existing `/pos_cmd` path.

**Architecture:** Keep `Ros2PiperClient` as the existing default robot transport. Add a `MoveItIkExecutor` helper in `src/robot/` that calls MoveIt's `/compute_ik` service, seeds the request from live `/joint_states_feedback`, and publishes a full-arm `JointState` command to `joint_ctrl_single`. `robot_executor_node` gets a parameter-gated branch so only `MovePoseCommand` in the executor uses the new path when enabled.

**Tech Stack:** ROS 2 Jazzy, `rclpy`, `moveit_msgs`, `moveit_configs_utils`, `sensor_msgs`, `geometry_msgs`, Piper ROS joint command topic.

---

### Task 1: Add regression tests for MoveIt IK command shaping

**Files:**
- Create: `test/test_moveit_ik_executor.py`
- Test: `test/test_moveit_ik_executor.py`

- [ ] **Step 1: Write the failing test**

```python
from src.robot.moveit_ik import (
    clamp_joint_command_speed,
    extract_arm_joint_positions,
    make_joint_command_payload,
)


def test_extract_arm_joint_positions_orders_solution_by_joint_name():
    names = ["joint3", "joint1", "joint6", "joint2", "joint5", "joint4", "joint7"]
    positions = [0.3, 0.1, 0.6, 0.2, 0.5, 0.4, 0.07]

    ordered = extract_arm_joint_positions(names, positions)

    assert ordered == [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]


def test_make_joint_command_payload_preserves_gripper_and_speed():
    payload = make_joint_command_payload(
        arm_joint_positions=[0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        gripper_position=0.07,
        speed_percent=12.0,
        gripper_effort=1.2,
    )

    assert payload["name"] == ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"]
    assert payload["position"] == [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.07]
    assert payload["velocity"] == [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 12.0]
    assert payload["effort"] == [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.2]


def test_clamp_joint_command_speed_stays_within_driver_range():
    assert clamp_joint_command_speed(-5.0) == 1.0
    assert clamp_joint_command_speed(20.0) == 20.0
    assert clamp_joint_command_speed(150.0) == 100.0
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/usr/bin/python3 -m pytest /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/test/test_moveit_ik_executor.py -q`
Expected: FAIL with `ModuleNotFoundError` or missing symbol errors for `src.robot.moveit_ik`

- [ ] **Step 3: Write minimal implementation**

```python
ARM_JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


def extract_arm_joint_positions(names, positions):
    mapping = dict(zip(names, positions))
    return [float(mapping[name]) for name in ARM_JOINT_NAMES]


def clamp_joint_command_speed(speed_percent):
    return max(1.0, min(100.0, float(speed_percent)))


def make_joint_command_payload(*, arm_joint_positions, gripper_position, speed_percent, gripper_effort):
    return {
        "name": [*ARM_JOINT_NAMES, "gripper"],
        "position": [*arm_joint_positions, float(gripper_position)],
        "velocity": [0.0] * 6 + [clamp_joint_command_speed(speed_percent)],
        "effort": [0.0] * 6 + [float(gripper_effort)],
    }
```

- [ ] **Step 4: Run test to verify it passes**

Run: `/usr/bin/python3 -m pytest /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/test/test_moveit_ik_executor.py -q`
Expected: PASS

### Task 2: Implement MoveIt IK executor helper

**Files:**
- Create: `src/robot/moveit_ik.py`
- Modify: `src/robot/__init__.py`
- Test: `test/test_moveit_ik_executor.py`

- [ ] **Step 1: Extend the failing test with ROS-free helper coverage**

```python
from src.robot.types import EndPoseMMDeg
from src.robot.moveit_ik import pose_to_quaternion_xyzw


def test_pose_to_quaternion_xyzw_returns_unit_quaternion():
    quat = pose_to_quaternion_xyzw(EndPoseMMDeg(1.0, 2.0, 3.0, 180.0, 0.0, 0.0))
    assert len(quat) == 4
    assert abs(sum(v * v for v in quat) - 1.0) < 1e-6
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/usr/bin/python3 -m pytest /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/test/test_moveit_ik_executor.py -q`
Expected: FAIL on missing `pose_to_quaternion_xyzw`

- [ ] **Step 3: Implement the helper**

```python
@dataclass(slots=True)
class MoveItIkConfig:
    ik_service: str = "/compute_ik"
    joint_state_topic: str = "/joint_states_feedback"
    joint_command_topic: str = "/joint_ctrl_single"
    group_name: str = "arm"
    ik_link_name: str = "link6"
    base_frame: str = "base_link"
    timeout_s: float = 1.0


class MoveItIkExecutor:
    def __init__(self, node, config=None):
        ...

    def execute_pose(self, pose, speed_percent):
        joint_positions = self.compute_ik(pose)
        self.publish_joint_command(joint_positions, speed_percent)

    def compute_ik(self, pose):
        ...
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `/usr/bin/python3 -m pytest /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/test/test_moveit_ik_executor.py -q`
Expected: PASS

### Task 3: Gate `robot_executor` pose execution through MoveIt IK

**Files:**
- Modify: `robot_grasp_ros2/robot_executor_node.py`
- Test: `test/test_moveit_ik_executor.py`

- [ ] **Step 1: Add a failing strategy-selection test**

```python
def test_moveit_pose_mode_rejects_non_ros2_backend():
    ...
```

Minimal expectation: a helper raises when MoveIt mode is enabled without the `ros2` backend.

- [ ] **Step 2: Run test to verify it fails**

Run: `/usr/bin/python3 -m pytest /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/test/test_moveit_ik_executor.py -q`
Expected: FAIL because the guard/helper does not exist yet

- [ ] **Step 3: Implement the executor branch**

```python
self.declare_parameter("pose_execution_mode", "direct")

if isinstance(cmd, MovePoseCommand) and self._pose_execution_mode() == "moveit_ik":
    self._ensure_moveit_pose_mode_ready()
    self._moveit_ik_executor().execute_pose(cmd.pose, speed)
    self._wait_pose_with_interrupt(cmd)
    executed_commands.append(cmd.name)
    return
```

Behavior:
- only affect `MovePoseCommand`
- only allow `robot_backend=ros2`
- keep gripper open/close and stop behavior unchanged
- keep `/pos_cmd` direct path as default fallback

- [ ] **Step 4: Run focused tests**

Run: `/usr/bin/python3 -m pytest /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/test/test_motion_tolerances.py /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/test/test_moveit_ik_executor.py -q`
Expected: PASS

### Task 4: Add a local MoveIt IK launch entrypoint and package dependencies

**Files:**
- Create: `launch/piper_moveit_ik.launch.py`
- Create: `scripts/run_piper_moveit_ik.sh`
- Modify: `package.xml`
- Modify: `README.md`
- Modify: `docs/CURRENT_STATUS.md`
- Modify: `docs/DISTRIBUTED_RUNBOOK.md`

- [ ] **Step 1: Add launch and script references that fail without implementation**

Documented command target:

```bash
./scripts/run_piper_moveit_ik.sh
```

- [ ] **Step 2: Implement the launch**

```python
moveit_config = (
    MoveItConfigsBuilder("piper")
    .robot_description(file_path=..., mappings={"initial_positions_file": ...})
    .robot_description_semantic(file_path=...)
    .robot_description_kinematics(file_path=...)
    .joint_limits(file_path=...)
    .trajectory_execution(file_path=..., moveit_manage_controllers=False)
    .planning_pipelines(pipelines=["ompl"])
    .to_moveit_configs()
)
```

The launch only needs `move_group` for `/compute_ik`; no fake ros2_control or RViz requirement.

- [ ] **Step 3: Update package metadata and docs**

Add runtime dependencies:
- `moveit_msgs`
- `moveit_configs_utils`
- `moveit_ros_move_group`

Document:
- start `run_piper_driver.sh`
- start `run_piper_moveit_ik.sh`
- run `robot_executor` with `-p pose_execution_mode:=moveit_ik`

- [ ] **Step 4: Run build verification**

Run: `bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/justahorse/Document/robot_ros/piper_ros_humble/install_jazzy_sys/setup.bash && cd /home/justahorse/Document/robot_ros/grasp_ros && colcon build --packages-select robot_grasp_ros2'`
Expected: exit 0

### Task 5: Verify the regression and the new runtime path

**Files:**
- No new files

- [ ] **Step 1: Run the focused Python tests**

Run: `/usr/bin/python3 -m pytest /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/test/test_motion_tolerances.py /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/test/test_moveit_ik_executor.py -q`
Expected: PASS

- [ ] **Step 2: Run the package build again from the workspace root**

Run: `bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/justahorse/Document/robot_ros/piper_ros_humble/install_jazzy_sys/setup.bash && cd /home/justahorse/Document/robot_ros/grasp_ros && colcon build --packages-select robot_grasp_ros2'`
Expected: exit 0

- [ ] **Step 3: If live verification is safe, check the new services/nodes**

Run:

```bash
./scripts/run_piper_driver.sh
./scripts/run_piper_moveit_ik.sh
./scripts/ros2_system.sh service call /robot_executor/get_state robot_grasp_msgs/srv/GetRobotState "{}"
```

Expected:
- `/compute_ik` exists while `move_group` is up
- `get_state` still succeeds
- `robot_executor` can be launched with `pose_execution_mode:=moveit_ik`
