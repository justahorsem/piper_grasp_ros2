import json
from types import SimpleNamespace

import numpy as np
import pytest

from robot_grasp_ros2.distributed_utils import grasp_plan_to_msg
from robot_grasp_ros2.robot_executor_node import RobotExecutorNode
from src.grasping.models import GraspCandidate, GraspPlan
from src.robot.types import EndPoseMMDeg


def test_named_pose_timeout_reads_configured_parameter(monkeypatch):
    node = RobotExecutorNode.__new__(RobotExecutorNode)
    monkeypatch.setattr(
        node,
        "get_parameter",
        lambda name: SimpleNamespace(value=22.5 if name == "named_pose_timeout_s" else None),
    )

    assert RobotExecutorNode._named_pose_timeout_s(node) == 22.5


def test_plan_pose_timeout_reads_configured_parameter(monkeypatch):
    node = RobotExecutorNode.__new__(RobotExecutorNode)
    monkeypatch.setattr(
        node,
        "get_parameter",
        lambda name: SimpleNamespace(value=27.5 if name == "plan_pose_timeout_s" else None),
    )

    assert RobotExecutorNode._plan_pose_timeout_s(node) == 27.5


def test_ensure_robot_ready_reenables_connected_robot(monkeypatch):
    class DummyRobot:
        def __init__(self):
            self.connect_calls = 0
            self.enable_calls = 0

        def connect(self):
            self.connect_calls += 1

        def enable(self):
            self.enable_calls += 1
            return True

    node = RobotExecutorNode.__new__(RobotExecutorNode)
    robot = DummyRobot()

    node._robot_connected = True
    monkeypatch.setattr(node, "_robot_client", lambda: robot)
    monkeypatch.setattr(node, "_auto_enable", lambda: True)

    RobotExecutorNode._ensure_robot_ready(node)

    assert robot.connect_calls == 0
    assert robot.enable_calls == 1
    assert node._robot_connected is True


def test_set_gripper_closed_raises_when_effort_wait_times_out(monkeypatch):
    class DummyRobot:
        def __init__(self):
            self.close_effort = None

        def close_gripper(self, effort_nm=None):
            self.close_effort = effort_nm

        def wait_for_gripper_effort(self, target_effort_nm, timeout_s):
            return False

    node = RobotExecutorNode.__new__(RobotExecutorNode)
    robot = DummyRobot()

    node._moveit_ik = None
    monkeypatch.setattr(node, "_robot_client", lambda: robot)
    monkeypatch.setattr(node, "_default_gripper_close_effort_nm", lambda: 0.6)

    with pytest.raises(TimeoutError, match="close gripper wait timeout"):
        RobotExecutorNode._set_gripper_closed(node)

    assert robot.close_effort == 0.6


def test_set_gripper_closed_locks_moveit_gripper_after_effort_reached(monkeypatch):
    class DummyRobot:
        def close_gripper(self, effort_nm=None):
            self.close_effort = effort_nm

        def wait_for_gripper_effort(self, target_effort_nm, timeout_s):
            return True

    class DummyMoveIt:
        def __init__(self):
            self.locked = None

        def lock_gripper_command(self, *, position_m, effort_nm):
            self.locked = (position_m, effort_nm)

    node = RobotExecutorNode.__new__(RobotExecutorNode)
    robot = DummyRobot()
    moveit = DummyMoveIt()

    node._moveit_ik = moveit
    monkeypatch.setattr(node, "_robot_client", lambda: robot)
    monkeypatch.setattr(node, "_default_gripper_close_effort_nm", lambda: 0.6)

    RobotExecutorNode._set_gripper_closed(node)

    assert moveit.locked == (0.0, 0.6)


def test_execute_grasp_plan_returns_execution_trace(monkeypatch):
    node = RobotExecutorNode.__new__(RobotExecutorNode)

    monkeypatch.setattr(node, "_reset_interrupt_flags", lambda: None)
    monkeypatch.setattr(node, "_ensure_robot_ready", lambda: None)
    monkeypatch.setattr(node, "_enable_pregrasp", lambda: True)
    monkeypatch.setattr(node, "_default_speed", lambda: 35.0)
    monkeypatch.setattr(node, "_default_gripper_open_mm", lambda: 70.0)
    monkeypatch.setattr(node, "_default_gripper_close_effort_nm", lambda: 0.6)
    monkeypatch.setattr(node, "_plan_pose_timeout_s", lambda: 12.0)
    monkeypatch.setattr(node, "_use_handoff_pose", lambda: False)
    monkeypatch.setattr(node, "_configured_pose", lambda _name: None)
    monkeypatch.setattr(node, "_publish_service_result", lambda _payload: None)

    feedback = {
        "feedback_pose_mm_deg": {
            "x_mm": 101.0,
            "y_mm": 202.0,
            "z_mm": 303.0,
            "roll_deg": 4.0,
            "pitch_deg": 5.0,
            "yaw_deg": 6.0,
        },
        "feedback_gripper": {
            "angle_mm": 70.0,
            "effort_nm": 0.2,
            "enabled": True,
        },
        "feedback_arm_status": "control_mode=CAN",
    }
    monkeypatch.setattr(node, "_capture_execution_feedback", lambda: dict(feedback))

    def fake_move_pose_sync(*, name, pose, speed_percent, timeout_s):
        return pose

    monkeypatch.setattr(node, "_move_pose_sync", fake_move_pose_sync)
    monkeypatch.setattr(node, "_set_gripper_open", lambda: None)
    monkeypatch.setattr(node, "_set_gripper_closed", lambda: None)

    pose = EndPoseMMDeg(100.0, 200.0, 300.0, 1.0, 2.0, 3.0)
    candidate = GraspCandidate(
        instance_index=0,
        score=0.95,
        width_m=0.04,
        depth_m=0.02,
        translation_camera_m=(0.1, 0.2, 0.3),
        rotation_camera=np.eye(3),
        object_center_camera_m=None,
        center_offset_m=None,
        raw_grasp=None,
    )
    plan = GraspPlan(
        candidate=candidate,
        target_base_m=(0.1, 0.2, 0.3),
        target_rpy_deg=(1.0, 2.0, 3.0),
        pregrasp_base_m=(0.1, 0.2, 0.35),
        grasp_base_m=(0.1, 0.2, 0.3),
        retreat_base_m=(0.1, 0.2, 0.4),
        within_workspace=True,
        workspace_violations=[],
    )
    request = SimpleNamespace(
        run_id="run-123",
        execute=True,
        move_home_after=False,
        plan=grasp_plan_to_msg(plan),
    )
    response = SimpleNamespace(success=False, message="", execution_json="")

    result = RobotExecutorNode._handle_execute_grasp_plan(node, request, response)
    payload = json.loads(result.execution_json)

    assert result.success is True
    assert payload["status"] == "ok"
    assert [step["step_name"] for step in payload["execution_trace"]] == [
        "open_gripper",
        "pregrasp",
        "grasp",
        "target",
        "close_gripper",
        "retreat",
    ]
    assert payload["execution_trace"][0]["feedback_gripper"]["angle_mm"] == 70.0
    assert payload["execution_trace"][3]["feedback_pose_mm_deg"]["z_mm"] == 303.0


def test_execute_grasp_plan_dry_run_returns_waypoint_validation_details(monkeypatch):
    node = RobotExecutorNode.__new__(RobotExecutorNode)

    monkeypatch.setattr(node, "_reset_interrupt_flags", lambda: None)
    monkeypatch.setattr(node, "_ensure_robot_ready", lambda: None)
    monkeypatch.setattr(node, "_publish_service_result", lambda _payload: None)
    monkeypatch.setattr(
        node,
        "_validate_grasp_plan_kinematics",
        lambda _plan: {
            "robot_validation_result": "rejected_by_robot_validation",
            "robot_validation_stage": "grasp",
            "ik_error_type": "timeout",
            "ik_error_message": "MoveIt IK request timed out: /compute_ik",
            "validated_waypoints": ["pregrasp"],
            "waypoint_results": [
                {"stage": "pregrasp", "status": "ok"},
                {
                    "stage": "grasp",
                    "status": "failed",
                    "ik_error_type": "timeout",
                    "ik_error_message": "MoveIt IK request timed out: /compute_ik",
                },
            ],
        },
    )

    candidate = GraspCandidate(
        instance_index=0,
        score=0.95,
        width_m=0.04,
        depth_m=0.02,
        translation_camera_m=(0.1, 0.2, 0.3),
        rotation_camera=np.eye(3),
        object_center_camera_m=None,
        center_offset_m=None,
        raw_grasp=None,
    )
    plan = GraspPlan(
        candidate=candidate,
        target_base_m=(0.1, 0.2, 0.3),
        target_rpy_deg=(1.0, 2.0, 3.0),
        pregrasp_base_m=(0.1, 0.2, 0.35),
        grasp_base_m=(0.1, 0.2, 0.3),
        retreat_base_m=(0.1, 0.2, 0.4),
        within_workspace=True,
        workspace_violations=[],
    )
    request = SimpleNamespace(
        run_id="run-dry",
        execute=False,
        move_home_after=False,
        plan=grasp_plan_to_msg(plan),
    )
    response = SimpleNamespace(success=False, message="", execution_json="")

    result = RobotExecutorNode._handle_execute_grasp_plan(node, request, response)
    payload = json.loads(result.execution_json)

    assert result.success is False
    assert payload["robot_validation_stage"] == "grasp"
    assert payload["ik_error_type"] == "timeout"
    assert payload["waypoint_results"][0]["stage"] == "pregrasp"
