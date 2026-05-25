import json

from robot_grasp_ros2.pipeline_orchestrator_node import PipelineOrchestratorNode


def test_write_run_artifacts_writes_execution_trace_file(tmp_path):
    node = PipelineOrchestratorNode.__new__(PipelineOrchestratorNode)
    artifact_root = tmp_path / "distributed_runs"
    run_id = "run-456"

    node._artifact_root_dir = lambda: artifact_root
    node._run_artifact_dir = lambda incoming_run_id: artifact_root / incoming_run_id

    result_payload = {
        "status": "ok",
        "prompt": "cup",
        "scene_id": "scene-1",
        "execution": {
            "status": "ok",
            "execution_trace": [
                {
                    "step_name": "grasp",
                    "command_type": "move_pose",
                    "success": True,
                }
            ],
        },
    }

    artifact_dir = PipelineOrchestratorNode._write_run_artifacts(
        node,
        run_id=run_id,
        request_payload={"run_id": run_id},
        cycle_records=[],
        result_payload=result_payload,
    )

    trace_payload = json.loads((artifact_dir / "execution_trace.json").read_text(encoding="utf-8"))
    final_payload = json.loads((artifact_dir / "final_result.json").read_text(encoding="utf-8"))

    assert trace_payload["run_id"] == run_id
    assert trace_payload["execution_trace"][0]["step_name"] == "grasp"
    assert "execution_trace" not in final_payload["execution"]


def test_write_run_artifacts_writes_candidate_validation_file(tmp_path):
    node = PipelineOrchestratorNode.__new__(PipelineOrchestratorNode)
    artifact_root = tmp_path / "distributed_runs"
    run_id = "run-789"

    node._artifact_root_dir = lambda: artifact_root
    node._run_artifact_dir = lambda incoming_run_id: artifact_root / incoming_run_id

    result_payload = {
        "status": "ok",
        "prompt": "cup",
        "scene_id": "scene-2",
        "candidate_validation": [
            {
                "candidate_index": 0,
                "selection_result": "rejected_by_robot_validation",
                "robot_validation_stage": "grasp",
                "ik_error_type": "timeout",
            },
            {
                "candidate_index": 1,
                "selection_result": "selected_for_execution",
                "robot_validation_result": "accepted",
            },
        ],
    }

    artifact_dir = PipelineOrchestratorNode._write_run_artifacts(
        node,
        run_id=run_id,
        request_payload={"run_id": run_id},
        cycle_records=[],
        result_payload=result_payload,
    )

    validation_payload = json.loads((artifact_dir / "candidate_validation.json").read_text(encoding="utf-8"))
    final_payload = json.loads((artifact_dir / "final_result.json").read_text(encoding="utf-8"))

    assert validation_payload["run_id"] == run_id
    assert validation_payload["candidate_validation"][0]["robot_validation_stage"] == "grasp"
    assert validation_payload["candidate_validation"][1]["selection_result"] == "selected_for_execution"
    assert "candidate_validation" not in final_payload
