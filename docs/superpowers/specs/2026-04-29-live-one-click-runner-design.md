# Live One-Click Runner Design

## Goal

Provide a single entrypoint for the real-robot workstation that:

- starts Piper driver
- starts MoveIt IK
- starts the distributed grasp stack in `ros2 + moveit_ik + execute` mode
- opens RViz
- waits for readiness before issuing the first grasp request
- keeps the stack alive after the first run

## Scope

Add:

- `scripts/run_live_grasp_one_click.sh`
- `robot_grasp_ros2/live_grasp_one_click.py`

Update:

- `README.md`
- `docs/DISTRIBUTED_RUNBOOK.md`
- `docs/CURRENT_STATUS.md`

## Key Decisions

### Explicit trigger after readiness

The runner must not pass `--prompt` into `run_distributed_stack_graspnet.sh` for startup-time auto execution.

Instead it must:

1. start driver, MoveIt IK, distributed stack, and RViz
2. wait for `/compute_ik`
3. wait for `/grasp_pipeline/probe`
4. only then call `run_pipeline_service.sh <prompt>`

Reason:

- avoids firing the first task during `move_group` warm-up
- keeps the first run aligned with the same service path used in manual operation
- makes failures easier to classify as readiness vs. execution

### Ownership model

The one-click runner is a supervisor around existing scripts, not a replacement for them.

It reuses:

- `run_piper_driver.sh`
- `run_piper_moveit_ik.sh`
- `run_distributed_stack_graspnet.sh`
- `open_distributed_rviz.sh`
- `run_pipeline_service.sh`

### Failure behavior

- if conflicting live processes already exist, fail fast
- if any child exits during startup or steady state, stop and surface the wrapper log path
- if readiness times out, stop and surface the wrapper log path
- if the first trigger fails, stop and surface the wrapper log path

### Steady-state behavior

After the first trigger is accepted:

- keep the driver, MoveIt IK, distributed stack, and RViz alive
- allow repeated manual calls to `run_pipeline_service.sh`
- stop everything together on `Ctrl+C`

## Verification

Add a regression test that locks:

- default prompt `cup`
- explicit post-probe trigger path
- distributed launch args include `--execute`
- distributed launch args do not include `--prompt`
