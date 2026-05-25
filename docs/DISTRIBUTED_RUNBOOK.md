# Distributed Runbook

本文档描述 `robot_grasp_ros2` 当前推荐的分布式运行方式。

适用范围：

- 同机多进程验证
- 后续拆分成 Robot Host / Vision Host / Operator Host 的多机部署
- 当前本机的 Jazzy + system Python + conda external worker 运行时

## 1. 运行前必须知道的两件事

### 1.1 当前推荐主线是分布式模式

当前推荐主线由四个节点组成：

1. `/grasp_pipeline`
2. `/camera_server`
3. `/vision_worker`
4. `/robot_executor`

单节点模式仍保留，但现在只是兼容 / 调试路径。

### 1.2 这台机器必须区分两套 shell

1. 运行 ROS 节点的 shell
   - ROS 节点实际用系统 Python
   - 但运行环境统一通过 `scripts/ros_env_graspnet.sh`
2. 跑 `ros2` CLI 的 shell
   - 统一通过 `scripts/ros2_system.sh`
3. 跑 AgileX Piper 驱动
   - 统一通过 `scripts/run_piper_driver.sh`
4. 跑 ROS 侧 MoveIt IK 包装层
   - 统一通过 `scripts/run_piper_moveit_ik.sh`

原因：

- Jazzy 的 `rclpy` 只能跟系统 Python 一起工作
- `SAM3 + GraspNet + Open3D + pyrealsense2` 仍在 `sam3_grasp_piper` 里
- 当前做法是让 `camera_server` 和 `vision_worker` 调 conda worker 子进程
- 把两套运行时混在一个 shell 里，容易触发 `_rclpy_pybind11` 导入失败

### 1.3 `SAM3` 权重优先走本地文件

当前仓库默认假设本机存在本地 `SAM3` checkpoint：

- `/home/justahorse/Document/sam3.pt`

现在的默认行为是：

- `scripts/ros_env_graspnet.sh` 会导出 `SAM3_CHECKPOINT`
- `vision_worker` / `external_inference_worker` / 单节点入口 preflight 都会优先解析本地 `SAM3` 权重
- 只有在本地找不到权重时，`SAM3` 才会回退到 Hugging Face 下载

注意：

- 当前机器环境里存在 `ALL_PROXY=socks://127.0.0.1:7897/`
- 现有 `httpx` / `huggingface_hub` 组合下，这个代理配置可能直接导致下载初始化失败
- 因此在这台机器上，分布式联调默认不要依赖在线下载 `SAM3`

## 2. 目录与产物约定

当前有两类重要目录：

1. 分布式 session 日志
   - `grasp_ros/log/distributed/<timestamp>/`
   - 里面是每个节点的日志文件
2. 单次 run 结构化产物
   - `grasp_ros/log/distributed_runs/<run_id>/`
   - 当前至少包含：
     - `request.json`
     - `cycles.json`
     - `final_result.json`

辅助脚本：

- `./scripts/show_last_distributed_snapshot.sh`
- `./scripts/show_last_run_artifact.sh`

## 3. 构建要求

只有在以下情况才需要重新 `colcon build`：

- 修改了 `robot_grasp_msgs/msg`
- 修改了 `robot_grasp_msgs/srv`
- 修改了 `robot_grasp_msgs/action`
- 想让 `install/` 的安装产物同步更新

推荐构建命令：

```bash
env -u CONDA_DEFAULT_ENV -u CONDA_EXE -u CONDA_PREFIX -u CONDA_PROMPT_MODIFIER -u CONDA_PYTHON_EXE -u CONDA_SHLVL \
  PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  bash -lc '
    source /opt/ros/jazzy/setup.bash
    source /home/justahorse/Document/robot_ros/piper_ros_humble/install_jazzy_sys/setup.bash
    cd /home/justahorse/Document/robot_ros/grasp_ros
    colcon build --symlink-install --cmake-clean-cache \
      --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPython_EXECUTABLE=/usr/bin/python3
  '
```

原因：

- 如果直接在 conda 污染的 shell 里 `colcon build`，`rosidl_adapter` 可能会错误使用 conda Python
- 当前 workspace 已经验证需要用 `/usr/bin/python3` 重新生成消息代码

## 4. 同机分布式最短用法

### 4.1 启动整套分布式节点

终端 A：

```bash
source /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/scripts/ros_env_graspnet.sh
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_distributed_stack_graspnet.sh --robot-backend fake
```

默认行为：

- 四个节点同时启动
- 终端保持占用是正常行为
- 按 `Ctrl+C` 会一起停掉四个节点
- session 日志写到 `grasp_ros/log/distributed/<timestamp>/`
- 如果旧 distributed 栈还活着，脚本会拒绝再次启动

自动带 prompt 的例子：

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend fake --prompt cup
```

真机执行例子：

```bash
./scripts/run_piper_driver.sh
```

另一个终端：

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --prompt cup --execute --enable-pregrasp
```

如果要让 `robot_executor` 的位姿执行走 ROS 侧 MoveIt IK，再开一个终端：

```bash
./scripts/run_piper_moveit_ik.sh
```

然后用：

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --pose-execution-mode moveit_ik --prompt cup
```

启用 distributed precenter：

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --prompt cup --execute --precenter
```

注意：

- `robot_backend=ros2` 但不带 `--execute` 时，当前 orchestrator 仍会先走 observation pose
- 所以任何 `ros2` 真机联调前，都先单独启动 `run_piper_driver.sh`，确认 `/arm_status` 和 `/enable_srv`
- 如果使用 `moveit_ik`，还要先确认 `run_piper_moveit_ik.sh` 已启动并暴露 `/compute_ik`

### 4.2 做健康检查

终端 B：

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/ros2_system.sh service call /grasp_pipeline/probe std_srvs/srv/Trigger "{}"
```

如果返回成功，说明至少已经验证：

- 四个节点存在
- orchestrator 能打通内部服务
- `robot_executor/get_state` 至少能返回当前后端状态

### 4.2.1 当前这台机器的桌面几何参数

2026-04-28 的真机 distributed 回归已经确认，本机如果沿用：

- `table_z_m=0.0`
- `workspace_z=[0.0, 0.60]` 或更高下界

会把真实桌面上的杯子候选稳定过滤成 `no_candidate`。

当前已验证能放出有效候选的一组参数是：

- `table_z_m = -0.17`
- `min_gripper_table_clearance_m = 0.03`
- `workspace_z = [-0.15, 0.60]`

这组值现在已经写进：

- `config/distributed/pipeline_orchestrator.params.yaml`

如果后面更换桌面高度、底座安装高度或相机安装姿态，优先改这几个参数，而不是先怀疑 `SAM3` 或 `GraspNet`。

另外，当前 distributed `robot_executor` 默认还带一个观察位稳定窗口：

- `pose_goal_hold_s = 0.8`

作用：

- 在 `moveit_ik` 首次判定“到位”之后，继续短时间重发同一目标
- 避免机械臂刚到 observation pose 就立刻发生短暂漂移，导致下一步采图视角不稳定

### 4.2.2 当前机器最短真机联调步骤

如果你要“一键拉起真机栈并自动打第一枪”，现在最推荐先用：

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_live_grasp_one_click.sh
```

默认行为：

- 默认 prompt 为 `cup`
- 自动启动 driver、MoveIt IK、distributed stack 和 RViz
- 自动等待 `/compute_ik` 和 `/grasp_pipeline/probe`
- 只在 readiness 通过后才调用 `run_pipeline_service.sh`
- 首次任务触发后整套栈保持常驻

常用参数：

```bash
./scripts/run_live_grasp_one_click.sh bowl
./scripts/run_live_grasp_one_click.sh cup --confirm
./scripts/run_live_grasp_one_click.sh cup --enable-pregrasp --precenter
./scripts/run_live_grasp_one_click.sh cup --no-rviz
```

如果要一键清理当前真机联调进程：

```bash
./scripts/clear_live_grasp_nodes.sh --dry-run
./scripts/clear_live_grasp_nodes.sh
```

关键语义：

- 新脚本不会把 `prompt` 通过 distributed `--prompt` 做启动即执行
- 它会先等待 `/compute_ik` 与 `/grasp_pipeline/probe` 都 ready
- 如果整套 driver / MoveIt IK / distributed / RViz 已经在跑，它会直接复用现有进程
- 如果只残留半套 distributed 节点，它会继续拒绝，避免新旧节点混跑
- wrapper 日志落到 `grasp_ros/log/one_click/<timestamp>/`
- distributed 子节点日志仍按原路径落到 `grasp_ros/log/distributed/<timestamp>/`

如果你要手动分终端控制每个组件，继续按下面 4 终端方式操作：

 推荐固定开 4 个终端：

1. 终端 A，启动驱动

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_piper_driver.sh
```

2. 终端 B，启动 MoveIt IK

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_piper_moveit_ik.sh
```

3. 终端 C，启动 distributed 主线

```bash
source /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/scripts/ros_env_graspnet.sh
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --pose-execution-mode moveit_ik
```

4. 终端 D，健康检查和触发任务

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/ros2_system.sh service call /grasp_pipeline/probe std_srvs/srv/Trigger "{}"
./scripts/run_pipeline_service.sh cup
./scripts/show_last_run_artifact.sh
```

### 4.2.3 当前结果怎么读

当前这台机器上，`show_last_run_artifact.sh` 的结果大致按下面理解：

- `status=ok` 或 `status=completed`
  - 当前帧已经有有效候选
  - 可以继续做执行链路验证
- `status=no_candidate` 且 diagnostics 里含 `no grasp after mask filtering`
  - 当前帧的问题在 mask 和 scene grasp 的重叠质量
  - 优先重拍一帧、调整 prompt、换物体位置或观察位
- `status=no_candidate` 且 diagnostics 里含 `workspace`、`table_z_m`、`tool_lowest_z`
  - 说明桌面几何参数没对上
  - 先确认 distributed 栈是否吃到了当前 YAML，再考虑改参数
- `status=failed`
  - 先看 `final_result.json.summary`
  - 如果是启动类错误，优先检查：
    - `/arm_status`
    - `/compute_ik`
    - `SAM3_CHECKPOINT`
    - `can0`
  - 如果 summary 里已经出现 `selected fallback candidate[...]`
    - 说明视觉 top-1 被 robot validation 拒绝了
    - 下一步不要只看最终 plan，要继续看 `candidate_validation.json`

补充说明：

- 当前 `show_last_run_artifact.sh` 默认只打印：
  - `request.json`
  - `cycles.json`
  - `final_result.json`
- 如果要排查 top-1 为什么被 IK 拒绝，还要手动打开：
  - `grasp_ros/log/distributed_runs/<run_id>/candidate_validation.json`
  - `grasp_ros/log/distributed_runs/<run_id>/execution_trace.json`

### 4.3 触发一次任务

最推荐方式：

```bash
./scripts/run_pipeline_service.sh cup
```

这条脚本会做两件事：

1. 设置 `/grasp_pipeline` 的 `prompt`
2. 调用 `/grasp_pipeline/run`

重要说明：

- `/grasp_pipeline/run` 目前仍然是 `std_srvs/srv/Trigger`
- 它不会从 request 里拿 prompt
- 不要把“service call 成功”理解成“已经抓取成功”

如果你一定要手动执行，顺序必须是：

```bash
./scripts/ros2_system.sh param set /grasp_pipeline prompt cup
./scripts/ros2_system.sh service call /grasp_pipeline/run std_srvs/srv/Trigger "{}"
```

### 4.4 先出 plan，再人工确认执行

先启动：

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --prompt cup --execute --confirm
```

语义如下：

1. orchestrator 先执行 `capture -> analyze -> plan`
2. 如果有有效候选，状态进入 `awaiting_confirmation`
3. 此时不会立刻调用执行器
4. 外部显式确认后才真正执行

确认执行：

```bash
./scripts/confirm_pipeline_service.sh
```

拒绝这次计划：

```bash
./scripts/reject_pipeline_service.sh
```

### 4.5 看运行结果

查看当前 topic：

```bash
./scripts/ros2_system.sh topic echo /grasp_pipeline/status
./scripts/ros2_system.sh topic echo /grasp_pipeline/result_json
./scripts/ros2_system.sh topic echo /grasp_pipeline/diagnostics
```

更推荐的回看方式：

```bash
./scripts/show_last_distributed_snapshot.sh
./scripts/show_last_run_artifact.sh
```

如果你要专门排查“为什么 top-1 没被执行”，建议固定按下面顺序看：

1. `final_result.json`
   - 看最终 `status`
   - 看 `summary` 是否出现 `selected fallback candidate[...]`
   - 看 `candidate` 和 `plan`，确认最终落到哪个 fallback
2. `candidate_validation.json`
   - 找 `candidate_index=0`
   - 看 `selection_result`
   - 看 `robot_validation_stage`
   - 看 `ik_error_type`
   - 看 `ik_error_message`
   - 看 `waypoint_results`
3. `execution_trace.json`
   - 只有最终真的执行了才需要看
   - 它表示执行层逐步下发后的真实回读，不是 top-k 的 IK 预校验

字段口径：

- `translation_camera_m`
  - 这是视觉候选在相机系下的位置，不等于真正失败的机械臂位姿
- `target_base_m / pregrasp_base_m / grasp_base_m / retreat_base_m`
  - 这是 candidate 经过规划后的 base 系执行位姿
  - 当前语义是：
    - `grasp`: 预接触位
    - `target`: 实际接触 / 闭爪位
    - `retreat`: 抓后抬升位
- `robot_validation_stage`
  - 表示当前 candidate 第一个失败的 waypoint
- `ik_error_type`
  - 当前至少会区分：
    - `timeout`
    - `no_ik_solution`
    - `ik_error`
- `selection_result`
  - 当前至少会看到：
    - `rejected_by_robot_validation`
    - `selected_for_execution`

当前 waypoint 顺序：

- `enable_pregrasp=false` 时，按 `grasp -> target -> retreat` 校验
- `enable_pregrasp=true` 时，按 `pregrasp -> grasp -> target -> retreat` 校验
- 真机执行时，闭爪发生在 `target` 到位之后，不再发生在 `grasp` 之后

当前关键状态和结果 topic 已使用 transient-local QoS：

- `/grasp_pipeline/status`
- `/grasp_pipeline/summary`
- `/grasp_pipeline/diagnostics`
- `/grasp_pipeline/result_json`
- `/vision_worker/status`
- `/vision_worker/summary`
- `/vision_worker/result_json`
- `/robot_executor/status`
- `/robot_executor/result_json`
- `/camera_server/status`
- `/camera_server/latest/color`
- `/camera_server/latest/depth`
- `/camera_server/latest/camera_info`

## 5. RViz 可视化

### 5.1 打开方式

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/open_distributed_rviz.sh
```

这会加载：

- `rviz/distributed_grasp_pipeline.rviz`

### 5.2 当前应该订阅的话题

分布式模式下，RViz topic 由 `vision_worker_node` 发布，不是 `/grasp_pipeline/rviz/*`。

当前重点 topic：

- `/vision_worker/rviz/scene_pointcloud`
- `/vision_worker/rviz/instance_pointcloud`
- `/vision_worker/rviz/candidate_grasps`
- `/vision_worker/rviz/selected_grasp`
- `/vision_worker/rviz/plan_waypoints`
- `/vision_worker/rviz/candidate_markers`
- `/vision_worker/rviz/selected_grasp_markers`
- `/vision_worker/rviz/plan_markers`
- `/vision_worker/rviz/camera_transform`
- `/tf`

### 5.3 推荐的 RViz 设置

建议按这个顺序使用：

1. 默认 `Fixed Frame` 先设为 `camera_color_optical_frame`
2. 先启用：
   - `scene_pointcloud`
   - `instance_pointcloud`
   - `candidate_markers`
   - `selected_grasp_markers`
3. 跑过一次 pipeline 且 `/tf` 正常后，再切 `Fixed Frame=base_link`

补充说明：

- 如果结果是 `no_candidate`，`selected_grasp` 和 `plan_*` 为空是正常的
- 即使 `no_candidate`，点云 topic 仍应保留最后一次感知结果

## 6. 当前控制面语义

当前对外控制面：

- `/grasp_pipeline/run`
- `/grasp_pipeline/probe`
- `/grasp_pipeline/stop`
- `/grasp_pipeline/confirm`
- `/grasp_pipeline/reject`

当前系统语义：

- `execute=false`
  - 只做 `capture -> analyze -> plan/no_candidate`
- `execute=true`
  - executor 执行：
    - 可选 `pregrasp`
    - `grasp`
    - `retreat`
    - 可选 `handoff`
    - release
    - 可选 `home`
- `precenter=true`
  - orchestrator 会在最终规划前增加一个 centering loop
- `execute=true` 且 `confirm=true`
  - 先进入 `awaiting_confirmation`
  - 显式 confirm 后才执行

## 7. 推荐部署拓扑

### 7.1 同机验证

当前最稳：

- 一台机器起四个节点
- `robot_executor` 使用 `fake`
- 先验证 `capture -> analyze -> no_candidate/plan`

### 7.2 多机拆分

推荐角色：

1. Robot Host
   - `robot_executor_node`
   - `piper_ros`
   - 可选 `camera_server_node`
2. Vision Host
   - `vision_worker_node`
   - GPU
3. Operator Host
   - `pipeline_orchestrator_node`
   - RViz
   - 触发脚本

跨机前先保证：

- `ROS_DOMAIN_ID` 一致
- DDS 网卡配置固定
- 时间同步正常

## 8. 常见问题

### 8.1 `_rclpy_pybind11` 导入失败

原因通常是：

- 把 `graspnet` Python 3.10 overlay 和 system ROS CLI 混在同一个 shell

处理方式：

- 不要在 `source scripts/ros_env_graspnet.sh` 后直接执行 `ros2 ...`
- 统一改用：
  - `./scripts/ros2_system.sh ...`

### 8.2 `/grasp_pipeline/probe` 卡住或超时

优先检查：

- `new/log/distributed/<timestamp>/grasp_pipeline.log`
- `new/log/distributed/<timestamp>/camera_server.log`
- `new/log/distributed/<timestamp>/vision_worker.log`
- `new/log/distributed/<timestamp>/robot_executor.log`

### 8.3 任务被接受，但最后是 `no valid grasp candidate found`

这不是系统挂了，而是一次“正常完成但没有候选”的运行。

常见原因：

- prompt 不在视野里
- SAM3 没切出实例
- GraspNet 候选被筛光

### 8.4 `capture failed`

优先检查：

- RealSense 是否在线
- 相机是否被别的进程占用
- `camera_server.log`

### 8.5 真机执行没反应

优先检查：

- `piper_ros` 单臂节点是否已启动
- `can0` 是否存在
- `/end_pose` 是否持续更新
- `robot_executor` 是否切到了 `ros2` 后端

2026-04-08 本机已验证的最小真机链路：

- `./scripts/run_piper_driver.sh`
- 单独启动 `robot_executor_node --ros-args -p robot_backend:=ros2 -p auto_enable:=false`
- 第一次 `/robot_executor/get_state` 直接成功返回当前位姿和 `arm_status`

这说明当前如果“完全没反应”，应优先排查运行环境、节点未启动、CAN 或 topic 无数据，而不是继续假设 `get_state` 首次调用本身有已知缺陷。

### 8.6 `rviz2: command not found`

这是 RViz 没装，不是 pipeline 本身的问题。

## 9. 当前建议

如果你的目标是“先把系统用清楚”，建议固定顺序：

1. 跑 `./scripts/run_distributed_stack_graspnet.sh`
2. 跑 `/grasp_pipeline/probe`
3. 用 `./scripts/run_pipeline_service.sh cup` 触发任务
4. 用 `./scripts/show_last_distributed_snapshot.sh` 回看
5. 最后再开 RViz 看 `/vision_worker/rviz/*`

如果你的目标是“开始实机闭环”，建议顺序：

1. 保持分布式模式不变
2. 只把 `robot_executor` 从 `fake` 切到 `ros2`
3. 先把 `/robot_executor/get_state` 当作已通过基线，再单独验证 `/execute_named_pose`
4. 最后再打开 `--execute`

如果你切到了 `--pose-execution-mode moveit_ik`，还要补一条：

5. 先确认 `/compute_ik` 已存在，再验证 `/execute_named_pose`

当前 2026-04-28 的新证据：

- `run_piper_moveit_ik.sh` 已能稳定拉起最小 `move_group`
- `/compute_ik` 类型确认是 `moveit_msgs/srv/GetPositionIK`
- 本地 joint-limit override 对齐 live pose 后，对“当前回读位姿”和“z + 10 mm”做纯 IK 探针都已返回成功
- `robot_executor` 的 MoveIt IK 路径已补上独立 `ReentrantCallbackGroup`，避免 service 回调里收不到 `/joint_states_feedback`
- `robot_executor` 的 MoveIt IK 路径现在会在等待到位期间持续重发同一组 `joint_ctrl_single` 关节目标，避免“单发一帧但实机不动”
- 默认 `moveit_ik_timeout_s` 已提高到 `5.0`
- 真机上建议在 `run_piper_moveit_ik.sh` 启动后先预留约 `10s` 再发第一条 `moveit_ik` 命令
- 最新一次最小真机验证里，机械臂最终从 `z=169.502 mm` 抬到了 `z=178.684 mm`，距离原始 `+10 mm` 目标 `179.502 mm` 还差约 `0.818 mm`
- 隔离命名空间 `/verify_moveit` 的端到端验证里，`/execute_named_pose` 已让真实机械臂从 `z=182.751 mm` 抬到 `z=186.104 mm`

如果你现在看到的是 `MoveIt IK request timed out: /compute_ik`，优先检查：

- `run_piper_moveit_ik.sh` 起稳后是否已经预留了 warm-up 时间
- `robot_executor` 是否已使用带 `ReentrantCallbackGroup` 的最新安装产物
- `moveit_ik_timeout_s` 是否仍被外部参数覆盖成过小的值
