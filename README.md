# robot_grasp_ros2

`robot_grasp_ros2` 是 `old/robot_grasp` 的 ROS2 迁移工作区。当前这台机器的可用运行形态不是 Docker，也不是 Humble + py310 overlay，而是：

- ROS 2 Jazzy 节点运行在系统 Python
- `SAM3 + GraspNet + Open3D + pyrealsense2` 运行在 `sam3_grasp_piper` conda 环境
- 重型感知和 D435 采集通过外部 worker 子进程桥接回 ROS
- Piper 真机控制仍然走 `piper_ros`，不回退到旧抓取流程直接依赖 `piper_sdk`

当前主线已经明确：

- 推荐运行形态是分布式 ROS2 流程，不是单节点脚本
- 没有真机时，优先验证 `fake` 后端下的前半段数据流
- 真机控制只能经过 `piper_ros` / ROS2，不能回退到 `piper_sdk`
- 规划层继续使用 `mm/deg` 语义，ROS2 适配层负责 `mm/deg <-> m/rad`
- 本机默认优先使用本地 `SAM3` checkpoint，不依赖启动时在线下载

## 当前结论

截至 2026-04-08，仓库已经具备以下稳定基线：

- 分布式四节点主链路已落地：
  - `pipeline_orchestrator_node`
  - `camera_server_node`
  - `vision_worker_node`
  - `robot_executor_node`
- 分布式模式下已接通：
  - `/grasp_pipeline/run`
  - `/grasp_pipeline/probe`
  - `/grasp_pipeline/stop`
  - `/grasp_pipeline/confirm`
  - `/grasp_pipeline/reject`
- 在没有真机机械臂的情况下，`fake` 后端已经跑通：
  - `observation -> get_state -> capture -> analyze -> result_json -> rviz topics`
- 本机已实测打通：
  - `D435 capture -> external inference worker -> plan result`
  - `fake` 后端下完整一次分布式任务 `completed`
  - AgileX `piper_single_ctrl` 能在 `can0` 上发布 `/arm_status` 并暴露 `/enable_srv`
- 分布式运行产物会落盘到工作区：
  - `grasp_ros/log/distributed/<timestamp>/`
  - `grasp_ros/log/distributed_runs/<run_id>/`
- 单节点模式仍保留，但现在定位为兼容 / 对照 / 调试路径，不是推荐主线
- 真实机械臂执行链路已经具备前置条件，但还没有在本轮里做带运动的最终验收

## 文档导航

建议按下面的职责来读文档：

| 文档 | 作用 |
| --- | --- |
| `README.md` | 项目入口、快速上手、文档导航 |
| `docs/CURRENT_STATUS.md` | 当前可用基线、已验证证据、下一步建议 |
| `docs/DISTRIBUTED_RUNBOOK.md` | 分布式运行手册、常用命令、排障 |
| `docs/DISTRIBUTED_ARCHITECTURE.md` | 分布式架构、节点职责、接口边界 |
| `docs/MIGRATION_CONTRACT.md` | 迁移硬约束、分层边界、完成判定 |
| `docs/ENGINEERING_SPEC.md` | 代码规范、API 规范、运行约束 |
| `docs/MIGRATION_TODO.md` | 迁移 backlog、遗留项、参考记录 |
| `docs/ROBOT_COUPLING_MAP.md` | 旧工程机器人耦合点梳理 |
| `docs/PIPER_LOCAL_SIM.md` | 本机 Piper 非硬件仿真 / 模型调试说明 |
| `AGENTS.md` | AI / 工程师接手本仓库的读文件顺序与工作约定 |

## 关键算法入口

如果要快速定位“候选抓取从哪里来、抓取姿势在哪里生成、执行链路从哪里接下去”，建议先看下面这些入口：

| 入口 | 作用 |
| --- | --- |
| `src/perception/external_inference_worker.py::ExternalInferenceEngine.analyze` | 外部推理 worker 主入口；负责 `SAM3 -> 点云 -> GraspNet -> 实例级抓取筛选 -> candidate_pool` |
| `src/perception/external_inference_worker.py::_filter_scene_grasps_by_mask` | 把全场景 GraspNet 抓取按实例 mask 和深度一致性筛回各个目标实例 |
| `src/grasping/planning.py::PureGraspPlanner.collect_grasp_candidates` | 把实例级抓取整理成统一 `candidate_pool`，供后续规划与执行筛选 |
| `src/grasping/planning.py::PureGraspPlanner.plan_grasp` | 由 candidate 生成 `target/pregrasp/grasp/retreat` 等抓取执行位姿 |
| `robot_grasp_ros2/pipeline_orchestrator_node.py::_run_pipeline_thread` | distributed 主流程入口；串联 observation、capture、analyze、plan、confirm、execute |
| `src/grasping/coordinator.py::run_once` | 单节点兼容主流程入口；适合对照旧链路和做局部调试 |
| `robot_grasp_ros2/robot_executor_node.py::_handle_execute_grasp_plan` | distributed 执行入口；负责 `open -> pregrasp -> grasp -> target -> close -> retreat -> handoff/home` |
| `src/robot/client.py::Ros2PiperClient` | ROS2 机器人适配层；集中处理 `/pos_cmd`、`/end_pose`、`/arm_status`、`/enable_srv` 和 `mm/deg <-> m/rad` 转换 |

当前姿势链路语义已经理顺：

- `grasp` 表示沿工具轴先下探的预接触位
- `target` 表示补偿后的实际接触/闭爪位
- `retreat` 表示抓后抬升位
- distributed 与单节点现在统一按 `pregrasp -> grasp -> target -> close_gripper -> retreat` 校验和执行

## 快速开始

当前最推荐先跑“分布式 + fake 后端”，确认感知链路。

终端 A：

```bash
source /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/scripts/ros_env_graspnet.sh
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_distributed_stack_graspnet.sh --robot-backend fake
```

说明：

- 这个脚本会同时拉起四个节点
- 终端保持打开是正常行为
- 关闭这个终端会一起停掉整套分布式栈
- session 日志会写到 `grasp_ros/log/distributed/<timestamp>/`

终端 B：

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/ros2_system.sh service call /grasp_pipeline/probe std_srvs/srv/Trigger "{}"
./scripts/run_pipeline_service.sh cup
./scripts/show_last_distributed_snapshot.sh
./scripts/show_last_run_artifact.sh
```

说明：

- 这台机器上不要在 `source scripts/ros_env_graspnet.sh` 后直接执行裸 `ros2 ...`
- 运行 `ros2` CLI 时，统一使用 `./scripts/ros2_system.sh`
- `./scripts/run_pipeline_service.sh cup` 会先设置 `prompt`，再调用 `/grasp_pipeline/run`
- 直接执行 `ros2 service call /grasp_pipeline/run ...` 不会自动带上 prompt
- `ros_env_graspnet.sh` 现在会导出 `SAM3_CHECKPOINT=/home/justahorse/Document/sam3.pt`
- 如果本地找不到 `SAM3` 权重，worker 才会回退到 Hugging Face 下载；当前机器的代理环境下不建议依赖这个回退路径

## 当前机器推荐用法

如果你现在就在这台真机工作站上继续联调，推荐固定按下面顺序操作。

### 0. 一键启动并直接抓一次

如果你要的是“拉起真机整套栈 + 打开 RViz + 自动触发一次抓取”，现在可以直接用：

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_live_grasp_one_click.sh
```

默认行为：

- 默认 prompt 是 `cup`
- 自动启动 `run_piper_driver.sh`
- 自动启动 `run_piper_moveit_ik.sh`
- 自动启动 `run_distributed_stack_graspnet.sh --robot-backend ros2 --pose-execution-mode moveit_ik --execute`
- 自动打开 RViz
- 自动等待 `/compute_ik` 和 `/grasp_pipeline/probe` ready
- ready 后再显式调用 `run_pipeline_service.sh cup`
- 首次任务发出后整套栈保持常驻，方便继续重复测试

常用变体：

```bash
./scripts/run_live_grasp_one_click.sh bowl
./scripts/run_live_grasp_one_click.sh cup --confirm
./scripts/run_live_grasp_one_click.sh cup --enable-pregrasp --precenter
./scripts/run_live_grasp_one_click.sh cup --no-rviz
```

清理这套真机联调进程：

```bash
./scripts/clear_live_grasp_nodes.sh --dry-run
./scripts/clear_live_grasp_nodes.sh
```

说明：

- 这个脚本不会在 distributed 启动阶段直接用 `--prompt` 做 auto-start
- 它会先等 `moveit_ik` 和 `/grasp_pipeline/probe` 起稳，再显式触发第一次任务
- 如果 driver / MoveIt IK / distributed / RViz 已经完整运行，它会直接复用现有进程而不是报冲突
- 如果只残留了半套 distributed 节点，它仍会拒绝启动，避免新旧节点混跑
- wrapper 自己的日志写到 `grasp_ros/log/one_click/<timestamp>/`
- distributed 内部节点日志仍然写到 `grasp_ros/log/distributed/<timestamp>/`

### 1. 启动 Piper 驱动

终端 A：

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_piper_driver.sh
```

作用：

- 负责 `can0 -> piper_ros`
- 提供 `/arm_status`、`/end_pose`、`/enable_srv`

### 2. 启动 MoveIt IK 包装层

终端 B：

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_piper_moveit_ik.sh
```

作用：

- 提供 `/compute_ik`
- 给 distributed `robot_executor` 的 `moveit_ik` 模式使用

### 3. 启动 distributed 主线

终端 C：

```bash
source /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/scripts/ros_env_graspnet.sh
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --pose-execution-mode moveit_ik
```

说明：

- 当前 `pipeline_orchestrator.params.yaml` 已带上本机验证过的桌面几何参数
- 不需要再手动设置 `table_z_m` / `workspace_z`

### 4. 做健康检查并触发一次任务

终端 D：

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/ros2_system.sh service call /grasp_pipeline/probe std_srvs/srv/Trigger "{}"
./scripts/run_pipeline_service.sh cup
./scripts/show_last_run_artifact.sh
```

怎么看结果：

- 如果是 `status=ok` 或 `status=completed`，说明当前帧已经放出了有效候选
- 如果是 `status=no_candidate` 且 diagnostics 里出现 `no grasp after mask filtering`
  说明当前阻塞点在当前帧的实例 mask / 抓取候选重叠，不再是 `SAM3` 启动或桌面几何默认值问题
- 如果是 `status=no_candidate` 且 diagnostics 里出现 `workspace` / `table_z_m`
  说明运行参数没有吃到最新配置，优先重启 distributed 栈再看

### 5. 真正执行抓取

如果只是看 plan，不要加 `--execute`。

如果要真机执行，用：

```bash
source /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/scripts/ros_env_graspnet.sh
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --pose-execution-mode moveit_ik --execute --prompt cup
```

如果要先看计划再人工确认，用：

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --pose-execution-mode moveit_ik --execute --confirm --prompt cup
```

然后在另一个终端：

```bash
./scripts/confirm_pipeline_service.sh
```

## 常用运行方式

### 1. 分布式假后端

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend fake --prompt cup
```

适合：

- 无真机验证
- 检查 `capture -> analyze -> plan/no_candidate`
- 验证 RViz 和结构化结果发布

### 2. 分布式真机执行

```bash
./scripts/run_piper_driver.sh
```

另一个终端：

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --prompt cup --execute --enable-pregrasp
```

如果要把 `robot_executor` 的位姿执行切到 ROS 侧 MoveIt IK，再开一个终端先启动：

```bash
./scripts/run_piper_moveit_ik.sh
```

然后用：

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --pose-execution-mode moveit_ik --prompt cup
```

前提：

- `./scripts/run_piper_driver.sh` 已启动
- 如果使用 `moveit_ik`，`./scripts/run_piper_moveit_ik.sh` 已启动
- `can0` 可用
- `/arm_status`、`/end_pose`、`/enable_srv` 已存在
- D435 没被别的程序占用

重要提醒：

- `--robot-backend ros2` 即使不带 `--execute`，当前 orchestrator 仍会先移动到 observation pose
- 所以真机联调前，先确认工作空间和安全区域
- 当前 `moveit_ik` 路径已经能稳定拉起 `/compute_ik`
- 本机最新实测里，直接对“当前回读位姿”和“z + 10 mm”做 `/compute_ik` 探针都已返回成功
- `robot_executor` 的 `pose_execution_mode:=moveit_ik` 已补上独立 `ReentrantCallbackGroup`，避免 service 回调里收不到 `/joint_states_feedback`
- 默认 `moveit_ik_timeout_s` 已提高到 `5.0`；真机上建议在 `run_piper_moveit_ik.sh` 启动后先预留约 `10s` 再发第一条 MoveIt IK 命令
- 2026-04-28 的最小真机抬升验证里，机械臂最终从 `z=169.502 mm` 抬到了 `z=178.684 mm`，距离原始 `+10 mm` 目标 `179.502 mm` 还差约 `0.818 mm`

### 3. 先出 plan，再人工确认执行

```bash
./scripts/run_distributed_stack_graspnet.sh --robot-backend ros2 --prompt cup --execute --confirm
```

出现 `awaiting_confirmation` 后：

```bash
./scripts/confirm_pipeline_service.sh
```

如果这次计划不执行：

```bash
./scripts/reject_pipeline_service.sh
```

### 4. 单节点兼容模式

```bash
source /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2/scripts/ros_env_graspnet.sh
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/run_grasp_pipeline_node_graspnet.sh
```

说明：

- 这是兼容旧“单 node 串行执行”方式的路径
- 现在主要用于迁移对照和局部调试
- 不是默认推荐的系统主线

### 5. 交互式 Piper 调试

先确保已 source Jazzy 和本地 `grasp_ros/install` overlay，再启动交互式 teleop。

这条链路对应：

- `piper_interactive_marker_node`
- `piper_pose_bridge_node`
- `joint_state_feedback_relay_node`

它的作用是把 RViz 的交互 marker 转成 `PoseStamped`，再桥接到 `Ros2PiperClient`。

### 6. 本机 Piper 本地模型调试

如果当前没有 `can0`，又需要先把 Piper 模型链在本机拉起来，可以走 `piper_description` 的本地交互路径。

入口命令和限制说明见：

- `docs/PIPER_LOCAL_SIM.md`

当前这条链已经在本机验证：

- `joint_state_publisher_gui`
- `robot_state_publisher`
- `rviz2`

重要区别：

- 这是本地模型 / RViz 调试链，不是真实机械臂驱动链
- 它不能替代 `/arm_status`、`/end_pose`、`/enable_srv` 这些真实 `piper_ros` 接口

## 分布式架构摘要

当前推荐主线的节点职责如下：

1. `/grasp_pipeline`
   - 对外统一入口
   - 负责 `run_id`、状态机、最终抓取规划
2. `/camera_server`
   - 负责采集 RealSense RGBD
3. `/vision_worker`
   - 负责 SAM3、点云重建、GraspNet、抓取候选筛选
   - 负责发布 RViz 可视化 topic
4. `/robot_executor`
   - 负责 `fake` / `ros2` 两种执行后端
   - 真机模式下只通过 `piper_ros` 接机械臂

当前已经稳定的对外控制面：

- `/grasp_pipeline/run`
- `/grasp_pipeline/probe`
- `/grasp_pipeline/stop`
- `/grasp_pipeline/confirm`
- `/grasp_pipeline/reject`
- `/grasp_pipeline/status`
- `/grasp_pipeline/summary`
- `/grasp_pipeline/diagnostics`
- `/grasp_pipeline/result_json`

当前 action 定义已经存在，但还没有替代当前入口：

- `robot_grasp_msgs/action/RunGraspPipeline.action`

也就是说，现阶段真正接通的外部入口仍然是：

- `Trigger + prompt parameter/topic`

## RViz 可视化

推荐直接打开现成配置：

```bash
cd /home/justahorse/Document/robot_ros/grasp_ros/robot_grasp_ros2
./scripts/open_distributed_rviz.sh
```

分布式模式下，请看 `/vision_worker/rviz/*`，不是 `/grasp_pipeline/rviz/*`。

当前重点 topic：

- `/vision_worker/rviz/scene_pointcloud`
- `/vision_worker/rviz/instance_pointcloud`
- `/vision_worker/rviz/candidate_markers`
- `/vision_worker/rviz/selected_grasp_markers`
- `/vision_worker/rviz/plan_markers`
- `/vision_worker/rviz/camera_transform`
- `/tf`

推荐的 RViz 使用顺序：

1. `Fixed Frame` 先设为 `camera_color_optical_frame`
2. 先看点云和 marker
3. 跑过一次 pipeline 且 `/tf` 正常后，再切成 `base_link`

补充说明：

- 如果结果是 `no_candidate`，`selected_grasp*` 和 `plan_*` 为空是正常的
- 即使 `no_candidate`，点云 topic 仍应保留最后一次感知结果
- 当前 `result_json`、`status`、`summary` 等关键 topic 使用了 transient-local QoS，任务结束后仍可以回看最后一条结果

## 产物与日志

当前有两类日志和产物目录：

1. 分布式 session 日志
   - `grasp_ros/log/distributed/<timestamp>/`
   - 保存每个节点的 stdout / stderr 日志
2. 单次 run 的结构化产物
   - `grasp_ros/log/distributed_runs/<run_id>/`
   - 当前至少包含：
     - `request.json`
     - `cycles.json`
     - `final_result.json`

常用查看脚本：

```bash
./scripts/show_last_distributed_snapshot.sh
./scripts/show_last_run_artifact.sh
```

## 当前约束

- 主写入区是 `grasp_ros/robot_grasp_ros2`
- `old/robot_grasp`、`Agilex-College`、`robotic_arm_kinematics`、`piper_ros_humble` 默认视为参考输入
- 新工程禁止直接依赖 `piper_sdk`
- 所有硬件访问必须经过 `src/robot/`
- 新增 topic / service / 参数 / 使用方式时，必须同步更新 `docs/`

## 建议读文件顺序

如果你要继续开发或接手这个仓库，建议按这个顺序建立上下文：

1. `AGENTS.md`
2. `README.md`
3. `docs/CURRENT_STATUS.md`
4. `docs/DISTRIBUTED_RUNBOOK.md`
5. `docs/DISTRIBUTED_ARCHITECTURE.md`
6. `docs/MIGRATION_CONTRACT.md`
7. `docs/ENGINEERING_SPEC.md`
8. `docs/MIGRATION_TODO.md`
9. `docs/ROBOT_COUPLING_MAP.md`
10. 与当前任务直接相关的 `src/` 或 `robot_grasp_ros2/` 文件
