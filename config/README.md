# Config Directory

这个目录预留给 ROS2 迁移后的配置文件。

当前阶段尚未迁移运行配置，现阶段仍以旧工程中的这些文件为准：

- `old/robot_grasp/hand_eye_calibrate/verify_config.yaml`
- `old/robot_grasp/output/online_bias/latest_online_bias.json`
- `old/robot_grasp/output/compensation/npoint_tool_offset.json`

后续迁移时，新工程会把这些配置逐步收口到本目录。
