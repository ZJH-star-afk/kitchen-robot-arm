# robotic_arm_ros2 文档索引

本目录只保留项目开发所需的核心文档，避免多份计划文档互相重复或内容过期。

建议每次开始开发前优先阅读：

1. `ai_context.md`：项目背景、当前方向和 AI 协作上下文。
2. `system_design.md`：完整工程方案、包边界、数据流、MoveIt/Gazebo/真机链路和高级控制设计。
3. `usage.md`：构建、启动、实机调试、dashboard 使用和常见命令。
4. `reference_dm_verify.md`：达妙官方例程、`dm_verify` 和 U2CANFD 参考说明。
5. `coding_rules.md`：包边界、接口约定、启动约定和安全约定。
6. `git_workflow.md`：Git、GitHub、分支、提交和 PR 规范。

当前项目方向已经调整为一次性完成完整工程链路：

1. MoveIt 真机链路。
2. Gazebo Classic 仿真链路。
3. 真机、mock、Gazebo 上层接口统一。
4. Pinocchio 高级控制计算链路。
5. 柔性控制、重力补偿和拖拽示教预留。
6. 统一命名、统一 launch 入口、统一数据流。

已经删除的旧文档内容已合并进 `system_design.md`：

1. `requirement.md`
2. `development_plan.md`
3. `roadmap.md`
4. `interface_design.md`
