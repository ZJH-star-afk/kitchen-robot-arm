# AI 协作上下文

## 1. 毕设题目

基于 ROS 2 的机械臂控制与通信优化研究

## 2. 项目定位

`robotic_arm_ros2` 是本毕设的代码工程，目标是构建一个能够在仿真和实机环境中运行的 ROS 2 机械臂控制系统。

本项目不是单纯的 MoveIt 示例，也不是只做通信测试的实验工程。它的主线是机械臂控制系统实现，通信优化是辅助研究内容。

## 3. 毕设主次关系

核心目标：

1. 机械臂能够被 ROS 2 系统控制。
2. 机械臂能够完成指定动作、目标位姿运动或任务序列。
3. 系统能够接收上游规划模块的任务输入。
4. 系统能够反馈机械臂状态，并支持上位机监控。

扩展目标：

1. 实现重力补偿。
2. 实现拖拽示教和轨迹回放。
3. 实现柔性控制或低刚度交互控制。
4. 完成 ROS 2 通信和调度优化实验。
5. 完成 Docker 多平台部署。

论文中的重点应放在“系统设计、控制实现、任务执行、通信优化验证”，不要把复杂视觉识别或喷涂工艺作为主要实现内容。

## 4. 实物基础

本项目使用的实物机械臂与 `dm_verify` 示例工程对应的机械臂为同款或同系列硬件，可参考 `dm_verify` 的以下内容：

1. 机械臂模型与 MoveIt 配置。
2. ros2_control hardware_interface。
3. 自定义 controller。
4. 达妙电机 CAN/CANFD 驱动。
5. 重力补偿、拖拽示教和视觉抓取 Action 任务实现。

但本项目不是直接改名复制 `dm_verify`。开发时应重新整理包结构、接口命名、启动入口和文档，使其服务于本毕设题目。

## 5. 当前推荐工程结构

```text
robotic_arm_ros2
├── src/
│   ├── robotic_arm_description/
│   ├── robotic_arm_moveit_config/
│   ├── robotic_arm_bringup/
│   ├── robotic_arm_interfaces/
│   ├── motor_driver/
│   ├── robotic_arm_hardware/
│   ├── robotic_arm_controller/
│   ├── robotic_arm_motion/
│   ├── robotic_arm_tasks/
│   ├── robotic_arm_dashboard/
│   └── robotic_arm_comm/
├── docker/
├── docs/
└── README.md
```

## 6. AI 开发原则

1. 优先保证基础控制链路跑通，再实现高级功能。
2. 优先保留 `dm_verify` 中已经验证过的硬件、控制器和驱动思路。
3. 不要把业务任务逻辑塞进 `motor_driver`、`robotic_arm_hardware` 或 `robotic_arm_controller`。
4. 不要让 `motor_driver` 强依赖 MoveIt、ros2_control 或复杂 ROS 2 节点逻辑。
5. 上游规划、上位机和任务节点之间通过 `robotic_arm_interfaces` 定义接口通信。
6. 所有最终用户常用启动入口应集中到 `robotic_arm_bringup`。
7. Docker 和多平台部署是工程能力的一部分，但不应压过机械臂控制主线。

## 7. 当前开发优先级

优先级从高到低：

1. 统一 `arm_system.launch.py` 主入口和 `hardware:=mock|gazebo|real` 参数。
2. 让真机主链路使用标准 `arm_controller/follow_joint_trajectory`。
3. 完成 Gazebo Classic + `gazebo_ros2_control` 链路。
4. 保持 MoveIt、任务接口、dashboard 在真机和仿真中的上层链路一致。
5. 引入 Pinocchio，用于 FK、IK、重力项和高级控制计算。
6. 实现真机安全限制、停止和失能流程。
7. 实现柔性控制、重力补偿、拖拽示教和轨迹回放。
8. 整理 dashboard，使其调用标准 `/arm` 接口。
9. 完成通信调度优化实验和 Docker 多平台部署。

## 8. 控制循环定时 profiler

控制频率已调整为 500 Hz（周期 2 ms）。`robotic_arm_hardware` 内置了控制循环定时 profiler，用于通信优化论文实验数据采集。

核心指标：

- 控制循环周期：mean/min/max/std
- CAN 总线读/写耗时
- 截止期错过统计
- IO 利用率 = (read + write) / period * 100%
- 控制循环利用率 = cycle / period * 100%

数据流：

```text
read()/write() 时间戳采集
  -> std::mutex 保护的滑动窗口
  -> service_node_ 10 Hz 定时器
  -> /arm_hardware/control_loop_stats
  -> control_loop_recorder.py 写入 CSV
  -> analyze_profiling.py 生成图表
```

配置在 URDF `hardware_parameters` 的 `timing/*` 参数中（见 `system_design.md` 第 12 节）。
