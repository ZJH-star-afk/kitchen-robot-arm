# 工程约定

## 1. 目录约定

1. 所有 ROS 2 功能包放在 `src` 下。
2. 文档放在 `docs` 下。
3. Docker 部署文件放在 `docker` 下。
4. 最终用户常用启动入口放在 `robotic_arm_bringup`。
5. 不在根目录堆放临时脚本和实验数据。

## 2. 包边界约定

### motor_driver

只处理电机协议和底层通信适配。

允许：

1. 达妙电机协议解析。
2. USB-CANFD 通信。
3. SocketCAN 通信。
4. 单独的驱动测试程序。

不允许：

1. MoveIt 规划。
2. ros2_control controller 逻辑。
3. 上位机逻辑。
4. 视觉抓取、拖拽示教等任务逻辑。

### robotic_arm_hardware

只做 ros2_control hardware_interface。

允许：

1. 读取关节状态。
2. 下发关节命令。
3. 调用 `motor_driver`。
4. 处理硬件参数和接口映射。

不允许：

1. 编写任务状态机。
2. 直接处理上游规划任务。
3. 直接实现上位机按钮逻辑。

### robotic_arm_controller

只做 ros2_control controller。

允许：

1. 接收控制器 reference。
2. 写 command interfaces。
3. 发布控制器状态。
4. 支持 position、velocity、effort 控制。

不允许：

1. 做 MoveIt 规划。
2. 做视觉抓取任务。
3. 直接操作 CANFD 设备。

### robotic_arm_motion

放通用运动能力。

允许：

1. MoveIt 封装。
2. 运动学计算。
3. 动力学计算。
4. 轨迹插值、重采样、回放工具。

不允许：

1. 直接操作电机通信。
2. 放具体 UI 逻辑。
3. 放大量特定任务状态机。

### robotic_arm_tasks

放应用任务节点。

允许：

1. 预设动作。
2. 目标位姿执行。
3. 上游任务接收。
4. 重力补偿应用节点。
5. 拖拽示教应用节点。
6. 柔性控制应用节点。

不允许：

1. 直接访问 CANFD 设备。
2. 绕过 `robotic_arm_interfaces` 暴露随意接口。
3. 把底层硬件通信写进任务节点。

### robotic_arm_dashboard

放上位机显示和监控。

允许：

1. 显示机械臂状态。
2. 显示关节角和末端位姿。
3. 调用 Action 或 Service。
4. 订阅状态 Topic。

不允许：

1. 直接操作 `motor_driver`。
2. 直接写硬件接口。
3. 绕过任务节点下发复杂控制命令。

### robotic_arm_comm

负责通信优化实验和性能数据记录。

允许：

1. 订阅 `ControlLoopStats`、`CanBusStatus` 等监控 topic。
2. 录制性能数据到 CSV。
3. 生成论文质量的分析图表和统计摘要。
4. 通信延迟、QoS、executor 对比的实验配置和脚本。

不允许：

1. 直接访问 `motor_driver`。
2. 在 recorder 中实现控制逻辑。
3. 修改硬件接口的运行时参数。

## 3. 接口约定

1. 任务 Action、状态 Topic 和控制 Service 统一定义在 `robotic_arm_interfaces`。
2. 面向上游规划和上位机的接口使用 `/arm` 前缀。
3. 通信实验接口使用 `/comm` 前缀。
4. 控制器内部 topic 不作为上游公共接口。
5. 接口名确定后尽量不要频繁改动。

## 4. 启动约定

1. 单个包可以有局部 launch。
2. 面向最终使用者的 launch 统一放在 `robotic_arm_bringup`。
3. 启动文件应支持 `use_sim` 参数。
4. 实机启动应明确设备路径、权限和安全注意事项。
5. 高级功能启动应明确控制模式，例如普通控制、重力补偿、拖拽示教、柔性控制。

## 5. 安全约定

1. 实机控制默认速度和加速度应保守。
2. 新功能先在仿真或低风险状态下验证。
3. 实机运动前检查关节限位。
4. 任务失败时应能停止或回安全位。
5. 上位机应提供停止或急停入口。

## 6. Docker 约定

1. x86 主要用于开发、仿真和演示。
2. ARM64 主要用于实机部署和现场运行。
3. 两个平台尽量共享源码。
4. 平台差异集中在 Dockerfile、compose、设备映射和依赖安装。
5. 容器运行实机时需要考虑 USB-CANFD、SocketCAN、网络和用户权限。

## 7. AI 修改代码时的约定

1. 修改前先阅读相关文档和相邻代码。
2. 不要为了实现一个功能破坏包边界。
3. 参考 `dm_verify` 时要说明参考了哪一部分。
4. 不要一次性重构大量无关文件。
5. 新增接口后同步更新 `system_design.md`。
6. 新增启动方式后同步更新 `usage.md` 或 README。
