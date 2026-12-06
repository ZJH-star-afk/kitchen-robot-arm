# 系统设计

## 1. 项目目标

`robotic_arm_ros2` 的目标是形成一个完整的 ROS 2 机械臂控制工程，而不是只完成局部 demo。

最终系统需要同时支持：

1. MoveIt 真机控制链路。
2. Gazebo Classic 仿真控制链路。
3. mock hardware 调试链路。
4. dashboard 状态显示和安全调试。
5. Pinocchio 高级控制计算链路。
6. 柔性控制、重力补偿、拖拽示教和轨迹回放。

核心设计原则是：真机、Gazebo 和 mock 尽量只在 `hardware interface` 层不同，上层任务接口、MoveIt 接口、controller 名称和 dashboard 操作保持一致。

## 2. 总体架构

标准任务链路：

```text
Dashboard / CLI / 上游模块
  -> robotic_arm_tasks
  -> robotic_arm_motion
  -> MoveIt
  -> arm_controller
  -> robotic_arm_hardware
  -> motor_driver / Gazebo
```

高级控制链路：

```text
Dashboard / CLI / 上游模块
  -> robotic_arm_tasks
  -> robotic_arm_motion
  -> Pinocchio FK/IK/动力学
  -> custom controller
  -> robotic_arm_hardware
  -> motor_driver / Gazebo
```

两条链路共用：

```text
robotic_arm_description
robotic_arm_hardware
motor_driver
joint_states
tf
dashboard
bringup
```

## 3. 包边界

### robotic_arm_description

负责机械臂模型和底层描述：

1. URDF/Xacro。
2. mesh。
3. joint limit。
4. ros2_control 描述。
5. Gazebo Classic 插件配置。
6. 真机硬件参数文件。

### robotic_arm_moveit_config

负责 MoveIt 配置：

1. planning group。
2. kinematics。
3. controller 映射。
4. MoveIt RViz 配置。
5. planning scene 相关配置。

MoveIt 只面向标准接口，不直接感知达妙电机。

### robotic_arm_bringup

负责统一启动入口。最终文档只推荐一个主入口：

```bash
ros2 launch robotic_arm_bringup arm_system.launch.py hardware:=mock
ros2 launch robotic_arm_bringup arm_system.launch.py hardware:=gazebo
ros2 launch robotic_arm_bringup arm_system.launch.py hardware:=real canfd_dev_sn:=xxx
```

推荐统一参数：

```text
hardware:=mock | gazebo | real
control_mode:=trajectory | compliance | gravity | teach
enable_rviz:=true | false
enable_dashboard:=true | false
enable_moveit:=true | false
enable_task_server:=true | false
canfd_dev_sn:=xxx
canfd_nom_baud:=1000000
canfd_dat_baud:=5000000
```

旧的局部 launch 可以保留给开发调试，但不作为主要使用入口。

### robotic_arm_interfaces

负责公共接口定义：

1. Action。
2. Service。
3. Message。

面向上游规划、dashboard 和任务节点的接口统一放在这里。

### robotic_arm_motion

负责运动能力封装：

1. MoveIt 规划执行。
2. Pinocchio FK/IK/动力学。
3. joint target 插值。
4. pose target 到 joint target 的转换。
5. 轨迹检查、速度限制和重采样。

该包不直接访问 CANFD 设备，也不直接写硬件 command interface。

### robotic_arm_tasks

负责任务层：

1. `/arm/execute_motion`
2. `/arm/set_joint_target`
3. `/arm/set_pose_target`
4. `/arm/home`
5. `/arm/stop`
6. controller 模式切换。
7. 柔性控制目标。
8. 重力补偿启停。
9. 拖拽示教记录和回放。

任务层不直接访问 `motor_driver`。

### robotic_arm_controller

负责 ros2_control controller：

1. `arm_controller`
2. `gripper_controller`
3. `compliance_controller`
4. `gravity_compensation_controller`
5. `teach_controller`

普通 MoveIt 任务使用 `arm_controller`。高级控制功能通过 controller 切换进入对应 controller。

### robotic_arm_hardware

负责 ros2_control `SystemInterface`：

1. 统一导出 `position`、`velocity`、`effort` state interface。
2. 统一导出 `position`、`velocity`、`effort` command interface。
3. mock 模式镜像命令到状态。
4. real 模式调用 `motor_driver` 和 U2CANFD。
5. Gazebo 模式使用 Gazebo Classic 的 ros2_control 链路。
6. 真机安全限制。
7. 控制循环定时 profiler（详见第 12 节）。

### robotic_arm_comm

负责通信优化实验和性能分析：

1. CAN 总线状态监控数据记录。
2. 控制循环定时 profiler 数据记录。
3. 通信延迟、QoS 和 executor 对比实验。
4. 分析脚本和可视化。

### motor_driver

负责达妙电机和 U2CANFD：

1. 达妙协议。
2. U2CANFD 设备扫描。
3. 设备序列号处理。
4. CANFD 通信。
5. 达妙官方 `libu2canfd.a` 和相关代码。

该包不依赖 MoveIt，不实现任务逻辑。

### robotic_arm_dashboard

负责上位机：

1. 状态显示。
2. 关节调试。
3. 任务触发。
4. controller 切换。
5. 停止和安全操作。

最终 dashboard 应调用 `/arm` 公共接口，不再直接依赖底层调试 topic。

## 4. 统一 controller 设计

所有运行环境统一 controller 名称：

```text
joint_state_broadcaster
arm_controller
gripper_controller
compliance_controller
gravity_compensation_controller
teach_controller
```

默认启用：

```text
joint_state_broadcaster
arm_controller
gripper_controller
```

高级控制通过 ros2_control controller 切换：

```bash
ros2 control switch_controllers \
  --deactivate arm_controller \
  --activate compliance_controller
```

切回普通轨迹控制：

```bash
ros2 control switch_controllers \
  --deactivate compliance_controller \
  --activate arm_controller
```

同一组 command interface 同一时间只允许一个 controller claim。

## 5. MoveIt 真机和 Gazebo 链路

MoveIt 只使用标准接口：

```text
/arm_controller/follow_joint_trajectory
/gripper_controller/gripper_cmd
/joint_states
/tf
```

真机和 Gazebo 均提供同样接口。

数据流：

```text
MoveIt
  -> FollowJointTrajectory
  -> JointTrajectoryController
  -> position command interface
  -> robotic_arm_hardware
```

真机模式下，`robotic_arm_hardware::write()` 把 `position command` 转换为达妙 MIT command：

```text
position = trajectory position
velocity = trajectory velocity 或 0
kp/kd = joint_hardware.yaml
effort = gravity compensation 前馈力矩
```

当前真机默认启用重力补偿：

```text
gravity_compensation/enabled = true
gravity_compensation/scale = 1.0
gravity_compensation/max_effort = 8.0
```

`kp/kd` 和重力补偿共同组成真机默认控制策略。`kp/kd` 负责跟随目标位置和抑制慢漂移；Pinocchio 根据 URDF 和当前关节角度计算 `gravity torque`，作为 MIT command 的 `effort` 前馈项。dashboard 可以在线调整 `kp/kd`、全局重力补偿参数和每个关节的 `scale/sign`，用于真机调试。

Gazebo 模式下，Gazebo Classic 的 ros2_control 插件接收同一套 controller command。

因此，以下能力在真机和 Gazebo 上应保持一致：

1. MoveIt RViz Plan。
2. MoveIt RViz Execute。
3. `/arm/execute_motion`。
4. `/arm/set_joint_target`。
5. `/arm/set_pose_target`。
6. `/arm/home`。
7. `/arm/stop`。

## 6. Pinocchio 高级控制链路

Pinocchio 用于运动学和动力学计算，不替代 MoveIt 的规划和碰撞能力。

Pinocchio 负责：

1. FK。
2. IK。
3. Jacobian。
4. gravity torque。
5. mass matrix。
6. Coriolis。

使用场景：

1. 重力补偿。
2. 柔性控制。
3. 拖拽示教。
4. 示教轨迹回放。
5. 末端小范围定点运动。
6. 动力学实验。

柔性定点数据流：

```text
/arm/set_compliance_pose_target
  -> robotic_arm_motion 使用 Pinocchio IK
  -> 生成 q_target
  -> 插值生成 q_ref(t)
  -> compliance_controller
  -> robotic_arm_hardware
  -> 达妙 MIT command
```

重力补偿数据流：

```text
/joint_states
  -> Pinocchio 计算 gravity torque
  -> robotic_arm_hardware
  -> 达妙 MIT command
```

MIT command 示例：

```text
position = 当前关节位置 或 q_ref
velocity = 0
kp/kd = joint_hardware.yaml
effort = gravity_torque * scale，并受 max_effort 限制
```

## 7. 公共接口设计

任务接口：

```text
/arm/execute_motion
/arm/set_joint_target
/arm/set_pose_target
/arm/home
/arm/stop
```

高级控制接口：

```text
/arm/set_control_mode
/arm/set_compliance_joint_target
/arm/set_compliance_pose_target
/arm/enable_gravity_compensation
/arm/disable_gravity_compensation
/arm/start_teach_record
/arm/stop_teach_record
/arm/replay_teach_trajectory
```

状态接口：

```text
/arm/status
/arm/control_state
/joint_states
/tf
```

底层调试 topic 不作为公共接口。`/dm_arm_controller/reference` 已从主链路删除，避免和标准 `arm_controller` 链路重复。

## 8. Gazebo Classic 方案

Gazebo 采用 ROS 2 Humble 下较成熟的 Gazebo Classic + `gazebo_ros2_control`。

需要实现：

1. 在 xacro 中加入 Gazebo Classic 插件。
2. 使用同一套 `ros2_controllers.yaml`。
3. 启动 Gazebo world。
4. 使用 `spawn_entity.py` 加载机械臂。
5. 启动 controller。
6. 启动 MoveIt。
7. 验证 RViz Plan/Execute 控制 Gazebo 模型。
8. 验证 `/arm/execute_motion` 控制 Gazebo 模型。

## 9. 真机安全设计

真机安全逻辑必须放在 `robotic_arm_hardware`，并且独立于 dashboard。

必须实现：

1. 启动时先读取当前位置。
2. command 初始化为当前位置。
3. 限制单周期最大位置变化。
4. 限制最大速度。
5. 检查 joint limit。
6. 通信失败超过阈值后进入保护状态。
7. `/arm/stop` 后保持当前位置。
8. 提供电机失能接口。
9. 真实硬件默认低速、低刚度启动。

关键位置需要中文注释，尤其是：

1. 启动时为什么先读取当前位置。
2. joint position 和达妙 raw position 的换算。
3. JointTrajectoryController command 到达妙 MIT command 的转换。
4. 安全限制的判断逻辑。
5. Gazebo 和 real hardware 的切换逻辑。

## 10. 当前重构任务

已经确认的实施方向：

1. 使用 Gazebo Classic。
2. 允许引入 Pinocchio。
3. 真机主链路改为标准 `JointTrajectoryController`。
4. 删除 `/dm_arm_controller/reference` 主链路和相关冗余 controller。

实施顺序：

1. 统一 launch 参数和主入口。
2. 统一 controller 名称和 MoveIt controller 配置。
3. 让真机主链路使用 `/arm_controller/follow_joint_trajectory`。
4. 删除 `dm_arm_controller` 作为主链路的代码和配置。
5. 完成 Gazebo Classic + `gazebo_ros2_control` 链路。
6. 整理 `robotic_arm_motion`，支持 MoveIt 和 Pinocchio 两类能力。
7. 增加真机安全层。
8. 增加 compliance 和 gravity controller。
9. 调整 dashboard，使其调用标准 `/arm` 接口。
10. 清理旧命名、旧 launch、临时 debug 日志。
11. 更新 README 和 `usage.md`。
12. 执行构建、launch 检查和必要测试。

## 11. 验收标准

基础验收：

1. `colcon build` 通过。
2. `arm_system.launch.py hardware:=mock` 可启动。
3. `arm_system.launch.py hardware:=gazebo` 可启动 Gazebo、MoveIt 和 controller。
4. `arm_system.launch.py hardware:=real canfd_dev_sn:=xxx` 可启动真机链路。
5. MoveIt RViz Plan/Execute 可控制 Gazebo。
6. MoveIt RViz Plan/Execute 可控制真机。
7. `/arm/execute_motion` 可控制 Gazebo。
8. `/arm/execute_motion` 可控制真机。
9. dashboard 可显示状态，并能触发标准任务接口。

高级验收：

1. compliance controller 可进入低刚度定点控制。
2. gravity compensation controller 可根据当前关节状态输出重力补偿力矩。
3. teach controller 可记录和回放关节轨迹。
4. 真机异常通信和停止命令能进入安全状态。

## 12. 控制循环定时 profiler

当前控制频率为 500 Hz（周期 2 ms）。为评估通信优化效果，`robotic_arm_hardware` 内置了控制循环定时 profiler。

### 架构

profiler 遵循与 CAN 总线状态监控相同的设计模式：在控制循环线程（`read()` / `write()`）中使用 `std::chrono::steady_clock` 采集时间戳，用 mutex 保护采样窗口，通过 `service_node_` 线程的定时器以低频（默认 10 Hz）发布统计信息。

为什么不在独立 ROS 节点中测量：只有 `read()` / `write()` 内部的代码才能获取真实控制循环 timing，外部节点无法感知。

### 配置参数

在 URDF `hardware_parameters` 中配置（非仿真的 `<hardware>` 段）：

```xml
<param name="timing/enabled">true</param>
<param name="timing/expected_period_ms">2.0</param>
<param name="timing/deadline_tolerance">1.5</param>
<param name="timing/window_size">200</param>
<param name="timing/publish_rate">10.0</param>
```

### 测量指标

| 指标 | 含义 |
|------|------|
| `period_mean/min/max/std_ms` | 控制循环周期统计（连续两次 `read()` 开始的时间差） |
| `read_mean/min/max_ms` | CAN 总线读耗时 |
| `write_mean/min/max_ms` | CAN 总线写耗时 |
| `cycle_mean/min/max_ms` | read + controller update + write 总耗时 |
| `io_utilization_percent` | `(read_mean + write_mean) / period_mean * 100` |
| `cycle_utilization_percent` | `cycle_mean / period_mean * 100` |
| `missed_deadlines` | 周期超过 `expected_period * deadline_tolerance` 的次数 |

### 数据记录

```bash
# 启动 recorder
ros2 launch robotic_arm_comm control_loop_profiling.launch.py

# 直接运行
ros2 run robotic_arm_comm control_loop_recorder.py
```

Recorder 订阅 `/arm_hardware/control_loop_stats`，将每条消息写入 CSV 文件，并可选使用 `psutil` 记录控制节点 CPU 占用。

### 分析

```bash
python3 src/robotic_arm_comm/scripts/analyze_profiling.py /tmp/control_loop_data/profiling_*.csv --plot --output-dir /tmp/control_loop_data
```

输出周期随时间变化曲线、周期分布直方图、IO 利用率和控制循环利用率，以及打印统计摘要。
