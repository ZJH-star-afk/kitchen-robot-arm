# 使用说明

## 1. 构建工作空间

```bash
cd ~/Documents/robotic_arm_ros2
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## 2. 显示机械臂模型

推荐使用统一 bringup 入口：

```bash
ros2 launch robotic_arm_bringup display.launch.py
```

如果只是看模型，不需要手动拖动关节，也可以显式关闭 GUI：

```bash
ros2 launch robotic_arm_bringup display.launch.py enable_gui:=false
```

也可以直接启动模型包：

```bash
ros2 launch robotic_arm_description display.launch.py
```

启动后会运行：

1. `robot_state_publisher`
2. `joint_state_publisher_gui`
3. `rviz2`

如果只想查看 launch 参数：

```bash
ros2 launch robotic_arm_bringup display.launch.py --show-args
```

## 3. 启动 MoveIt 2 Demo

推荐使用统一 bringup 入口：

```bash
ros2 launch robotic_arm_bringup moveit_demo.launch.py
```

也可以直接启动 MoveIt 配置包：

```bash
ros2 launch robotic_arm_moveit_config demo.launch.py
```

## 4. 启动完整系统入口

当前推荐把它作为主入口：

```bash
ros2 launch robotic_arm_bringup arm_system.launch.py
```

该入口会统一启动：

1. `sim_control` 控制链路
2. `move_group`
3. MoveIt RViz
4. `/arm/execute_motion` 任务服务

常用参数：

```bash
ros2 launch robotic_arm_bringup arm_system.launch.py enable_rviz:=false
ros2 launch robotic_arm_bringup arm_system.launch.py enable_task_server:=false
ros2 launch robotic_arm_bringup arm_system.launch.py hardware:=mock
ros2 launch robotic_arm_bringup arm_system.launch.py hardware:=gazebo
ros2 launch robotic_arm_bringup arm_system.launch.py hardware:=real canfd_dev_sn:=你的达妙设备序列号
```

如果当前只连接了一台 U2CANFD 设备，也可以直接执行：

```bash
ros2 launch robotic_arm_bringup arm_system.launch.py hardware:=real
```

但这个前提是 `u2canfd_probe` 已经能正确读到序列号。若输出为 `sn=[no-serial]`，请先完成下面的 USB 权限配置，不要直接起真机。

## 5. 启动任务执行链路

任务执行链路会同时启动 MoveIt demo 和任务 Action Server：

```bash
ros2 launch robotic_arm_bringup task_demo.launch.py
```

无图形界面时可以关闭 RViz：

```bash
ros2 launch robotic_arm_bringup task_demo.launch.py enable_rviz:=false
```

当前任务节点提供以下接口：

```text
/arm/execute_motion
/arm/set_joint_target
/arm/set_pose_target
/arm/home
/arm/stop
/arm/status
```

发送关节目标 Action 示例：

```bash
ros2 action send_goal /arm/execute_motion robotic_arm_interfaces/action/ExecuteMotion \
"{task_name: home_test, joint_positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], speed_scale: 0.1, use_cartesian: false}"
```

发送预设动作示例：

```bash
ros2 action send_goal /arm/execute_motion robotic_arm_interfaces/action/ExecuteMotion \
"{task_name: ready, speed_scale: 0.15, use_cartesian: false}"
```

当前内置预设动作在 `robotic_arm_tasks/config/preset_motions.yaml`：

```text
home
ready
inspect_left
inspect_right
carry
```

调用回零服务：

```bash
ros2 service call /arm/home std_srvs/srv/Trigger {}
```

查看状态：

```bash
ros2 topic echo /arm/status
```

## 6. 启动 ros2_control mock 控制链路

该入口使用 `hardware:=mock|gazebo|real` 选择底层。默认 `hardware:=mock`，不会打开真实电机设备，适合验证 controller manager、joint trajectory controller 和 joint state broadcaster。

```bash
ros2 launch robotic_arm_bringup sim_control.launch.py
```

如果希望在控制链路下直接打开 RViz，推荐这样启动：

```bash
ros2 launch robotic_arm_bringup sim_control.launch.py enable_rviz:=true
```

查看 controller：

```bash
ros2 control list_controllers
```

发送简单轨迹目标：

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
"{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5, joint6], points: [{positions: [0.0, 0.2, 0.4, 0.0, 0.3, 0.0], time_from_start: {sec: 3}}]}}"
```

实机调试时必须显式关闭 mock：

```bash
ros2 launch robotic_arm_bringup sim_control.launch.py \
hardware:=real \
canfd_dev_sn:=你的达妙设备序列号
```

先查询 U2CANFD 设备和序列号：

```bash
ros2 run motor_driver u2canfd_probe
```

如果系统已经识别到 `VID=34b7 / PID=6877`，但输出仍然是 `sn=[no-serial]`，先执行 `udev` 配置：

```bash
sudo cp src/motor_driver/udev/99-damiao-u2canfd.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

然后重新插拔 U2CANFD 设备，再执行：

```bash
ros2 run motor_driver u2canfd_probe
```

如果只想验证当前用户是否能打开某台设备，可以执行：

```bash
ros2 run motor_driver u2canfd_probe --open --serial 你的达妙设备序列号
```

也可以同时覆盖波特率：

```bash
ros2 launch robotic_arm_bringup sim_control.launch.py \
hardware:=real \
canfd_dev_sn:=你的达妙设备序列号 \
canfd_nom_baud:=1000000 \
canfd_dat_baud:=5000000
```

当前 `motor_driver` 已经直接带有参考工程整理进仓库的 USB-CANFD 驱动头文件、源码和 `libu2canfd.a`，并通过 `canfd/dev_sn`、`canfd/nom_baud`、`canfd/dat_baud` 参数创建真实总线。关闭 mock 前要确认设备权限、急停、关节限位和电机模式配置正确。

真机默认控制策略：

```text
position = arm_controller 下发的关节目标
velocity = arm_controller 下发的速度，缺省时为 0
kp/kd = src/robotic_arm_description/config/joint_hardware.yaml
effort = Pinocchio gravity torque * gravity scale
```

当前默认开启重力补偿：

```text
gravity_compensation/enabled = true
gravity_compensation/scale = 1.0
gravity_compensation/max_effort = 8.0
```

这个配置来自真机调试结果：在较小 `kp/kd` 下，单独使用重力补偿时，机械臂可以保持在手动拖到的位置。若机械臂姿态、负载或 URDF 惯性参数发生变化，应先通过 dashboard 降低 `scale` 或 `max_effort`，再逐步验证。

dashboard 启动：

```bash
ros2 launch robotic_arm_dashboard dashboard.launch.py
```

dashboard 中可以在线调整：

1. 关节目标位置。
2. 每个关节的 `kp/kd`。
3. 重力补偿总开关。
4. 重力补偿 `Global scale`。
5. 重力补偿 `Max effort`。
6. 每个关节的重力补偿 `Enable/Scale/Sign`。

dashboard 修改的是运行时内存参数，不会自动写入 YAML。确认一组参数长期可用后，再人工整理到 `joint_hardware.yaml` 或 `robotic_arm_ros2_control.xacro`。

现在真实硬件入口的设备选择规则是：

1. 如果显式填写了 `canfd_dev_sn`，系统会先检查这台设备是否存在。
2. 如果没有填写 `canfd_dev_sn`，并且当前只接了一台 U2CANFD 设备，同时已经能读到序列号，系统会自动选择它。
3. 如果没有填写 `canfd_dev_sn`，并且当前接了多台设备，系统会直接报错，并列出可用序列号。
4. 如果设备存在，但 `u2canfd_probe` 只能看到 `sn=[no-serial]`，应先检查 `udev` 规则和重新插拔设备。

注意：

1. 不建议直接同时启动默认 `display.launch.py` 和 `sim_control.launch.py`
2. 默认 `display.launch.py` 会启动 `joint_state_publisher_gui`
3. `sim_control.launch.py` 会启动 `joint_state_broadcaster`
4. 两边同时发布 `/joint_states` 时，RViz 中模型会抖动

如果一定要同时看显示，应该使用：

```bash
ros2 launch robotic_arm_bringup display.launch.py enable_gui:=false
```

## 7. 控制循环 profiler

当前控制频率为 500 Hz（周期 2 ms）。系统内置了控制循环定时 profiler，用于评估通信优化效果。

### 查看实时统计

```bash
ros2 topic echo /arm_hardware/control_loop_stats
```

### 录制 profiler 数据

```bash
# 使用 launch 文件启动
ros2 launch robotic_arm_comm control_loop_profiling.launch.py

# 或直接运行 recorder
ros2 run robotic_arm_comm control_loop_recorder.py --ros-args -p output_dir:=/tmp/control_loop_data
```

Recorder 将每条 `ControlLoopStats` 消息写入带时间戳的 CSV 文件。如果安装了 `psutil`，还会记录控制节点的 CPU 占用。

### 分析 profiler 数据

```bash
# 查看统计摘要
python3 src/robotic_arm_comm/scripts/analyze_profiling.py /tmp/control_loop_data/profiling_*.csv

# 生成图表
python3 src/robotic_arm_comm/scripts/analyze_profiling.py /tmp/control_loop_data/profiling_*.csv --plot
```

输出包含：周期随时间变化曲线、周期分布直方图、IO 利用率和控制循环利用率图。

### 配置

profiler 通过 URDF 硬件参数配置：

| 参数 | 默认值 | 含义 |
|------|--------|------|
| `timing/enabled` | `true` | 是否启用 profiler |
| `timing/expected_period_ms` | `2.0` | 期望控制周期（500 Hz = 2 ms） |
| `timing/deadline_tolerance` | `1.5` | 截止期限容忍倍数 |
| `timing/window_size` | `200` | 统计滑动窗口大小 |
| `timing/publish_rate` | `10.0` | 统计发布频率（Hz） |

## 8. 当前限制

当前阶段完成模型显示链路、MoveIt 2 配置迁移、基础任务执行接口、预设动作、ros2_control mock 控制链路，以及达妙官方 U2CANFD backend 接入。`/arm/execute_motion` 已测试执行正常。MoveIt 规划与执行能力已整理到 `robotic_arm_motion`，供后续任务节点和高级功能复用。

真实 USB-CANFD backend 已经接入 `motor_driver` 和 `robotic_arm_hardware`。6 个关节已经可以通过 dashboard 运动，`kp/kd` 与重力补偿已经完成初步真机调试。后续仍需要继续验证 MoveIt 真机执行链路、Gazebo Classic 仿真链路、夹爪控制、安全停止和失能流程。

## 9. 验证命令

检查静态 URDF：

```bash
check_urdf src/robotic_arm_description/urdf/robotic_arm.urdf
```

检查 xacro 生成结果：

```bash
source install/setup.bash
xacro install/robotic_arm_description/share/robotic_arm_description/urdf/robotic_arm.urdf.xacro > /tmp/robotic_arm_from_xacro.urdf
check_urdf /tmp/robotic_arm_from_xacro.urdf
```

查看 bringup 启动参数：

```bash
ros2 launch robotic_arm_bringup display.launch.py --show-args
```
