# dm_verify 参考说明

## 1. 参考定位

`dm_verify` 是本项目的重要参考工程。由于实物机械臂型号一致或高度接近，本项目可以参考其硬件接口、自定义控制器、达妙电机驱动、MoveIt 配置和高级控制功能。

但 `robotic_arm_ros2` 应形成独立工程结构，不能只是对 `dm_verify` 做简单改名。

## 2. 可重点参考的内容

### 2.1 机器人模型

参考位置：

```text
dm_verify/src/dm_verify_description
```

可参考内容：

1. URDF/Xacro。
2. mesh 模型。
3. ros2_control xacro 配置。
4. Gazebo 和 RViz 配置。

迁移目标：

```text
robotic_arm_ros2/src/robotic_arm_description
```

注意事项：

1. 包名、路径和 mesh 引用需要改成新工程命名。
2. joint name 必须与 MoveIt、controller、hardware 保持一致。
3. 仿真和实机参数建议通过 xacro 参数切换。

当前迁移状态：

1. 已迁移 `dm_verify_description` 中的 URDF、Xacro、STL mesh、RViz 配置和基础控制器配置。
2. 新包名为 `robotic_arm_description`。
3. mesh 引用已改为 `package://robotic_arm_description/meshes/...`。
4. 顶层显示入口已放入 `robotic_arm_bringup/launch/display.launch.py`。
5. 已通过 `check_urdf` 验证静态 URDF 和 xacro 生成 URDF 的结构。
6. 后续仍需在 MoveIt、controller、hardware 中复核 joint name、joint limits 和关节顺序。

### 2.2 MoveIt 配置

参考位置：

```text
dm_verify/src/dm_verify_moveit_config
```

迁移目标：

```text
robotic_arm_ros2/src/robotic_arm_moveit_config
```

注意事项：

1. 尽量保留 MoveIt Setup Assistant 生成结构。
2. 不要把任务逻辑写进 MoveIt config 包。
3. 修改包名后检查 SRDF、kinematics、joint_limits 和 controller 配置。

### 2.3 硬件接口

参考位置：

```text
dm_verify/src/dm_verify_hardware
```

迁移目标：

```text
robotic_arm_ros2/src/robotic_arm_hardware
```

注意事项：

1. 该包只负责 ros2_control hardware_interface。
2. 不写视觉抓取、拖拽示教等任务逻辑。
3. 不直接暴露复杂业务接口给上位机或上游规划模块。

### 2.4 电机驱动

参考位置：

```text
dm_verify/src/dm_verify_driver
dm_verify/src/dm_verify_driver_canfd
```

迁移目标：

```text
robotic_arm_ros2/src/motor_driver
```

本项目应将驱动层抽象为：

```text
达妙电机协议层 + transport 适配层
```

当前优先支持 USB-CANFD，后续预留 SocketCAN 或其他接口。

### 2.5 自定义控制器

参考位置：

```text
dm_verify/src/dm_verify_controller
```

迁移目标：

```text
robotic_arm_ros2/src/robotic_arm_controller
```

可参考内容：

1. controller_interface 插件结构。
2. position、velocity、effort command interface。
3. reference topic 设计。
4. realtime_tools 的使用。

注意事项：

1. 控制器不做 MoveIt 规划。
2. 控制器不做具体任务状态机。
3. 控制器关注实时控制接口和命令转发。

### 2.6 高级任务

参考位置：

```text
dm_verify/src/dm_verify/control
```

可参考文件：

```text
visual_grasp.cpp
visual_grasp_kmp.cpp
drag_teach.cpp
gravity_compensation.cpp
gravity_compensation_cc.cpp
```

迁移目标：

```text
robotic_arm_ros2/src/robotic_arm_tasks
robotic_arm_ros2/src/robotic_arm_motion
```

拆分原则：

1. MoveIt 封装、动力学求解、轨迹处理放 `robotic_arm_motion`。
2. Action Server、任务状态机和应用节点放 `robotic_arm_tasks`。
3. 不要把所有功能都堆到一个大包里。

## 3. 不建议直接照搬的内容

1. 包名和命名空间。
2. 顶层启动文件命名。
3. 视觉抓取任务接口名。
4. 和特定硬件路径强绑定的参数。
5. 与当前毕设无关的演示逻辑。
6. 未整理的 TODO 或临时调试代码。

## 4. 当前迁移记录

已参考 `dm_verify/src/dm_verify_driver_canfd` 完成达妙电机协议层整理，并把相关头文件、源码和 `libu2canfd.a` 直接放入当前仓库的 `motor_driver` 包内：

1. 电机型号限制参数参考 `damiao.cpp` 中的 `limit_param`。
2. MIT 模式命令打包参考 `Motor_Control::control_mit`。
3. 位置速度、速度、位置力控命令打包参考 `control_pos_vel`、`control_vel` 和 `control_pos_force`。
4. 电机反馈解包参考 `Motor_Control::canframeCallback`。
5. 读写寄存器命令参考 `read_motor_param` 和 `write_motor_param`。

当前实现方式：

1. `motor_driver` 保留独立的协议层 `DamiaoProtocol`。
2. `motor_driver/third_party/usb_canfd_driver` 直接保存上游的头文件、源码和两套静态库，并统一改为当前项目命名。
3. CMake 直接按架构选择包内 `lib/` 或 `lib_arm/` 下的 `libu2canfd.a`。
4. `motor_driver` 中的 U2CANFD transport 直接使用包内第三方代码，不再依赖工作空间外部目录。
5. `robotic_arm_hardware` 继续按 `hardware:=mock|real` 和 `canfd/*` 参数切换 mock/real 链路。

## 5. 需要特别保留的工程经验

1. 使用 `use_sim` 参数区分仿真和实机。
2. 使用配置文件区分普通控制、MIT 控制、重力补偿和示教模式。
3. 启动文件中先启动 robot_state_publisher、controller_manager 和 controller spawner，再启动任务节点。
4. Action 任务执行前应检查目标可达性。
5. 任务执行过程中应支持反馈、取消、失败返回和安全回退。
6. 关节顺序必须在 MoveIt、controller、hardware 和 driver 之间保持一致。

## 6. 本项目重构目标

`robotic_arm_ros2` 应在参考 `dm_verify` 的基础上形成以下改进：

1. 包边界更清晰。
2. 上游规划接口更通用。
3. 上位机监控接口更明确。
4. 驱动层支持 USB-CANFD 和未来 SocketCAN 扩展。
5. Docker 支持 x86 和 ARM64 多平台部署。
6. 通信优化实验与论文题目直接对应。
