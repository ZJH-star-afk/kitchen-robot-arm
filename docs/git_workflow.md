# Git 与 GitHub 管理规范

## 1. 仓库定位

`robotic_arm_ros2` 使用 Git 进行版本管理，远程仓库使用 GitHub。

推荐将 `robotic_arm_ros2` 作为独立仓库根目录，而不是把整个毕业设计资料目录都提交到同一个仓库。

仓库建议包含：

1. `src/`：ROS 2 功能包源码。
2. `docs/`：工程文档。
3. `docker/`：Docker 部署文件。
4. `README.md`：项目总说明。
5. `.gitignore`：忽略构建产物、本地缓存和临时文件。
6. `.gitattributes`：统一文本换行和二进制文件处理。

不建议提交：

1. `build/`、`install/`、`log/`。
2. 本地 `.env` 文件。
3. 临时实验数据。
4. 大体积 rosbag。
5. 与个人电脑路径强绑定的配置。

## 2. 初始化仓库

在 `robotic_arm_ros2` 根目录执行：

```bash
git init
git add .
git commit -m "chore: initialize robotic_arm_ros2 workspace"
```

添加 GitHub 远程仓库：

```bash
git remote add origin git@github.com:<username>/robotic_arm_ros2.git
git branch -M main
git push -u origin main
```

如果使用 HTTPS：

```bash
git remote add origin https://github.com/<username>/robotic_arm_ros2.git
git branch -M main
git push -u origin main
```

## 3. 分支规范

推荐保留 `main` 作为稳定主分支。

日常开发使用功能分支：

```text
feature/<module-or-task>
fix/<bug-name>
docs/<doc-name>
experiment/<experiment-name>
```

示例：

```text
feature/robot-description
feature/motor-driver
feature/drag-teach
feature/docker-arm64
fix/controller-joint-order
docs/interface-design
experiment/qos-latency
```

分支使用建议：

1. `main` 保持可构建或相对稳定。
2. 每个功能尽量使用独立分支。
3. 功能完成后通过 Pull Request 合并到 `main`。
4. 不在 `main` 上直接进行大规模实验性修改。

## 4. 提交信息规范

本项目推荐使用中文提交信息，并保留简化版 Conventional Commits 的类型前缀。

格式：

```text
<type>: <中文简要描述>
```

常用 type：

```text
feat: 新功能
fix: 修复问题
docs: 文档修改
refactor: 重构
chore: 工程配置或杂项
test: 测试相关
build: 构建或依赖相关
docker: Docker 部署相关
experiment: 实验代码或实验配置
```

示例：

```text
docs: 新增机械臂任务接口设计
feat: 新增机械臂模型描述包
feat: 实现 USB-CANFD 电机通信适配
fix: 修正硬件接口中的关节顺序
docker: 新增 x86 开发容器配置
experiment: 新增 QoS 延迟测试启动文件
```

提交建议：

1. 一次提交只做一类事情。
2. 提交信息使用中文说明“做了什么”，避免只写 `更新`、`修改`、`fix bug`。
3. 大功能拆成多个可理解的小提交。
4. 生成文件、构建产物和临时数据不要混入提交。

## 5. Pull Request 规范

如果使用 GitHub PR，建议 PR 内容包含：

```text
## Summary
- 本次修改的主要内容

## Test
- 执行过的编译、启动或测试命令

## Notes
- 风险、限制或后续待办
```

合并前建议检查：

1. `colcon build` 是否通过。
2. 新增 launch 是否能启动。
3. 是否误提交 `build/`、`install/`、`log/`。
4. 是否更新相关文档。
5. 是否影响实机安全。

## 6. 大文件管理

机械臂 mesh、仿真资源、rosbag 和实验数据可能较大。

建议：

1. 小型 STL、URDF、配置文件可直接提交。
2. 大型 mesh、rosbag、实验原始数据不要直接提交到普通 Git。
3. 如果必须纳入版本管理，可考虑 Git LFS。
4. 使用 Git LFS 前，先确认开发机器和 GitHub 仓库均已配置 LFS。

可选 Git LFS 示例：

```bash
git lfs install
git lfs track "*.stl"
git lfs track "*.STL"
git lfs track "*.bag"
git lfs track "*.db3"
git add .gitattributes
```

当前仓库默认只通过 `.gitattributes` 将 mesh、图片、PDF、docx 标记为 binary，不强制启用 Git LFS。

## 7. 多平台部署相关规范

Docker 文件和平台相关配置应集中放在 `docker/`。

建议：

1. x86 开发环境使用 `Dockerfile.x86` 和 `docker-compose.x86.yml`。
2. ARM64 实机环境使用 `Dockerfile.arm64` 和 `docker-compose.arm64.yml`。
3. 通用配置放在 `Dockerfile` 和 `docker-compose.yml`。
4. 不把本机绝对路径写死到通用配置里。
5. 设备映射、用户权限和网络配置写入 compose 或脚本说明。

## 8. GitHub 仓库建议设置

建议在 GitHub 上配置：

1. 仓库名称：`robotic_arm_ros2`。
2. 默认分支：`main`。
3. README：说明项目背景、构建方式、运行入口。
4. Issues：记录问题和待办。
5. Projects 或 Milestones：记录毕设开发阶段。
6. Releases：在阶段性演示时打 tag。

推荐 tag：

```text
v0.1.0-framework
v0.2.0-description-moveit
v0.3.0-sim-control
v0.4.0-real-arm-basic
v0.5.0-task-execution
v1.0.0-thesis-demo
```

## 9. AI 协作时的 Git 约定

使用 AI 辅助开发时，应遵守：

1. 修改代码前先查看当前分支和工作区状态。
2. 不随意删除或回滚用户已有修改。
3. 每次完成一个独立功能后再提交。
4. 提交前说明修改范围和测试情况。
5. 涉及实机控制、安全参数、驱动通信时，提交信息和 PR 说明要写清风险。

AI 可以协助生成提交信息、PR 描述和变更摘要，但最终合并前应由开发者确认。
