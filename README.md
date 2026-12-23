# JY UAV Cooperative Tracking

智能无人系统应用挑战赛协同追踪项目的赛后源码归档。系统面向四旋翼自主起飞、目标区域搜索、车辆识别与跟踪、目标坐标估计、裁判通信和返航流程，使用 ROS 2 与 PX4 Offboard 接口完成任务级控制。

> **安全声明**：本仓库是比赛研发代码，不是经过适航或功能安全认证的飞控产品。默认先在 SITL 中运行。任何真机测试都必须拆桨完成静态检查，并保留遥控器、QGroundControl、地理围栏、失联和返航保护。不要通过关闭 PX4 解锁检查来强行起飞。

## 地面车辆跟踪演示

![ROS 2 跟踪节点录屏，显示目标转弯、遮挡外推、超时停止与重新启用](docs/media/ground-tracking.gif)

这是在 Ubuntu 24.04 和 ROS 2 Jazzy 上部署后录制的 **跟踪节点实测**。车辆位置和速度由脚本合成，轨迹和右侧偏移读自 [tracking_node](infer_track/infer_track/tracking_node.py) 的 ROS 2 输出。画面展示跟踪逻辑，不含相机识别、Gazebo 飞行或实机测试。白框在遮挡时仍沿曲线移动，可以直接看到匀速预测的误差。

[部署工作区](#部署工作区) · [训练与验证仿真小车识别模型](models/README.md) · [复现地面跟踪录屏](#复现地面跟踪录屏) · [完整 SITL 流程](docs/OPERATIONS.md)

## 仓库内容

```text
.
├── infer_track/                 # 视觉、跟踪、坐标变换、任务管理、裁判UDP桥
├── infer_track_interfaces/      # 裁判通信自定义ROS 2消息
├── uav_tracking_control/        # PX4网关、搜索航线和任务控制
├── simulation/worlds/           # 原创Gazebo场景
├── models/                      # 仿真小车训练与检测验证脚本、权重说明
├── docs/                        # 架构、依赖、操作与GitHub协作说明
├── dependencies.repos           # ROS工作区依赖：精确锁定px4_msgs
├── simulation.repos             # PX4和XRCE Agent的可复现实验版本
└── versions.lock.yaml           # 已验证环境版本记录
```

这里保存的是团队原创或明确纳入本项目维护的内容。PX4、`px4_msgs`、Micro XRCE-DDS Agent 和 PX4 ROS 2 Interface Library 均属于上游项目，不复制进本仓库；依赖关系及固定提交见 [依赖说明](docs/DEPENDENCIES.md)。

## 功能模块

- `uav_tracking_control`：连接 `/fmu/in/*` 与 `/fmu/out/*`，执行起飞、航点、搜索、视觉跟踪切换和 RTL。
- `infer_track`：相机/仿真图像 YOLO 推理、UDP 检测接收、目标证据融合、坐标变换、裁判协议和任务管理。
- `infer_track_interfaces`：`RefereeCommand`、`RefereeTx`、`RefereeTxResult` 消息定义。
- `jiangyin_drone.sdf`：比赛场地的 Gazebo 场景源文件。

主要话题接口和手动测试命令见 [运行说明](docs/OPERATIONS.md)。

## 已归档环境

比赛仿真环境记录为：

- Ubuntu 24.04 + ROS 2 Jazzy；
- PX4-Autopilot `v1.16.0`，提交 `6ea3539157ca358c70a515878b77077af7d4611d`；
- `px4_msgs v1.16.2`，提交 `392e831c1f659429ca83902e66820d7094591410`；
- Micro XRCE-DDS Agent `v2.4.3`，提交 `73622810d984349b80bbac0ef55fc0b694d62222`。

板载机历史部署为 Jetson L4T R32.7.3 宿主机上的 Ubuntu 22.04 Docker、ROS 2 Humble 和 Agent v2.4.2。两个配置属于不同运行档案，不要把 Jazzy 与 Humble 的构建产物混用。

## 部署工作区

以下流程使用 Ubuntu 24.04、ROS 2 Jazzy Desktop 和 Bash。先安装 ROS 2 并确认 `/opt/ros/jazzy/setup.bash` 存在。只看地面跟踪演示时，完成本节即可，无需 PX4 固件、Gazebo、相机或模型权重。

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install git python3-vcstool python3-colcon-common-extensions \
  python3-rosdep python3-tk python3-pytest
# 尚未初始化 rosdep 时先运行 sudo rosdep init
rosdep update
mkdir -p ~/tracking_ws/src
cd ~/tracking_ws
git clone https://github.com/OwenQwen/JY-UAV-Cooperative-Tracking.git src/JY-UAV-Cooperative-Tracking
vcs import src < src/JY-UAV-Cooperative-Tracking/dependencies.repos
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to \
  infer_track_interfaces infer_track uav_tracking_control
source install/setup.bash
ros2 pkg executables infer_track
ros2 pkg prefix px4_msgs
```

确认构建汇总中没有失败包，且能看到 `infer_track tracking_node`。如果工作区已有 `px4_msgs`，先核对 [锁定提交](versions.lock.yaml)，避免重复导入同名包。

## 复现地面跟踪录屏

需要有图形桌面的终端。两个终端分别执行以下环境配置，选用空闲的 ROS 域。演示重映射了全部输入和输出，不启动飞控任务节点。

```bash
source /opt/ros/jazzy/setup.bash
source ~/tracking_ws/install/setup.bash
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

**终端 A** 运行仓库原有跟踪节点。

```bash
ros2 run infer_track tracking_node --ros-args \
  -r /tracking_command:=/demo/command \
  -r /target_positions:=/demo/positions \
  -r /control_target_offset:=/demo/offset \
  -r /fmu/out/vehicle_local_position:=/demo/velocity
```

**终端 B** 启动 [演示窗口](docs/ground_demo.py)。脚本模拟静止的无人机和沿曲线行驶的 1 号车，使用 ROS 时间给观测打戳。窗口中的白框始终表示合成真值，遮挡期间不向节点发送位置。

```bash
cd ~/tracking_ws/src/JY-UAV-Cooperative-Tracking
python3 docs/ground_demo.py
```

| 时间 | 输入变化 | 观察结果 |
| --- | --- | --- |
| 0–4 s | 持续送入位置和速度 | 青色为节点输出，默认提前 0.1 s 估计偏移 |
| 4–7 s | 暂停观测 | 失联约 0.2 s 后按上次速度外推，黄色轨迹逐渐偏离转弯的目标 |
| 约 7 s | 最后观测已超过 3 s | 节点发送一次 `enable=false`，偏移清零 |
| 8–9 s | 恢复位置输入 | 控制仍关闭，避免仅因目标重现就恢复输出 |
| 9–12 s | 重新启用目标 1 | 收到新的有效偏移，青色轨迹继续 |

结束时脚本检查停止消息只出现一次，且前后都有跟踪输出。终端 B 显示 `PASS` 后，在 A 中按 Ctrl+C。再次演示时重启两个进程。若一直等待连接，核对两端的域号和四个重映射参数。预测阶段按输入中断时间着色，消息本身没有 `predicted` 字段。

## 接入 Gazebo、视觉与 PX4

没有比赛权重时，可以按 [car_01 模型说明](models/README.md) 在本地从头训练，或加载已有演示权重。检测器只学习了江阴场景里的红色车身、蓝色车顶。上方录屏使用合成位置输入，独立于视觉检测。

继续阅读 [SITL 部署与分终端操作](docs/OPERATIONS.md)，其中包括固定版本的 PX4、Agent、视觉环境、地面小车和话题验收。请在全新终端运行，避免继承演示用的域号。板载 Jetson 的历史配置见 [版本记录](versions.lock.yaml)。

## 测试

加载上方工作区后，按文件分进程运行核心测试。UDP 测试需要本机回环端口，且要在导入真实 rclpy 前装载测试替身。

```bash
cd ~/tracking_ws/src/JY-UAV-Cooperative-Tracking
for file in infer_track/test/test_{mission_logic,position_filter,referee_protocol,referee_udp_node,tracking_logic}.py; do
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH="infer_track:$PYTHONPATH" python3 -m pytest -q "$file" || break
done
```

ROS 2 构建和测试：

```bash
cd ~/tracking_ws
colcon build --symlink-install --packages-up-to \
  infer_track_interfaces infer_track uav_tracking_control
colcon test --packages-select infer_track infer_track_interfaces
colcon test-result --verbose
```

## GitHub协作

小团队建议采用受保护的 `main` 加短生命周期功能分支，不建立长期 `develop`：

```text
main
 ├── feature/visual-reacquire
 ├── fix/px4-qos
 ├── docs/jetson-startup
 └── release/v1.0（仅在确实需要维护旧版本时创建）
```

每项改动通过 Pull Request 合并，至少一人复核飞控/安全相关变更，CI 必须通过。完整命令、提交格式、冲突处理、Fork 与团队权限说明见 [GitHub与多人协作指南](docs/GITHUB_COLLABORATION.md) 和 [贡献指南](CONTRIBUTING.md)。

## 许可证

本仓库采用分目录许可：

- `infer_track`、`infer_track_interfaces`、文档及仓库支持文件：Apache-2.0；
- `uav_tracking_control`：MIT；
- 第三方依赖：各自上游许可证；
- 模型权重：未确认前不随源码授权。

详见 [LICENSE](LICENSE) 与 `LICENSES/`。维护团队为 `JL_tracking`，公开联系邮箱为 `198208059+OwenQwen@users.noreply.github.com`；公开前仍需确认所有贡献者同意相应许可证。
