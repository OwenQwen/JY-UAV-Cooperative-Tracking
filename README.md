# JY 协同追踪无人机

在 PX4 SITL 中模拟一架带下视相机的四旋翼，搜索地面车辆、估计目标位置，并根据裁判指令切换跟踪对象。项目来自智能无人系统应用挑战赛，保留了赛后源码和仿真场景。

## SITL 仿真演示

**[观看精剪版 · 1 分 53 秒](https://github.com/hzp-first/JY-UAV-Demo-Assets/releases/download/sitl-demo-assets/demo_highlight.mp4)**　[完整原始录屏 · 5 分 08 秒](https://github.com/hzp-first/JY-UAV-Demo-Assets/releases/download/sitl-demo-assets/demo_full_raw.mp4)

录屏展示了从启动仿真到四旋翼起飞、跟踪移动小车的过程。可按阶段查看以下片段。

| 阶段 | 时长 | 画面内容 |
| --- | --- | --- |
| [启动仿真](https://github.com/hzp-first/JY-UAV-Demo-Assets/releases/download/sitl-demo-assets/01_startup.mp4) | 28.7 秒 | 启动 DDS Agent、ROS 桥接和各节点，在场景中生成小车 |
| [起飞与悬停](https://github.com/hzp-first/JY-UAV-Demo-Assets/releases/download/sitl-demo-assets/02_takeoff_prep.mp4) | 13.5 秒 | 任务节点开始发送设定点，飞机爬升至目标高度并悬停 |
| [跟踪移动小车](https://github.com/hzp-first/JY-UAV-Demo-Assets/releases/download/sitl-demo-assets/03_tracking.mp4) | 68 秒 | 启用跟踪后，连续观察飞机跟随小车的效果 |

视频由 [hzp-first 在 PR #5 中提供](https://github.com/OwenQwen/JY-UAV-Cooperative-Tracking/pull/5)，原文件保存在 [演示资源 Release](https://github.com/hzp-first/JY-UAV-Demo-Assets/releases/tag/sitl-demo-assets)。点击 MP4 链接可能会直接下载。录屏使用当时的启动流程，当前版本默认关闭任务控制。

## 从克隆到看到第一帧

**第一次运行可以不用 GPU，也不用模型权重。** 先验证 PX4、相机和通信链路，再接入视觉与任务控制。以下步骤仅用于与实机隔离的仿真环境。

使用装有 Git 的 Ubuntu 桌面环境，打开干净的 Bash 终端。选一个不含空格的目录，退出 Conda 和其他 ROS 工作区。

```bash
git clone https://github.com/OwenQwen/JY-UAV-Cooperative-Tracking.git
cd JY-UAV-Cooperative-Tracking
bash scripts/setup.sh --dry-run
bash scripts/sim.sh
```

首次启动会调用 [安装脚本](scripts/setup.sh)，通过 sudo 安装系统依赖，下载固定版本源码并编译。之后复用已有构建。等待 Gazebo 显示 X500 和 TurtleBot3，再在仓库根目录的第二个终端运行以下命令。

```bash
source scripts/env.sh
ros2 topic echo /fmu/out/vehicle_local_position --once --qos-reliability best_effort
ros2 topic hz /world/default/model/x500_mono_cam_down_0/link/camera_link/sensor/imager/image
```

第一条查询应收到一条位置消息，第二条应持续显示图像频率。按 Ctrl+C 停止观察。默认启动使用 PX4 的 `default` 世界，归档的 [江阴比赛场景](simulation/worlds/jiangyin_drone.sdf) 是独立资源，内部世界名为 `jiangyin`，切换时要同步修改图像话题和生成目标的世界名。

## 选择安装范围

| 需要什么 | 在仓库根目录执行 | 会启动仿真吗 |
| --- | --- | --- |
| 只编译 ROS 包，适合开发和 CI | `bash scripts/setup.sh --core` | 否 |
| 安装完整仿真依赖并预编译 | `bash scripts/setup.sh` | 否 |
| 安装桌面视觉依赖和仿真环境 | `bash scripts/setup.sh --vision` | 否 |
| 启动基础仿真，缺少构建时自动安装 | `bash scripts/sim.sh` | 是，关闭任务控制 |
| 在新终端加载已构建的环境 | `source scripts/env.sh` | 否 |

| Ubuntu | ROS 2 | Gazebo Harmonic 桥 | 适用范围 |
| --- | --- | --- | --- |
| 24.04 | Jazzy | `ros-jazzy-ros-gz` | 原仿真基线，优先使用 |
| 22.04 | Humble | `ros-humble-ros-gzharmonic` | 兼容路径，仍需完整 SITL 回归 |

Humble 默认的 Fortress 桥与 Harmonic 包冲突。请使用干净环境，脚本不会主动卸载已有桥。其他 Ubuntu 版本会在安装前退出。每个 ROS 发行版使用独立克隆。详见 [Gazebo 版本说明](https://gazebosim.org/docs/harmonic/ros_installation/)。

系统依赖使用 Ubuntu、ROS 和 OSRF 软件源，ROS 包由 rosdep 解析。`.uav/` 保存工作区、Agent 安装和 Python 环境，`external/` 保存 PX4、Agent 与小车模型源码。脚本不修改 `.bashrc`。固定提交见 [消息清单](dependencies.repos)、[仿真清单](simulation.repos) 和 [历史环境](versions.lock.yaml)。APT 和 Python 包仍可能随上游更新。

## 接入视觉与任务

```mermaid
flowchart LR
    A[下视相机] --> B[YOLO 检测]
    B -->|UDP| C[目标定位与滤波]
    C --> D[跟踪偏移]
    D --> E[任务控制]
    F[裁判 UDP] <--> G[任务管理]
    G --> E
    C --> G
    E <--> H[PX4 Offboard]
```

先关闭旧仿真。在桌面 x86_64 上指定有使用权的本地模型，再启动视觉预览。首次运行会补装 PyTorch 和 Ultralytics。仓库不分发权重，脚本也不会猜测或下载模型。Jetson 需要单独匹配 JetPack，见 [模型说明](models/README.md) 和 [依赖说明](docs/DEPENDENCIES.md)。

```bash
export MODEL_PATH=/absolute/path/to/authorized-model.pt
bash scripts/sim.sh --vision
```

检查 `/target_detections` 和 `/target_positions`。有画面并不保证检测成功，模型需要能识别仿真中的目标。视觉预览保持任务控制关闭。

**开启任务控制会让 `mission_node` 自动请求 Offboard、解锁和起飞。** 确认所有实机已断开、没有其他控制节点，关闭旧仿真后，才可在已配置 `MODEL_PATH` 的同一终端执行以下命令。单独运行 `ros2 run uav_tracking_control mission_node` 同样会自动起飞。

```bash
source scripts/env.sh
ros2 launch uav_tracking_control simulation_bringup.launch.py vision:=true control:=true
```

[任务配置](uav_tracking_control/config/mission.yaml) 指定起飞高度、搜索区域和话题。任务节点自行读取普通 YAML。修改后重新构建并确认生效。分终端诊断与任务指令见 [运行说明](docs/OPERATIONS.md)，模块和坐标约定见 [架构说明](docs/ARCHITECTURE.md)。

## 常见问题

- **找不到包或 Agent**　每个终端先在项目根目录执行 `source scripts/env.sh`。仅执行过 `--core` 时需再执行完整安装。
- **安装中断或内存不足**　使用 `UAV_JOBS=1 bash scripts/setup.sh` 重试。若提示源码提交不匹配，先备份本地修改并核对清单，不要强制重置。
- **收不到位置**　确认 UDP 8888 没有被第二个 Agent 占用，检查 PX4 和 `px4_msgs` 配对。两套无人机项目应分开运行。
- **有位置但没画面**　检查 `ros2 topic list` 与 `gz topic -l` 中的世界名、机型和相机路径。首次编译较慢，若小车生成失败，待编译结束后重启仿真。

## 不启动 ROS 的回归测试

```bash
python3 -m venv .venv
.venv/bin/python -m pip install numpy pytest
PYTHONPATH=infer_track .venv/bin/python -m pytest -q \
  infer_track/test/test_{mission_logic,position_filter,referee_protocol,referee_udp_node,tracking_logic}.py
```

测试覆盖任务逻辑、位置滤波、裁判协议、本机 UDP 回环和跟踪门控。通过这些测试不能证明飞行安全。提交前请阅读 [贡献指南](CONTRIBUTING.md) 和 [协作流程](docs/GITHUB_COLLABORATION.md)。

## 许可证

本仓库采用分目录许可：

- `infer_track`、`infer_track_interfaces`、文档及仓库支持文件：Apache-2.0；
- `uav_tracking_control`：MIT；
- 第三方依赖：各自上游许可证；
- 模型权重：未确认前不随源码授权。

详见 [LICENSE](LICENSE) 与 `LICENSES/`。维护团队为 `JL_tracking`，公开联系邮箱为 `198208059+OwenQwen@users.noreply.github.com`；公开前仍需确认所有贡献者同意相应许可证。
