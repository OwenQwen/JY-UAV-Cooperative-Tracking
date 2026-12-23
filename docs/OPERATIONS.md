# SITL 部署与操作

先完成 [ROS 工作区构建](../README.md#部署工作区)。本页使用 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、PX4 v1.16.0 与 Agent v2.4.3。仅在隔离的仿真环境运行，断开真实飞控、串口和其他 Agent。单独验证地面跟踪算法可直接用 [12 秒演示](../README.md#复现地面跟踪录屏)。

## 1. 准备 PX4 和 Agent

在新终端导入 [固定提交](../simulation.repos)。首次运行 PX4 安装脚本后按提示重新登录或重启。

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install cmake python3-venv ros-jazzy-ros-gz ros-jazzy-cv-bridge
mkdir -p ~/jy_uav_external
cd ~/jy_uav_external
vcs import . < ~/tracking_ws/src/JY-UAV-Cooperative-Tracking/simulation.repos
cd PX4-Autopilot
git submodule update --init --recursive
bash Tools/setup/ubuntu.sh --no-nuttx
```

```bash
source /opt/ros/jazzy/setup.bash
cd ~/jy_uav_external/PX4-Autopilot
make px4_sitl_default
cd ~/jy_uav_external/Micro-XRCE-DDS-Agent
cmake -S . -B build
cmake --build build -j4
sudo cmake --install build
sudo ldconfig
command -v MicroXRCEAgent
```

## 2. 安装视觉依赖

仅图像识别需要这一步。使用系统 Python 创建独立环境，让 ROS 的 cv_bridge 保持可见。先按处理器和驱动选择兼容的 PyTorch 与 torchvision，下面以桌面 CPU 为例。Jetson 应沿用 JetPack 匹配的 NVIDIA 软件包。安装完依赖后，可用 [训练和验证脚本](../models/README.md) 生成江阴场景的单类演示模型。其他模型请自行取得使用授权。

```bash
source /opt/ros/jazzy/setup.bash
source ~/tracking_ws/install/setup.bash
cd ~/jy_uav_external
/usr/bin/python3 -m venv --system-site-packages vision
source vision/bin/activate
python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
python -m pip install 'numpy<2' 'opencv-python<4.12' \
  -r ~/tracking_ws/src/JY-UAV-Cooperative-Tracking/requirements-vision.txt
python -c 'import torch, cv_bridge, ultralytics; print(torch.__version__, torch.cuda.is_available())'
```

## 3. 分终端启动仿真

每个新终端先执行以下两行。下面使用 PX4 默认世界 `default`。归档的 [比赛场景](../simulation/worlds/jiangyin_drone.sdf) 不会自动载入。更换世界或模型时必须同步修改图像桥和识别节点的 `IMAGE_TOPIC`。

```bash
source /opt/ros/jazzy/setup.bash
source ~/tracking_ws/install/setup.bash
```

**A · 通信**。确认 UDP 8888 没有其他 Agent 占用。

```bash
MicroXRCEAgent udp4 -p 8888
```

**B · PX4 和下视相机**。等待 Gazebo 完成加载。

```bash
cd ~/jy_uav_external/PX4-Autopilot
make px4_sitl gz_x500_mono_cam_down
```

**C · 图像桥**。先对照第一条命令输出核对路径。

```bash
gz topic -l | grep '/image$'
ros2 run ros_gz_bridge parameter_bridge \
  '/world/default/model/x500_mono_cam_down_0/link/camera_link/sensor/imager/image@sensor_msgs/msg/Image@gz.msgs.Image'
```

**D · 数据验收**。频率命令持续运行，用 Ctrl+C 结束观察。确认位置有效、状态消息存在、图像连续更新后再继续。

```bash
ros2 topic echo /fmu/out/vehicle_local_position --qos-reliability best_effort --once
ros2 topic echo /fmu/out/vehicle_status_v1 --qos-reliability best_effort --once
ros2 topic hz /world/default/model/x500_mono_cam_down_0/link/camera_link/sensor/imager/image
```

## 4. 放入地面小车（可选）

下方使用 Burger 测试小车运动。仓库演示检测器面向江阴场景的红蓝色车辆，不能用 Burger 的检测结果验收该权重。

使用 [仿真启动文件](../uav_tracking_control/launch/simulation_bringup.launch.py) 里的 TurtleBot3 Burger 和出生点。先安装资源，在启动 **B 之前** 加载下方环境，使 Gazebo 能找到网格。若 B 已在运行，先关闭再重启。

```bash
sudo apt install ros-jazzy-turtlebot3-description ros-jazzy-turtlebot3-gazebo
source /opt/ros/jazzy/setup.bash
models="$(ros2 pkg prefix --share turtlebot3_gazebo)/models"
export GZ_SIM_RESOURCE_PATH="$(ros2 pkg prefix --share turtlebot3_description):$models:${GZ_SIM_RESOURCE_PATH:-}"
```

等待场景加载，在 D 中创建小车并查看模型实际订阅的速度话题。

```bash
ros2 run ros_gz_sim create -world default \
  -file "$(ros2 pkg prefix --share turtlebot3_gazebo)/models/turtlebot3_burger/model.sdf" \
  -name turtlebot3_burger -x 2.0 -y 0.0 -z 0.1
gz topic -l | grep cmd_vel
```

若模型使用 `/cmd_vel`，在独立终端运行下方单向桥，其他路径需同步替换。仅连接仿真小车时，在另一终端执行第二段，观察移动后发送零速。

```bash
ros2 run ros_gz_bridge parameter_bridge '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
```

```bash
ros2 topic pub --times 20 -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

## 5. 识别与跟踪

下列各行分别在独立终端启动，先加载工作区。单机演示将检测接收端限制在回环地址。

```bash
UDP_BIND_ADDRESS=127.0.0.1 ros2 run infer_track udp_yolo
ros2 run infer_track coordinate_transform
ros2 run infer_track tracking_node
```

在视觉终端将路径换成真实权重。显式使用虚拟环境的 Python，避免 ROS 安装的入口脚本使用系统解释器而漏掉视觉依赖。

```bash
source ~/jy_uav_external/vision/bin/activate
export MODEL_PATH=/absolute/path/to/authorized-model.pt
test -r "$MODEL_PATH" && python "$(ros2 pkg prefix infer_track)/lib/infer_track/sim_recognition_node"
```

| 检查点 | 预期与排查 |
| --- | --- |
| 图像有帧，`/target_detections` 为空 | 确认目标在下视相机视野中，权重能识别小车，检测置信度至少 0.6。检查 UDP 5005 两端一致 |
| `/target_positions` 为空 | 检查坐标变换节点及 PX4 的本地位置、全球位置、姿态话题 |
| `/control_target_offset` 为空 | 按下方视觉跟踪命令启用对应 ID。仿真检测使用模型类别编号加 1，超时停用后需重新启用 |

可用 `ros2 topic echo /target_detections --qos-reliability best_effort --once` 逐级更换话题排查。地面静止时相机视野可能不包含小车，默认世界也不保证有模型能识别的目标。

## 6. 任务联调（仅 SITL）

先检查下方的启动前检查项。手动验证偏移时保持任务控制关闭。需要裁判流程时分别启动以下两个节点，先核对裁判网络地址，避免连接外部比赛网络。

```bash
ros2 run infer_track referee_udp_node
ros2 run infer_track mission_manager
```

**最后一步会自动请求解锁和起飞**。确认只有目标 SITL 实例在线后，再在单独终端运行。默认起飞高度为 3 m。结束任务时请求返航并确认仿真落地、解除武装，再逐个关闭任务、视觉、桥、PX4 和 Agent。

```bash
ros2 run uav_tracking_control mission_node
```

### 为什么分终端启动

归档 launch 还依赖两个 TurtleBot3 包，并会把普通 [任务 YAML](../uav_tracking_control/config/mission.yaml) 作为 ROS 参数文件传入。在 Jazzy 上可触发 `Cannot have a value before ros__parameters`。上面的独立入口由 `mission_node` 自行读取配置，可避开该解析错误。不要同时再运行一键启动。

## 任务命令

开始搜索目标1：

```bash
ros2 topic pub --once /navigation_command std_msgs/msg/String \
  "data: '{\"command\": \"start_search\", \"target_id\": 1}'"
```

从目标1区域切换到目标2：

```bash
ros2 topic pub --once /navigation_command std_msgs/msg/String \
  "data: '{\"command\": \"switch_target\", \"observed_target_id\": 1, \"requested_target_id\": 2}'"
```

返航：

```bash
ros2 topic pub --once /navigation_command std_msgs/msg/String \
  "data: '{\"command\": \"return_home\"}'"
```

## 视觉跟踪输入

启用目标1跟踪：

```bash
ros2 topic pub --once /tracking_command std_msgs/msg/String \
  "data: '{\"enable\": true, \"target_id\": 1}'"
```

停止视觉跟踪：

```bash
ros2 topic pub --once /tracking_command std_msgs/msg/String \
  "data: '{\"enable\": false, \"target_id\": 0}'"
```

飞控任务实际接收的实时偏移话题为 `/control_target_offset`，JSON字段包含 `enable`、`target_id`、`offset_x`、`offset_y` 和 `stamp`。偏移单位为米。

## 裁判命令仿真

```bash
ros2 topic pub --once /referee/command \
  infer_track_interfaces/msg/RefereeCommand \
  '{custom_mode: 1, target_system: 1, base_mode: 1}'
```

归档协议含义：

- `custom_mode=1, base_mode=1`：开始静态搜索；
- `custom_mode=1, base_mode=2`：结束静态搜索；
- `custom_mode=2, base_mode=1`：开始移动目标跟踪；
- `custom_mode=2, base_mode=2`：结束移动跟踪并进入返航流程。

## 启动前检查

至少确认：

```bash
ros2 topic list | grep /fmu/
ros2 topic hz /fmu/out/vehicle_local_position
ros2 topic echo /fmu/out/vehicle_status_v1 --once
ros2 node list
```

不同PX4消息版本可能带 `_v1` 等后缀，以实际 `ros2 topic list` 和 `uav_tracking_control/config/mission.yaml` 为准。

## 已知限制

- `mission.yaml` 含比赛场地航点，不应直接用于其他场地。
- 运行视觉识别时需自备权重，并设置 `MODEL_PATH`。
- UDP默认监听 `0.0.0.0`，部署到不可信网络前应通过防火墙或参数限制来源。
- 无RTK基站时只能按普通GNSS精度使用，不能把目标坐标视为厘米级结果。
- `stop_search` 曾出现在手动命令笔记中，但归档代码是否完整实现必须在SITL验证后再使用。
