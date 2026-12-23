# 模型与权重

## car_01 仿真演示模型

[训练脚本](train_demo.py) 依据 [江阴场景](../simulation/worlds/jiangyin_drone.sdf) 中的车辆比例生成红色车身、蓝色车顶和黄色地标。模型从随机初始化训练，未加载比赛权重或通用检测权重。仅用于相似下视画面的单车演示。它没有学习 TurtleBot3、真实道路车辆或 2 号目标。

[网络结构](car_demo.yaml) 只有一个类别 `0: car_01`。[仿真识别节点](../infer_track/infer_track/sim_recognition_node.py) 将类别加一后发送，因此对应目标 1。实机入口的类别处理不同，勿直接替换。场景里的 `car_01` 为静态模型，检测成功不能说明已经完成移动目标跟踪。

### 本地训练

先按 [部署指南](../docs/OPERATIONS.md#2-安装视觉依赖) 安装视觉环境，并完成 ROS 工作区构建。参考环境为 Python 3.12、PyTorch 2.7.1 CPU、torchvision 0.22.1、Ultralytics 8.3.173、NumPy 1.26 和 OpenCV 4.6。使用支持相同 API 的版本时，训练结果可能略有差异。

```bash
source /opt/ros/jazzy/setup.bash
source ~/tracking_ws/install/setup.bash
source ~/jy_uav_external/vision/bin/activate
repo=~/tracking_ws/src/JY-UAV-Cooperative-Tracking
mkdir -p ~/jy_uav_external/car-training
cd ~/jy_uav_external/car-training
python "$repo/models/train_demo.py"
export MODEL_PATH="$PWD/car_demo/run/weights/best.pt"
```

脚本使用 240 张训练图和 48 张验证图，训练 40 轮。重复训练时请使用新目录，或按训练日志选择最新的 `run2` 等输出目录。已有本地演示权重可跳过训练，将 `MODEL_PATH` 指向该文件的绝对路径。只加载可信来源的权重。

### 用仓库检测器验证

```bash
python "$repo/models/check_demo.py"
# 可选，传入含单辆 car_01 的下视图，每个文件一帧
python "$repo/models/check_demo.py" /path/to/frame.png
```

默认用另一随机种子生成 12 张测试图，并追加 1 张无车负样本。每张正样本要求 ID 为 1、置信度至少 0.6 且检测框与标注框的交并比至少 0.5，空场景应无检测。传入外部图像时没有标注框，脚本只检查 ID 和置信度，并打印框坐标供人工核对。任一帧未通过会返回非零退出码。

## Archived model weights

YOLO weights are intentionally not committed to Git. Before publishing a
weight file, confirm that the training dataset, base model, and resulting
weights may legally be redistributed. Prefer a versioned GitHub Release asset;
use Git LFS only when the team accepts its storage and bandwidth limits.

The archived environment contained two distinct files:

| Archive name | SHA-256 |
| --- | --- |
| `best.pt` | `92BF01842048414B3555635E86A05A24979E5D816B46C093F899535BC1C0096F` |
| `best(1).pt` | `36B548A835067407E8B69DE7CD0B355DF210EE0ABB9BA4CA6276E471ACCA941B` |

Their provenance and final/obsolete status could not be determined from the
archive, so neither is silently labelled as the official model.

After obtaining an authorized model, configure the nodes explicitly:

```bash
export MODEL_PATH=/absolute/path/to/best.pt
```
