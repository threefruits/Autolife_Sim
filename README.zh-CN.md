# Autolife_Sim

[English](README.md)

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Isaac Sim](https://img.shields.io/badge/Isaac%20Sim-5.1-76B900)
![Python](https://img.shields.io/badge/Simulator%20Python-3.11-3776AB)
![License](https://img.shields.io/badge/License-Apache--2.0-blue)

<p align="center">
  <img src="docs/assets/autolife-sim-hero.png" alt="Isaac Sim 中的 Autolife 机器人" width="100%">
</p>

Autolife_Sim 是 Autolife 机器人的 ROS 2 + Isaac Sim 仿真工作空间。它可以把
机器人加载到 MolmoSpaces、新版 RLS 交互场景、旧版 RLS 扫描场景，以及最小桌面场景中，并将仿真关节和
传感器连接到 ROS 2 controllers、RViz，以及可选的 Autolife-Planning。

## 主要功能

- MolmoSpaces、RLS 和本地 USD 共用同一个仿真启动入口。
- 提供关节状态、关节命令、相机、LiDAR、IMU 和 TF 的 ROS 2 bridge。
- 提供带命令仲裁和运行时检查的 ROS-native controllers。
- 可选接入基于 ROS 2 actions 的 Autolife-Planning。

## 系统架构

```mermaid
flowchart LR
    Scene["MolmoSpaces / RLS / 本地 USD"] --> Isaac["Isaac Sim + Autolife USD"]
    Isaac -->|关节状态 + 传感器| ROS["ROS 2 Jazzy"]
    ROS --> Control["Controllers + command mux"]
    Control -->|关节命令| Isaac
    ROS --> RViz["RViz"]
    Planning["Autolife-Planning（可选）"] --> ROS
```

仿真环境使用 Python 3.11；controllers 和 RViz 使用系统 ROS 2 Jazzy 的
Python 3.12。两侧通过 DDS 通信，不应在同一个终端混合 Python 路径。

## 环境要求

| 组件 | 已验证版本 |
| --- | --- |
| Ubuntu | 24.04 |
| ROS 2 | Jazzy |
| 仿真环境 Python | 3.11 |
| Isaac Sim | 5.1.0 |
| MolmoSpaces resource manager | `0.0.1b4` |

还需要 Isaac Sim 支持的 NVIDIA GPU、Git 和 Conda。
MolmoSpaces 资产需要单独下载，不会提交到本仓库。

## 安装

克隆仓库。下面的目录名只是推荐值；脚本会根据自身位置自动确定仓库根目录。

```bash
git clone https://github.com/Jiaxuan0Lin/Autolife_Sim.git
cd Autolife_Sim
```

创建统一的仿真环境：

```bash
scripts/setup_autolife_sim_env.sh
```

脚本会创建 Python 3.11 Conda 环境，直接安装 NVIDIA Isaac Sim 5.1
及其扩展缓存，然后安装 `requirements/autolife_sim.txt` 中的 MolmoSpaces
资源管理器及其依赖。场景资产在下面的步骤中单独下载。

如果目标环境已经存在，脚本会复用该环境。需要克隆其他 Python 3.11 环境时，
可显式指定来源：

```bash
AUTOLIFE_SIM_CLONE_FROM=my_existing_env scripts/setup_autolife_sim_env.sh
```

NVIDIA 许可和安装要求见
[Isaac Sim Python 安装说明](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_python.html)。
阅读并同意 EULA 后，可添加 `--accept-licenses` 进行非交互式接受。

在系统 ROS 2 终端编译工作空间：

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

下载当前配置所需的 MolmoSpaces 场景资产：

```bash
source scripts/activate_autolife_sim.sh
python src/autolife_simulation/scripts/download_molmospace_scene.py
```

下载缓存默认位于 `.cache/molmospaces`，稳定资产视图位于
`src/asset/usd/molmospaces`。二者都从仓库根目录解析，也可以通过命令行参数覆盖。

## 快速开始

仿真和系统 ROS 2 应分别在不同终端运行。

### 1. 启动仿真

```bash
source scripts/activate_autolife_sim.sh
python src/autolife_simulation/scripts/start_autolife_simulation.py \
  --scene-model molmospace_scene \
  --steps -1
```

默认启动 MolmoSpaces；使用 `--scene-model` 切换场景：

| 参数值 | 场景来源 |
| --- | --- |
| `molmospace_scene` | 配置的 MolmoSpaces 场景 |
| `desk` | 本地桌面场景 |
| `rls` | 新版 Robot Living Studio，含 7 个厨房交互机构和 19 件可移动家具，其中两把为转椅 |
| `rls2` | 原始 RLS 扫描场景，仅替换为可开门冰箱和微波炉 |

服务器运行时可加 `--headless`；完整参数见 `--help`。

新版 `rls` 已包含场景、碰撞体和贴图。可直接在仿真环境中运行以下命令。

```bash
python src/autolife_simulation/scripts/start_autolife_simulation.py --scene-model rls
```

只有旧版 `rls2` 需要先运行 `scripts/build_rls_scenes.sh --variant rls2 --source-root ~/work/rls-digital-twin`。
关节方向、Windows 启动步骤和物理验证方法见 [RLS 场景文档](src/autolife_simulation/RLS.md)。

### 2. 启动 ROS 2 controllers

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch autolife_control controllers.launch.py
```

### 3. 查看传感器

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
rviz2 -d install/autolife_sensors/share/autolife_sensors/rviz/autolife_sensors.rviz
```

需要验证运行状态时，可以执行：

```bash
python3 src/autolife_control/test/controller_test_runner.py --interactive
python3 src/autolife_sensors/test/sensor_test_runner.py
```

## 可选 Planning Bridge

Autolife-Planning 使用原生规划扩展和系统 ROS Python ABI，因此仍保留为独立的
可选环境。激活其环境后，在仿真和 controllers 已运行的情况下启动 bridge：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch autolife_planning_bridge planning.launch.py
```

只有当 planner 不在当前环境中时，才需要设置 `AUTOLIFE_PLANNING_ROOT`、
`AUTOLIFE_PLANNING_PYTHON_SITE` 或 `AUTOLIFE_PLANNING_PYTHON`。详细说明见
[planning bridge 文档](src/autolife_planning_bridge/README.md)。

## 配置文件

| 文件 | 用途 |
| --- | --- |
| `src/autolife_simulation/config/molmospace_scene.json` | MolmoSpaces 资产、出生点、物理和交互参数 |
| `src/autolife_simulation/config/desk.json` | 本地桌面场景配置 |
| `src/autolife_simulation/config/autolife.json` | 机器人 drive 和控制配置 |
| `src/autolife_control/launch/controllers.launch.py` | ROS 2 controller 启动配置 |
| `src/autolife_sensors/test/sensor_test_config.yaml` | 传感器运行时验证配置 |



## 仓库结构

```text
Autolife_Sim/
├── requirements/                 # 固定的仿真依赖
├── scripts/                      # 环境安装和激活脚本
├── src/
│   ├── asset/                    # 机器人、传感器和本地场景资产
│   ├── autolife_description/     # URDF/Xacro 和可视化
│   ├── autolife_control/         # Controllers 和 command mux
│   ├── autolife_hardware/        # ros2_control hardware interface
│   ├── autolife_planning_bridge/ # 可选 planning actions
│   ├── autolife_planning_msgs/   # Planning action 定义
│   ├── autolife_sensors/         # 传感器验证和 RViz
│   └── autolife_simulation/      # Isaac Sim 集成
└── README.md
```

各 ROS 包的接口见
[autolife_simulation](src/autolife_simulation/README.md)、
[autolife_control](src/autolife_control/README.md) 和
[autolife_sensors](src/autolife_sensors/README.md)。

## 许可证与上游项目

本仓库使用 [Apache License 2.0](LICENSE)。外部仿真器、数据集和资产保留各自的
许可证：

- [NVIDIA Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/)
- [MolmoSpaces](https://github.com/allenai/molmospaces)
- [Autolife-Planning](https://github.com/AdaCompNUS/Autolife-Planning)
