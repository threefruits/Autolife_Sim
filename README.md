# Autolife_Sim

[简体中文](README.zh-CN.md)

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Isaac Sim](https://img.shields.io/badge/Isaac%20Sim-5.1-76B900)
![Python](https://img.shields.io/badge/Simulator%20Python-3.11-3776AB)
![License](https://img.shields.io/badge/License-Apache--2.0-blue)

<p align="center">
  <img src="docs/assets/autolife-sim-hero.png" alt="Autolife robot in Isaac Sim" width="100%">
</p>

Autolife_Sim is the ROS 2 and Isaac Sim workspace for the Autolife robot. It
loads the robot into MolmoSpaces, the interactive RLS studio, legacy RLS scans, or a minimal desk scene and
connects simulation joints and sensors to ROS 2 controllers, RViz, and the
optional Autolife-Planning stack.

## Features

- A single simulator entry point for MolmoSpaces, RLS, and local USD
  scenes.
- ROS 2 joint-state, joint-command, camera, LiDAR, IMU, and TF bridges.
- ROS-native controllers with command arbitration and runtime checks.
- Optional ROS 2 actions backed by Autolife-Planning.

## Architecture

```mermaid
flowchart LR
    Scene["MolmoSpaces / RLS / local USD"] --> Isaac["Isaac Sim + Autolife USD"]
    Isaac -->|joint states + sensors| ROS["ROS 2 Jazzy"]
    ROS --> Control["Controllers + command mux"]
    Control -->|joint command| Isaac
    ROS --> RViz["RViz"]
    Planning["Autolife-Planning (optional)"] --> ROS
```

The simulator runs in Python 3.11. Controllers and RViz run in the system ROS
2 Jazzy environment (Python 3.12) and communicate with Isaac Sim through DDS.

## Requirements

| Component | Validated version |
| --- | --- |
| Ubuntu | 24.04 |
| ROS 2 | Jazzy |
| Python in the simulator environment | 3.11 |
| Isaac Sim | 5.1.0 |
| MolmoSpaces resource manager | `0.0.1b4` |

An NVIDIA GPU supported by Isaac Sim, Git, and Conda are required.
MolmoSpaces assets are downloaded separately and are not committed to this
repository.

## Installation

Clone the repository. The directory name below is only a convention; scripts
discover the repository root from their own location.

```bash
git clone https://github.com/Jiaxuan0Lin/Autolife_Sim.git
cd Autolife_Sim
```

Create the unified simulator environment:

```bash
scripts/setup_autolife_sim_env.sh
```

The script creates a Python 3.11 Conda environment, installs Isaac Sim 5.1
and its extension cache directly from NVIDIA, then installs the MolmoSpaces
resource manager and its dependencies from `requirements/autolife_sim.txt`.
Scene assets are downloaded separately in the step below.

An existing environment is reused if present. To clone another Python 3.11
environment instead of creating a fresh one:

```bash
AUTOLIFE_SIM_CLONE_FROM=my_existing_env scripts/setup_autolife_sim_env.sh
```

See the [Isaac Sim Python installation guide](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_python.html)
for NVIDIA's EULA and installation requirements. After reviewing the EULA,
pass `--accept-licenses` for non-interactive acceptance.

Build the ROS 2 workspace in a system-ROS terminal:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Install the assets required by the configured MolmoSpaces scene:

```bash
source scripts/activate_autolife_sim.sh
python src/autolife_simulation/scripts/download_molmospace_scene.py
```

Downloaded data is cached under `.cache/molmospaces`; the stable asset view is
created under `src/asset/usd/molmospaces`. Both directories are resolved from
the repository root and can be overridden through command-line arguments.

## Quick Start

Use separate terminals for the simulator and system ROS 2.

### 1. Start the simulator

```bash
source scripts/activate_autolife_sim.sh
python src/autolife_simulation/scripts/start_autolife_simulation.py \
  --scene-model molmospace_scene \
  --steps -1
```

MolmoSpaces is the default. Select the scene with `--scene-model`:

| Value | Scene source |
| --- | --- |
| `molmospace_scene` | Configured MolmoSpaces scene |
| `desk` | Local desk scene |
| `rls` | Robot Living Studio with seven kitchen mechanisms and 19 movable items including two swivel chairs |
| `rls2` | Original RLS scans with only the fridge and microwave replaced by openable assets |

Use `--headless` for server execution and `--help` for all launcher options.

The `rls` scene includes its geometry, collisions and textures. Run the following
command in the simulation environment.

```bash
python src/autolife_simulation/scripts/start_autolife_simulation.py --scene-model rls
```

Only the legacy `rls2` scene needs the scan build step. Run
`scripts/build_rls_scenes.sh --variant rls2 --source-root ~/work/rls-digital-twin`
for that scene. See the [RLS guide](src/autolife_simulation/RLS.md) for Windows
startup, joint directions and physics checks.

### 2. Start ROS 2 controllers

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch autolife_control controllers.launch.py
```

### 3. Inspect sensors

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
rviz2 -d install/autolife_sensors/share/autolife_sensors/rviz/autolife_sensors.rviz
```

Runtime checks are available when needed:

```bash
python3 src/autolife_control/test/controller_test_runner.py --interactive
python3 src/autolife_sensors/test/sensor_test_runner.py
```

## Optional Planning Bridge

Autolife-Planning remains a separate optional environment because it uses
native planning extensions and the system ROS Python ABI. With its environment
active, launch the bridge after the simulator and controllers:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch autolife_planning_bridge planning.launch.py
```

Set `AUTOLIFE_PLANNING_ROOT`, `AUTOLIFE_PLANNING_PYTHON_SITE`, or
`AUTOLIFE_PLANNING_PYTHON` only when the planner is not installed in the active
environment. See the [planning bridge documentation](src/autolife_planning_bridge/README.md).

## Configuration

| File | Purpose |
| --- | --- |
| `src/autolife_simulation/config/molmospace_scene.json` | MolmoSpaces asset, spawn, physics, and interaction settings |
| `src/autolife_simulation/config/desk.json` | Local desk scene settings |
| `src/autolife_simulation/config/autolife.json` | Robot drive and control configuration |
| `src/autolife_control/launch/controllers.launch.py` | ROS 2 controller launch configuration |
| `src/autolife_sensors/test/sensor_test_config.yaml` | Sensor runtime validation settings |

Project-local generated data lives in `.deps/`, `.cache/`, `build/`, `install/`,
and `log/`; these paths are ignored by Git.

## Repository Layout

```text
Autolife_Sim/
├── requirements/                 # Simulator resource dependencies
├── scripts/                      # Environment setup and activation
├── src/
│   ├── asset/                    # Robot, sensor, and local scene assets
│   ├── autolife_description/     # URDF/Xacro and visualization
│   ├── autolife_control/         # Controllers and command mux
│   ├── autolife_hardware/        # ros2_control hardware interface
│   ├── autolife_planning_bridge/ # Optional planning actions
│   ├── autolife_planning_msgs/   # Planning action definitions
│   ├── autolife_sensors/         # Sensor bridge validation and RViz
│   └── autolife_simulation/      # Isaac Sim integration
└── README.zh-CN.md
```

Package-level interfaces are documented in
[autolife_simulation](src/autolife_simulation/README.md),
[autolife_control](src/autolife_control/README.md), and
[autolife_sensors](src/autolife_sensors/README.md).

## License and Upstream Projects

This repository is licensed under the [Apache License 2.0](LICENSE). External
simulators, datasets, and assets retain their own licenses:

- [NVIDIA Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/)
- [MolmoSpaces](https://github.com/allenai/molmospaces)
- [Autolife-Planning](https://github.com/AdaCompNUS/Autolife-Planning)
# WBTAMP benchmark scenes

The five scenes from `../WBTAMP/benchmark.pdf` are generated from one shared
geometric description in WBTAMP. Launcher names are `wbtamp1` through `wbtamp5`.

```bash
source scripts/activate_autolife_sim.sh
python src/autolife_simulation/scripts/start_autolife_simulation.py --scene-model wbtamp4
```

Regenerate assets/configurations using WBTAMP's
`scripts/benchmark_isaac_five.py --build-only`, followed in the Isaac environment
by `scripts/render_isaac_benchmarks.py --build-only`. Configurations preserve the
planning initial joint posture. USD files retain movable rigid bodies and the
fridge hinge; keypose replay overrides physics only in a session layer.

Planning, keypose videos, ACT demonstrations/training, controller validation and
scope are documented in [WBTAMP's benchmark guide](../WBTAMP/docs/ISAAC_BENCHMARKS.md).

