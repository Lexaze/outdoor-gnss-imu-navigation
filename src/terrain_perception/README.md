# `terrain_perception` — Person 2: Terrain Perception & Traversability Analysis

ROS 2 Humble package for **Project #4: Outdoor GNSS–IMU Navigation over Rough Terrain** (Clearpath Husky A200).

## Pipeline Overview

```text
3D LiDAR PointCloud2 (/points)
        │
        ▼
1. Preprocessing (preprocessing.py)         — Task 2.3: NaN/inf removal, range & body crop, voxel downsample
        │
        ▼
2. Ground Segmentation (ground_segmentation.py) — Task 2.4: coarse local-min ground surface vs. obstacles
        │
        ▼
3. 2D Elevation Map (elevation_map.py)      — Task 2.5: persistent grid storing height, variance, counts
        │
        ▼
4. Terrain Analysis & Traversability        — Tasks 2.6, 2.7: slope, roughness, step height → OccupancyGrid
   (traversability.py)
        │
        ▼
5. ROS 2 Node, RViz & Evaluation            — Tasks 2.2, 2.8, 2.9
```

## Team Task Mapping

| Task | Description | Module / File |
| :--- | :--- | :--- |
| 2.1 | 3D LiDAR configuration | [`config/husky_lidar_snippet.yaml`](config/husky_lidar_snippet.yaml) |
| 2.2 | Point cloud acquisition & inspection | [`terrain_perception/terrain_perception_node.py`](terrain_perception/terrain_perception_node.py) |
| 2.3 | Point cloud preprocessing | [`terrain_perception/preprocessing.py`](terrain_perception/preprocessing.py) |
| 2.4 | Ground segmentation | [`terrain_perception/ground_segmentation.py`](terrain_perception/ground_segmentation.py) |
| 2.5 | 2D elevation mapping | [`terrain_perception/elevation_map.py`](terrain_perception/elevation_map.py) |
| 2.6 | Slope, roughness, height variation & step analysis | [`terrain_perception/traversability.py`](terrain_perception/traversability.py) |
| 2.7 | Traversability classification (`OccupancyGrid`) | [`terrain_perception/traversability.py`](terrain_perception/traversability.py) |
| 2.8 | RViz visualization | [`rviz/terrain_perception.rviz`](rviz/terrain_perception.rviz) |
| 2.9 | Evaluation on flat, ramps, uneven terrain & obstacles | [`terrain_perception/evaluate.py`](terrain_perception/evaluate.py) + [`test/`](test/) |

## Setup & Run (Both Native and Docker Supported)

Like the course labs, this package includes [`setup.sh`](setup.sh) and [`run.sh`](run.sh) so you can run **either natively (without Docker)** or **inside Clearpath's Docker container** alongside the Husky A200 Gazebo simulation.

### Option A — Native (No Docker, Safe With `ros-humble-ros-gzharmonic`)

```bash
# One-time setup: checks deps (never installs ros-gz), builds, runs pytest + eval plots
./src/terrain_perception/setup.sh
# Add --install-deps if any required Ubuntu/ROS package is missing:
./src/terrain_perception/setup.sh --install-deps

# Full native Gazebo Harmonic rough-terrain simulation + 3D LiDAR + RViz2
./src/terrain_perception/run.sh gazebo
# Headless server-only Gazebo:
./src/terrain_perception/run.sh gazebo-headless

# Standalone synthetic demos (no Gazebo needed)
./src/terrain_perception/run.sh demo dev
./src/terrain_perception/run.sh demo unseen
./src/terrain_perception/run.sh demo-headless dev

# Run against a native 3D LiDAR / Gazebo Harmonic topic
./src/terrain_perception/run.sh native-lidar /points

# Tests & offline evaluation plots (saved to generated/terrain_eval/)
./src/terrain_perception/run.sh test
./src/terrain_perception/run.sh eval
```

### Option B — Clearpath Docker (With Husky A200 Gazebo Fortress Sim)

Docker builds go into `build_docker/` and `install_docker/` so they never overwrite your native `build/` and `install/` folders:

```bash
# One-time setup inside ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest
./src/terrain_perception/setup.sh --docker

# Run connected to Husky A200 Gazebo simulation (after adding 3D LiDAR from husky_lidar_snippet.yaml)
./src/terrain_perception/run.sh docker /cpr_a200_0000/sensors/lidar3d_0/points

# Or run the synthetic demo headless inside Docker
./src/terrain_perception/run.sh docker-demo dev
```

### Manual ROS 2 Commands (if preferred)

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/outdoor-gnss-imu-navigation/install/setup.bash

ros2 launch terrain_perception demo_synthetic.launch.py scenario:=dev rviz:=true
ros2 launch terrain_perception terrain_perception.launch.py \
  input_cloud_topic:=/cpr_a200_0000/sensors/lidar3d_0/points \
  target_frame:=odom \
  use_sim_time:=true \
  rviz:=true
```

## Proposed ROS 2 Interfaces (Team Contract)

| Topic | Type | Direction | Notes |
| :--- | :--- | :--- | :--- |
| `/points` | `sensor_msgs/msg/PointCloud2` | Input | Remap from `/cpr_a200_0000/sensors/lidar3d_0/points` in Clearpath sim |
| `/terrain/points_filtered` | `sensor_msgs/msg/PointCloud2` | Output | Preprocessed cloud |
| `/terrain/points_ground` | `sensor_msgs/msg/PointCloud2` | Output | Segmented ground points |
| `/terrain/points_obstacles` | `sensor_msgs/msg/PointCloud2` | Output | Segmented non-ground obstacle points |
| `/elevation_map` | `nav_msgs/msg/OccupancyGrid` | Output | Normalized height visualization (0–100, `-1` unknown) |
| `/terrain/slope_map` | `nav_msgs/msg/OccupancyGrid` | Output | Normalized slope visualization (0–100, `-1` unknown) |
| `/terrain/roughness_map` | `nav_msgs/msg/OccupancyGrid` | Output | Normalized roughness visualization (0–100, `-1` unknown) |
| `/traversability_map` | `nav_msgs/msg/OccupancyGrid` | Output | **Main handoff to Person 3 (Nav2):** `0` traversable, `1–99` difficult, `100` non-traversable, `-1` unknown |

## OccupancyGrid Cost Convention for Person 3 (Nav2)

| Value | Class | Meaning |
| :--- | :--- | :--- |
| `-1` | Unknown | Not yet observed by 3D LiDAR |
| `0` | Traversable | Flat, smooth, safe for normal speed |
| `1–99` | Difficult | Moderate slope/roughness/step — planner avoids when a safer route exists |
| `100` | Non-traversable | Steep slope, high roughness, large step/ledge, or discrete obstacle |
