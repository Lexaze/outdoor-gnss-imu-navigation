# `husky_navigation` — Person 3: Autonomous Navigation & System Integration

Nav2 for the Husky A200 on rough terrain, waypoint missions (map or GPS), and the launch files that
join localization, terrain perception and navigation. Native Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic.

## Setup and run

```bash
./src/husky_navigation/setup.sh --install-deps   # once: apt packages, build, tests
./src/husky_navigation/run.sh sim                # terminal 1: Gazebo, Nav2, RViz
./src/husky_navigation/run.sh mission course     # terminal 2: drive and evaluate
```

In RViz, **Nav2 Goal** sends a single goal. Mission results (JSON, CSV, plot) go to `generated/navigation/`.

Do not install `ros-humble-ros-gz` or `ros-humble-clearpath-gz`: they conflict with `ros-humble-ros-gzharmonic`.

## How it fits together

```text
Gazebo ── /odom, /imu/data, /gps/fix ──► localization (Person 1) ── map→odom→base_link, /odometry/filtered ─┐
   │                                                                                                        ▼
   └───── /lidar/points ──► terrain_perception (Person 2) ── /traversability_map ──► global costmap ──►   Nav2
                                                          └─ /terrain/points_obstacles ──► both costmaps    │
   ▲                                                                                                        │
   └──────────────────────────────────────────── /cmd_vel ──────────────────────────────────────────────────┘
```

| Part | Choice | Why |
| :--- | :--- | :--- |
| Global planner | Smac 2D | Weighs terrain cost, so it detours around difficult ground |
| Controller | Regulated Pure Pursuit | Turns in place like a skid-steer; slows in curves and near obstacles |
| Global costmap | Terrain grid + obstacles | `1–99` become graded costs, `100` is blocked |
| Local costmap | Obstacle points only | The 0.2 m terrain grid overgrows objects by up to 0.4 m and closes passable gaps |

## Tasks

| Task | Where |
| :--- | :--- |
| 3.2, 3.4–3.7 Robot limits, costmaps, planner, controller, avoidance | `config/nav2_params.yaml` |
| 3.3 Odometry and TF | `config/ekf_standin.yaml`, `urdf/husky_nav.urdf`, `config/gz_bridge_nav.yaml` |
| 3.8 Waypoints (map and GPS) | `missions/`, `husky_navigation/missions.py`, `waypoint_mission.py` |
| 3.9 Terrain-aware navigation | `terrain_layer` in `config/nav2_params.yaml` |
| 3.10 Integration | `launch/full_system.launch.py` |
| 3.11 Evaluation | `husky_navigation/metrics.py`, `waypoint_mission.py` |

## Connecting Person 1's localization

Until it is merged, a stand-in EKF (wheel odometry + IMU, no GNSS) is used. To replace it, start the system
with `localization:=external` and publish:

- TF `map → odom` and `odom → base_link`
- `/odometry/filtered` (`nav_msgs/Odometry`)

Inputs from the simulation: `/odom`, `/imu/data`, `/gps/fix`. Use datum 9.0400, 38.7630 (map origin). Keep roll
and pitch in TF (`two_d_mode: false`), otherwise slopes look like obstacles to the terrain map.

## Results

Headless simulation with the stand-in localization. Errors are against the true simulator pose.

| Mission | Runs | Waypoints reached | Mean goal error | Min. clearance | Max. tilt |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `ramp_crossing`, terrain-aware | 3 | 6/6 | 0.22 m | 0.42 m | 0° |
| `ramp_crossing`, terrain-blind | 1 | 1/2 | – | – | 180° (drove off the ramp and rolled over) |
| `gps_demo` | 1 | 2/2 | 0.40 m | 1.00 m | 0° |
| `course` (36 m) | 1 | 5/5 | 0.73 m | 0.60 m | 0° |

Nav2 stops within 0.30 m of the *estimated* goal; the rest of the error is localization drift (up to 0.9 m on
`course`), which GNSS fusion should remove.

## Limits

- The terrain map never forgets obstacles, so something that moved away stays blocked for the global planner.
- The mission clearance metric covers the three `obstacle_*` models only, not the ramp, slope or rocks.
- GNSS-denied evaluation (Milestone 4) needs Person 1's module.
