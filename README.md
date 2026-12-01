# Outdoor GNSS–IMU Navigation over Rough Terrain — Project Development README

* **Robot:** Clearpath Husky A200
* **ROS 2 Distribution:** Humble
* **Simulation:** Gazebo (Clearpath Docker simulation environment)
* **Development Environment:** Ubuntu running through WSL/Docker
* **Project Workspace:** `~/outdoor_gnss_imu`

---

## 1. Project Overview

The objective is to develop an outdoor autonomous navigation system for a **Clearpath Husky A200** robot operating over rough terrain.

The system will eventually integrate:
* GNSS positioning
* IMU measurements
* Wheel odometry
* LiDAR sensing
* EKF-based sensor fusion
* GNSS-denied navigation
* Terrain mapping and traversability estimation
* Nav2 waypoint navigation

The current development stage focuses on establishing the robot description and simulation environment before implementing localization and navigation.

---

## 2. Environment and Technology Stack

| Component | Selected Configuration |
| :--- | :--- |
| **Operating environment** | Ubuntu / WSL |
| **ROS 2** | Humble |
| **Docker** | Installed and working |
| **Robot** | Clearpath Husky A200 |
| **Robot configuration** | `robot.yaml` |
| **Robot description** | Xacro / URDF |
| **Simulation** | Gazebo |
| **Simulation packages** | `clearpath_gz` |
| **Common packages** | `clearpath_common` |
| **Description generator** | `clearpath_generator_common` |

### Docker Images Used

**Development / common image:**
```bash
ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest
```

**Simulation image:**
```bash
ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest
```

**Other tested image (not used):**
```bash
ghcr.io/clearpathrobotics/clearpath_docker:humble-dev-latest
```
*(Note: `clearpath_generator_common` was not available in `humble-dev-latest`.)*

> **Important:** The project has been standardized on **ROS 2 Humble**. Do not switch to Jazzy during subsequent development.

---

## 3. Project Directory Structure

Current workspace layout:

```text
outdoor_gnss_imu/
├── README.md
├── configs/
│   └── husky_a200/
│       ├── robot.yaml
│       └── robot.urdf.xacro
├── generated/
└── clearpath_docker/
    ├── compose.yaml
    ├── compose.override.yaml.example
    ├── compose-sim-viz-nav2.yaml
    ├── compose.nvidia.yaml
    ├── scripts/
    │   ├── cpr-sim.sh
    │   ├── cpr-nav2.sh
    │   ├── cpr-common.sh
    │   ├── cpr-viz.sh
    │   ├── cpr-dev.sh
    │   ├── cpr-robot.sh
    │   └── cpr-foxglove-bridge.sh
    ├── docker/
    ├── config/
    └── test/
```

> **Note:** `generated/` exists but is currently empty. The robot description is generated directly into `configs/husky_a200/`.

---

## 4. Husky A200 Configuration

**File:** `configs/husky_a200/robot.yaml`

**Current content:**
```yaml
serial_number: a200-0000
version: 0
```

This is the minimal robot configuration currently being used. No additional sensors or attachments have been configured yet.

---

## 5. Docker Environment Verification

### 5.1 Verify ROS 2 Humble

**Command:**
```bash
docker run --rm \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest \
  -c '
source /opt/ros/humble/setup.bash
echo $ROS_DISTRO
'
```

**Expected and observed output:**
```text
humble
```

### 5.2 Verify Clearpath Generator

**Command:**
```bash
docker run --rm \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest \
  -c '
source /opt/ros/humble/setup.bash
ros2 pkg prefix clearpath_generator_common
ros2 pkg executables clearpath_generator_common
'
```

**Observed package prefix:**
```text
/opt/ros/humble
```

**Available executables:**
```text
generate_bash
generate_description
generate_discovery_server
generate_semantic_description
generate_vcan
moveit_collision_updater
```

**Result:** **PASSED** — The Clearpath generator is available in the Humble common image.

### 5.3 Verify Clearpath Simulation Packages

**Pull command:**
```bash
docker pull ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest
```

**Verification command:**
```bash
docker run --rm \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest \
  -c '
source /opt/ros/humble/setup.bash
ros2 pkg list | grep -E "clearpath|gazebo"
ros2 pkg prefix clearpath_gz
'
```

**Observed Clearpath packages:**
```text
clearpath_common
clearpath_config
clearpath_control
clearpath_description
clearpath_generator_common
clearpath_generator_gz
clearpath_gz
clearpath_manipulators
clearpath_manipulators_description
clearpath_mecanum_drive_controller
clearpath_mounts_description
clearpath_platform_description
clearpath_sensors_description
clearpath_viz
```

**Package prefix:**
```text
/opt/ros/humble
```

**Available Gazebo launch files:**
```text
/opt/ros/humble/share/clearpath_gz/launch/simulation.launch.py
/opt/ros/humble/share/clearpath_gz/launch/robot_spawn.launch.py
/opt/ros/humble/share/clearpath_gz/launch/gz_sim.launch.py
```

**Result:** **PASSED** — The required Clearpath simulation package and launch files are installed.

---

## 6. Robot Description Generation

### 6.1 Initial Attempt

**Command:**
```bash
ros2 run clearpath_generator_common generate_description \
  /config/husky_a200/robot.yaml \
  /generated
```

**Outcome:** Failed with `AssertionError`. The generator expected a setup directory (`-s`) rather than an individual YAML file.

### 6.2 Correct Generation Command

**Command:**
```bash
cd ~/outdoor_gnss_imu

docker run --rm \
  -v ~/outdoor_gnss_imu/configs/husky_a200:/config \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest \
  -c '
source /opt/ros/humble/setup.bash
ros2 run clearpath_generator_common generate_description -s /config/
'
```

**Observed output:**
```text
Generated /config/robot.urdf.xacro
```

> **Note:** The trailing slash in `/config/` is required. Without it, the generator produced an incorrectly concatenated path (`/configrobot.urdf.xacro`).

### 6.3 Generated File

**Location:** `configs/husky_a200/robot.urdf.xacro`

**Generated content:**
```xml
<xacro:include filename="$(find clearpath_platform_description)/urdf/common.urdf.xacro"/>
<xacro:include filename="$(find clearpath_platform_description)/urdf/a200/a200.urdf.xacro"/>
<xacro:a200 wheel="default"/>
```

The generated description identifies the robot as an **A200** platform. The attachments, links, mounts, sensors, and manipulators sections are currently empty.

---

## 7. URDF Validation

The generated Xacro was successfully expanded into a URDF file.

**Command:**
```bash
docker run --rm \
  -v ~/outdoor_gnss_imu/configs/husky_a200:/config \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest \
  -c '
source /opt/ros/humble/setup.bash

ros2 run xacro xacro \
  /config/robot.urdf.xacro > /tmp/husky.urdf

echo "===== URDF VALIDATION ====="
if [ -s /tmp/husky.urdf ]; then
  echo "URDF generated successfully"
  echo "Robot description:"
  grep "<robot" /tmp/husky.urdf | head -1
else
  echo "URDF generation failed"
  exit 1
fi
'
```

**Observed output:**
```text
===== URDF VALIDATION =====
URDF generated successfully
Robot description:
<robot name="a200-0000" xmlns:xacro="http://ros.org">
```

**Result:** **PASSED** — The generated Xacro expands cleanly into URDF. Gazebo spawning has not yet been tested.

---

## 8. Current Development Status

| Task | Status |
| :--- | :--- |
| Docker installation | Complete |
| ROS 2 Humble container | Verified |
| Clearpath common packages | Verified |
| Clearpath generator | Verified |
| Husky A200 configuration | Created |
| Husky Xacro generation | Complete |
| Xacro to URDF conversion | Passed |
| Gazebo simulation image | Downloaded |
| Gazebo package verification | Passed |
| Gazebo graphical launch | Pending |
| Husky spawning | Pending |
| LiDAR configuration | Pending |
| IMU configuration | Pending |
| GNSS configuration | Pending |
| Wheel odometry verification | Pending |
| EKF localization | Pending |
| GNSS outage testing | Pending |
| Terrain mapping | Pending |
| Traversability estimation | Pending |
| Nav2 integration | Pending |
| Experimental evaluation | Pending |

---

## 9. Immediate Next Steps

### Phase 1: Inspect Simulation Launch Arguments

Inspect the available launch arguments for `clearpath_gz`:

```bash
docker run --rm \
  -v ~/outdoor_gnss_imu/configs/husky_a200:/config \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest \
  -c '
source /opt/ros/humble/setup.bash

echo "===== SIMULATION LAUNCH ARGUMENTS ====="
ros2 launch clearpath_gz simulation.launch.py --show-args

echo ""
echo "===== GAZEBO GENERATOR EXECUTABLES ====="
ros2 pkg executables clearpath_generator_gz
'
```

### Phase 2: Check Graphical Environment (WSL2)

Verify X11/Wayland display variables and GPU availability on the WSL host:

```bash
