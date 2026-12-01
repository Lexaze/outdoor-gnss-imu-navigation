Outdoor GNSS–IMU Navigation over Rough Terrain
Project Development README

Robot: Clearpath Husky A200
ROS 2 Distribution: Humble
Simulation: Gazebo (Clearpath Docker simulation environment)
Development Environment: Ubuntu running through WSL/Docker
Project Workspace: ~/outdoor_gnss_imu

1. Project Overview

The objective is to develop an outdoor autonomous navigation system for a Clearpath Husky A200 robot operating over rough terrain.

The system will eventually integrate:

GNSS positioning.
IMU measurements.
Wheel odometry.
LiDAR sensing.
EKF-based sensor fusion.
GNSS-denied navigation.
Terrain mapping and traversability estimation.
Nav2 waypoint navigation.

The current development stage focuses on establishing the robot description and simulation environment before implementing localization and navigation.

2. Environment and Technology Stack
Component	Selected configuration
Operating environment	Ubuntu / WSL
ROS 2	Humble
Docker	Installed and working
Robot	Clearpath Husky A200
Robot configuration	robot.yaml
Robot description	Xacro / URDF
Simulation	Gazebo
Simulation packages	clearpath_gz
Common packages	clearpath_common
Description generator	clearpath_generator_common
Docker images used

Development/common image:

bash
ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest


Simulation image:

bash
ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest


The following image was also tested:

bash
ghcr.io/clearpathrobotics/clearpath_docker:humble-dev-latest


However, clearpath_generator_common was not available in that image.

Important: The project has been standardized on ROS 2 Humble. Do not switch to Jazzy during subsequent development.

3. Project Directory Structure

Current workspace:

text
outdoor_gnss_imu/
│
├── README.md
│
├── configs/
│   └── husky_a200/
│       ├── robot.yaml
│       └── robot.urdf.xacro
│
├── generated/
│
└── clearpath_docker/
    ├── compose.yaml
    ├── compose.override.yaml.example
    ├── compose-sim-viz-nav2.yaml
    ├── compose.nvidia.yaml
    │
    ├── scripts/
    │   ├── cpr-sim.sh
    │   ├── cpr-nav2.sh
    │   ├── cpr-common.sh
    │   ├── cpr-viz.sh
    │   ├── cpr-dev.sh
    │   ├── cpr-robot.sh
    │   └── cpr-foxglove-bridge.sh
    │
    ├── docker/
    ├── config/
    └── test/


Note: generated/ exists but is currently empty. The robot description is generated directly into configs/husky_a200/.

4. Husky A200 Configuration

File:

text
configs/husky_a200/robot.yaml


Current content:

yaml
serial_number: a200-0000
version: 0


This is the minimal robot configuration currently being used.

No additional sensors or attachments have been configured yet.

5. Docker Environment Verification
5.1 Verify ROS 2 Humble

Command:

bash
docker run --rm \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest \
  -c '
source /opt/ros/humble/setup.bash
echo $ROS_DISTRO
'


Expected and observed output:

text
humble

5.2 Verify Clearpath generator

Command:

bash
docker run --rm \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest \
  -c '
source /opt/ros/humble/setup.bash

ros2 pkg prefix clearpath_generator_common

ros2 pkg executables clearpath_generator_common
'


Observed package prefix:

text
/opt/ros/humble


Available executables:

text
generate_bash
generate_description
generate_discovery_server
generate_semantic_description
generate_vcan
moveit_collision_updater


Result: PASSED

The Clearpath generator is available in the Humble common image.

5.3 Verify Clearpath simulation packages

The following image was downloaded successfully:

bash
docker pull \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest


Verification command:

bash
docker run --rm \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest \
  -c '
source /opt/ros/humble/setup.bash

ros2 pkg list | grep -E "clearpath|gazebo"

ros2 pkg prefix clearpath_gz
'


Observed Clearpath packages:

text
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


Package prefix:

text
/opt/ros/humble


Available Gazebo launch files:

text
/opt/ros/humble/share/clearpath_gz/launch/simulation.launch.py

/opt/ros/humble/share/clearpath_gz/launch/robot_spawn.launch.py

/opt/ros/humble/share/clearpath_gz/launch/gz_sim.launch.py


Result: PASSED

The required Clearpath simulation package and launch files are installed.

6. Robot Description Generation
6.1 Initial attempt

The first command used:

bash
ros2 run clearpath_generator_common generate_description \
  /config/husky_a200/robot.yaml \
  /generated


It failed with:

text
AssertionError


The generator expected a setup directory rather than an individual YAML file.

6.2 Correct generation command

The successful command was:

bash
cd ~/outdoor_gnss_imu

docker run --rm \
  -v ~/outdoor_gnss_imu/configs/husky_a200:/config \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest \
  -c '
source /opt/ros/humble/setup.bash

ros2 run clearpath_generator_common generate_description \
  -s /config/
'


Observed output:

text
Generated /config/robot.urdf.xacro


The trailing slash in /config/ is important. Without it, the generator previously produced an incorrectly concatenated path:

text
/configrobot.urdf.xacro

6.3 Generated file

Location:

text
configs/husky_a200/robot.urdf.xacro


Generated content:

xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="a200-0000">

  <!-- Common -->
  <xacro:include filename="$(find clearpath_platform_description)/urdf/common.urdf.xacro"/>

  <!-- Platform -->
  <xacro:include filename="$(find clearpath_platform_description)/urdf/a200/a200.urdf.xacro"/>
  <xacro:a200 wheel="default"/>


  <!-- Attachments -->


  <!-- Links -->


  <!-- Mounts -->


  <!-- Sensors -->


  <!-- Manipulators -->


  <!-- Extras -->


</robot>


The generated description identifies the robot as an A200 platform.

The attachments, links, mounts, sensors and manipulators sections are currently empty.

7. URDF Validation

The generated Xacro was successfully expanded into URDF.

Command:

bash
docker run --rm \
  -v ~/outdoor_gnss_imu/configs/husky_a200:/config \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-ci-common-latest \
  -c '
source /opt/ros/humble/setup.bash

ros2 run xacro xacro \
  /config/robot.urdf.xacro \
  > /tmp/husky.urdf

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


Observed output:

text
===== URDF VALIDATION =====
URDF generated successfully
Robot description:
<robot name="a200-0000">


Result: PASSED

The generated Xacro can be expanded into URDF.

This confirms successful description expansion, but Gazebo spawning has not yet been tested.

8. Current Development Status
Task	Status
Docker installation	Complete
ROS 2 Humble container	Verified
Clearpath common packages	Verified
Clearpath generator	Verified
Husky A200 configuration	Created
Husky Xacro generation	Complete
Xacro to URDF conversion	Passed
Gazebo simulation image	Downloaded
Gazebo package verification	Passed
Gazebo graphical launch	Pending
Husky spawning	Pending
LiDAR configuration	Pending
IMU configuration	Pending
GNSS configuration	Pending
Wheel odometry verification	Pending
EKF localization	Pending
GNSS outage testing	Pending
Terrain mapping	Pending
Traversability estimation	Pending
Nav2 integration	Pending
Experimental evaluation	Pending
9. Immediate Next Steps
Phase 1: Launch Gazebo

First inspect the simulation launch arguments.

bash
docker run --rm \
  -v ~/outdoor_gnss_imu/configs/husky_a200:/config \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest \
  -c '
source /opt/ros/humble/setup.bash

echo "===== SIMULATION LAUNCH ARGUMENTS ====="

ros2 launch clearpath_gz simulation.launch.py --show-args

echo
echo "===== GAZEBO GENERATOR EXECUTABLES ====="

ros2 pkg executables clearpath_generator_gz
'

Phase 2: Check graphical environment

The host appears to be running through WSL.

Check:

bash
echo "===== DISPLAY ====="
echo $DISPLAY

echo "===== WAYLAND ====="
echo $WAYLAND_DISPLAY

echo "===== GPU ====="
nvidia-smi


If nvidia-smi is unavailable, check the host's graphics configuration separately.

Phase 3: Spawn Husky A200

After checking the launch arguments and display access:

Configure the simulation environment.
Launch Gazebo.
Spawn the Husky A200.
Confirm that the robot is visible.
Inspect ROS topics.
Phase 4: Sensor Integration

Add and verify:

LiDAR.
IMU.
GNSS.
Wheel odometry.
Phase 5: Localization

Implement:

Local EKF.
Global EKF.
GNSS coordinate transformation.
Position comparison against simulation ground truth.
GNSS outage simulation.
Dead-reckoning drift evaluation.
Phase 6: Terrain-Aware Navigation

Implement:

Elevation mapping.
Slope estimation.
Roughness estimation.
Traversability costmap.
Nav2 integration.
GNSS waypoint navigation.
Phase 7: Experimental Evaluation

Compare at least these configurations:

GNSS + IMU + wheel odometry.
IMU + wheel odometry during GNSS outage.
Navigation without terrain-aware costmap.
Navigation with terrain-aware costmap.

Evaluate localization error, outage drift, waypoint completion, route length and terrain-related navigation failures.

10. Useful References
Clearpath repositories
Clearpath Docker: https://github.com/clearpathrobotics/clearpath_docker
Clearpath Common: https://github.com/clearpathrobotics/clearpath_common
Clearpath Simulator: https://github.com/clearpathrobotics/clearpath_simulator
Clearpath documentation: https://docs.clearpathrobotics.com/
Course reference
AAU MSc Robotics Labs: https://github.com/berito/aau-msc-robotics-labs
ROS 2 packages to investigate
robot_localization: https://github.com/cra-ros-pkg/robot_localization
Navigation2: https://github.com/ros-navigation/navigation2
11. Important Development Rules
Use ROS 2 Humble consistently.
Use the Clearpath Docker images rather than mixing host ROS packages with container packages.
Keep the original robot configuration backed up before making modifications.
Validate every generated Xacro before proceeding to simulation.
Test each sensor independently before implementing sensor fusion.
Do not implement terrain-aware navigation before basic Nav2 navigation works.
Record experimental results and simulation parameters for reproducibility.
12. Exact Point to Resume

Current stopping point:

The Husky A200 robot description has been generated and successfully converted from Xacro to URDF.

The Clearpath Gazebo simulation image is installed, and the clearpath_gz package is available.

The next command to execute is:

bash
docker run --rm \
  -v ~/outdoor_gnss_imu/configs/husky_a200:/config \
  --entrypoint bash \
  ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest \
  -c '
source /opt/ros/humble/setup.bash

ros2 launch clearpath_gz simulation.launch.py --show-args

ros2 pkg executables clearpath_generator_gz
'


Then check the host display:

bash
echo $DISPLAY
echo $WAYLAND_DISPLAY
nvidia-smi


Do not repeat the Docker installation, generator installation, robot configuration creation or URDF validation. These steps have already been completed successfully.

Continue from Gazebo launch and Husky spawning.
