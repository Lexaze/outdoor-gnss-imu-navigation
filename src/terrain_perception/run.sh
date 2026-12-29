#!/usr/bin/env bash
# Convenience runner for Person 2 (terrain_perception) — both Native and Docker modes.
#
# Usage:
#   ./src/terrain_perception/run.sh gazebo                    # Native Gazebo Harmonic + RViz
#   ./src/terrain_perception/run.sh gazebo-headless           # Native Gazebo server-only (no GUI)
#   ./src/terrain_perception/run.sh demo [dev|unseen]         # Native synthetic + RViz
#   ./src/terrain_perception/run.sh demo-headless [dev|unseen]# Native synthetic (no RViz)
#   ./src/terrain_perception/run.sh native-lidar [topic]      # Native real/Gazebo Harmonic LiDAR
#   ./src/terrain_perception/run.sh eval                      # Offline eval + PNG plots
#   ./src/terrain_perception/run.sh test                      # Unit tests (pytest)
#   ./src/terrain_perception/run.sh docker [topic]            # Run inside Clearpath Docker
#   ./src/terrain_perception/run.sh docker-demo [dev|unseen]  # Synthetic demo inside Docker

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
EVAL_OUT="${REPO_ROOT}/generated/terrain_eval"
DOCKER_IMAGE="${CLEARPATH_SIM_IMAGE:-ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest}"

source_native() {
  if [[ ! -f "${REPO_ROOT}/install/setup.bash" ]]; then
    echo "Native build not found. Run ./src/terrain_perception/setup.sh first." >&2
    exit 1
  fi
  set +u
  source /opt/ros/humble/setup.bash
  source "${REPO_ROOT}/install/setup.bash"
  set -u
}

require_docker_build() {
  if [[ ! -f "${REPO_ROOT}/install_docker/setup.bash" ]]; then
    echo "Docker build not found. Run ./src/terrain_perception/setup.sh --docker first." >&2
    exit 1
  fi
}

CMD="${1:-help}"
shift || true

case "$CMD" in
  gazebo)
    source_native
    exec ros2 launch terrain_perception gazebo_rough_terrain.launch.py gui:=true rviz:=true
    ;;
  gazebo-headless)
    source_native
    exec ros2 launch terrain_perception gazebo_rough_terrain.launch.py gui:=false rviz:=false
    ;;
  demo)
    SCENARIO="${1:-dev}"
    source_native
    exec ros2 launch terrain_perception demo_synthetic.launch.py scenario:="${SCENARIO}" rviz:=true
    ;;
  demo-headless)
    SCENARIO="${1:-dev}"
    source_native
    exec ros2 launch terrain_perception demo_synthetic.launch.py scenario:="${SCENARIO}" rviz:=false
    ;;
  native-lidar)
    TOPIC="${1:-/points}"
    source_native
    exec ros2 launch terrain_perception terrain_perception.launch.py \
      input_cloud_topic:="${TOPIC}" target_frame:=odom use_sim_time:=true rviz:=true
    ;;
  eval)
    mkdir -p "$EVAL_OUT"
    PYTHONPATH="${SCRIPT_DIR}" python3 "${SCRIPT_DIR}/terrain_perception/evaluate.py" \
      --output-dir "$EVAL_OUT"
    ;;
  test)
    PYTHONPATH="${SCRIPT_DIR}" python3 -m pytest "${SCRIPT_DIR}/test" -v
    ;;
  docker)
    TOPIC="${1:-/cpr_a200_0000/sensors/lidar3d_0/points}"
    require_docker_build
    exec docker run --rm -it \
      --network host \
      -v "${REPO_ROOT}:/ws" \
      -w /ws \
      --entrypoint bash \
      "$DOCKER_IMAGE" \
      -c "source /opt/ros/humble/setup.bash && \
          source /ws/install_docker/setup.bash && \
          ros2 launch terrain_perception terrain_perception.launch.py \
            input_cloud_topic:=${TOPIC} target_frame:=odom use_sim_time:=true rviz:=false"
    ;;
  docker-demo)
    SCENARIO="${1:-dev}"
    require_docker_build
    exec docker run --rm -it \
      --network host \
      -v "${REPO_ROOT}:/ws" \
      -w /ws \
      --entrypoint bash \
      "$DOCKER_IMAGE" \
      -c "source /opt/ros/humble/setup.bash && \
          source /ws/install_docker/setup.bash && \
          ros2 launch terrain_perception demo_synthetic.launch.py \
            scenario:=${SCENARIO} rviz:=false"
    ;;
  *)
    sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'
    ;;
esac
