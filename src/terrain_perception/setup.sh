#!/usr/bin/env bash
# Setup script for Person 2 (terrain_perception).
# Supports BOTH:
#   - Native mode (no Docker, safe alongside ros-humble-ros-gzharmonic)
#   - Docker mode (Clearpath Humble simulation container for Husky A200 Gazebo)
#
# Usage:
#   ./src/terrain_perception/setup.sh [OPTIONS]
#
# Options:
#   --native         Set up & build natively on Ubuntu/ROS 2 Humble (default)
#   --docker         Set up & build inside Clearpath's humble-sim-latest container
#   --install-deps   Install missing apt packages (native mode only; skips ros-gz)
#   --pull           Pull the Clearpath Docker image even if already present
#   --skip-tests     Skip running pytest
#   --skip-eval      Skip running offline evaluation & saving plots
#   -h, --help       Show this help message

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
EVAL_OUT="${REPO_ROOT}/generated/terrain_eval"
DOCKER_IMAGE="${CLEARPATH_SIM_IMAGE:-ghcr.io/clearpathrobotics/clearpath_docker:humble-sim-latest}"

MODE="native"
INSTALL_DEPS=false
PULL_IMAGE=false
SKIP_TESTS=false
SKIP_EVAL=false

while [[ $# -gt 0 ]]; do
  case "$1" in
    --native) MODE="native" ;;
    --docker) MODE="docker" ;;
    --install-deps) INSTALL_DEPS=true ;;
    --pull) PULL_IMAGE=true ;;
    --skip-tests) SKIP_TESTS=true ;;
    --skip-eval) SKIP_EVAL=true ;;
    -h|--help)
      sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      echo "Run with --help for usage." >&2
      exit 1
      ;;
  esac
  shift
done

run_native_setup() {
  echo "=== [1/4] Checking native ROS 2 Humble environment ==="
  if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ERROR: /opt/ros/humble/setup.bash not found." >&2
    echo "Install ROS 2 Humble first, or run: $0 --docker" >&2
    exit 1
  fi

  # Safe package list — intentionally excludes ros-humble-ros-gz so it never
  # conflicts with ros-humble-ros-gzharmonic used by the AAU labs.
  local required_pkgs=(
    python3-colcon-common-extensions
    python3-numpy
    python3-scipy
    python3-matplotlib
    python3-pytest
    ros-humble-sensor-msgs
    ros-humble-nav-msgs
    ros-humble-geometry-msgs
    ros-humble-std-msgs
    ros-humble-tf2-ros
    ros-humble-rviz2
  )

  local missing=()
  for pkg in "${required_pkgs[@]}"; do
    if ! dpkg -s "$pkg" >/dev/null 2>&1; then
      missing+=("$pkg")
    fi
  done

  if [[ ${#missing[@]} -gt 0 ]]; then
    echo "Missing packages: ${missing[*]}"
    if [[ "$INSTALL_DEPS" == true ]]; then
      sudo apt-get update
      sudo apt-get install -y "${missing[@]}"
    else
      echo "Re-run with --install-deps to install them, or run:"
      echo "  sudo apt install ${missing[*]}"
      exit 1
    fi
  else
    echo "All native dependencies are installed."
  fi

  echo ""
  echo "=== [2/4] Building terrain_perception with colcon ==="
  # Temporarily relax -u while sourcing ROS setup scripts.
  set +u
  source /opt/ros/humble/setup.bash
  set -u
  cd "$REPO_ROOT"
  colcon build --symlink-install --packages-select terrain_perception

  if [[ "$SKIP_TESTS" == false ]]; then
    echo ""
    echo "=== [3/4] Running unit tests (pytest) ==="
    PYTHONPATH="${SCRIPT_DIR}" python3 -m pytest "${SCRIPT_DIR}/test" -v
  else
    echo ""
    echo "=== [3/4] Skipping unit tests ==="
  fi

  if [[ "$SKIP_EVAL" == false ]]; then
    echo ""
    echo "=== [4/4] Running offline evaluation & saving plots ==="
    mkdir -p "$EVAL_OUT"
    PYTHONPATH="${SCRIPT_DIR}" python3 "${SCRIPT_DIR}/terrain_perception/evaluate.py" \
      --output-dir "$EVAL_OUT"
  else
    echo ""
    echo "=== [4/4] Skipping offline evaluation ==="
  fi

  echo ""
  echo "=== Native setup complete! ==="
  echo "Run synthetic demo (no Docker):"
  echo "  ./src/terrain_perception/run.sh demo dev"
  echo "Run with native 3D LiDAR (e.g. Gazebo Harmonic):"
  echo "  ./src/terrain_perception/run.sh native-lidar /points"
  echo "Run offline evaluation plots:"
  echo "  ./src/terrain_perception/run.sh eval"
}

run_docker_setup() {
  echo "=== [1/3] Checking Docker environment ==="
  if ! command -v docker >/dev/null 2>&1; then
    echo "ERROR: docker is not installed." >&2
    exit 1
  fi
  if ! docker info >/dev/null 2>&1; then
    echo "ERROR: Docker daemon is not running or current user lacks permission." >&2
    echo "Start Docker (or add your user to the docker group) and try again." >&2
    exit 1
  fi

  echo ""
  echo "=== [2/3] Checking Clearpath Docker image ==="
  if [[ "$PULL_IMAGE" == true ]] || ! docker image inspect "$DOCKER_IMAGE" >/dev/null 2>&1; then
    echo "Pulling ${DOCKER_IMAGE}..."
    docker pull "$DOCKER_IMAGE"
  else
    echo "Image already available: ${DOCKER_IMAGE}"
  fi

  echo ""
  echo "=== [3/3] Building & testing terrain_perception inside Docker ==="
  local test_cmd="true"
  if [[ "$SKIP_TESTS" == false ]]; then
    test_cmd="PYTHONPATH=/ws/src/terrain_perception python3 -m pytest /ws/src/terrain_perception/test -v"
  fi
  docker run --rm \
    -v "${REPO_ROOT}:/ws" \
    -w /ws \
    --entrypoint bash \
    "$DOCKER_IMAGE" \
    -c "source /opt/ros/humble/setup.bash && \
        colcon build --symlink-install --packages-select terrain_perception \
          --build-base /ws/build_docker \
          --install-base /ws/install_docker && \
        ${test_cmd}"

  echo ""
  echo "=== Docker setup complete! ==="
  echo "Note: Docker build outputs are stored in build_docker/ and install_docker/"
  echo "so they never overwrite your native build/ and install/ folders."
  echo ""
  echo "Run inside Clearpath Docker (connected to Husky A200 Gazebo sim):"
  echo "  ./src/terrain_perception/run.sh docker /cpr_a200_0000/sensors/lidar3d_0/points"
}

if [[ "$MODE" == "native" ]]; then
  run_native_setup
else
  run_docker_setup
fi
