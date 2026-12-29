#!/usr/bin/env bash
# Check dependencies, build and test the integrated navigation stack (native, ROS 2 Humble).
#   ./src/husky_navigation/setup.sh                  # check, build, test
#   ./src/husky_navigation/setup.sh --install-deps   # also apt-install what is missing (sudo)
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

# Do not add ros-humble-ros-gz or ros-humble-clearpath-gz: they conflict with ros-gzharmonic.
PKGS=(
  python3-colcon-common-extensions python3-numpy python3-scipy python3-matplotlib
  python3-pytest python3-yaml gz-harmonic ros-humble-ros-gzharmonic ros-humble-rviz2
  ros-humble-robot-state-publisher ros-humble-navigation2 ros-humble-nav2-bringup
  ros-humble-robot-localization
)

. /etc/os-release
if [[ "${VERSION_ID}" != "22.04" ]]; then
  echo "ERROR: Ubuntu 22.04 is required (found ${VERSION_ID})." >&2; exit 1
fi
[[ -f /opt/ros/humble/setup.bash ]] || { echo "ERROR: ROS 2 Humble is not installed." >&2; exit 1; }

missing=()
for p in "${PKGS[@]}"; do
  dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q 'install ok installed' || missing+=("$p")
done
if [[ ${#missing[@]} -gt 0 ]]; then
  if [[ "${1:-}" == "--install-deps" ]]; then
    sudo apt-get update && sudo apt-get install -y "${missing[@]}"
  else
    echo "Missing packages. Install them with:"
    echo "  sudo apt install ${missing[*]}"
    exit 1
  fi
fi
echo "All dependencies are installed."

set +u; source /opt/ros/humble/setup.bash; set -u
cd "$REPO_ROOT"
colcon build --symlink-install --packages-up-to husky_navigation
set +u; source install/setup.bash; set -u
python3 -m pytest -q src/husky_navigation/test
python3 -m pytest -q src/terrain_perception/test
echo "Done. Next: ./src/husky_navigation/run.sh sim"
