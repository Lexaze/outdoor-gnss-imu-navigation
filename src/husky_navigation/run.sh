#!/usr/bin/env bash
# Runner for the integrated navigation system.
#   ./src/husky_navigation/run.sh sim [launch args]      # Gazebo + localization + terrain + Nav2 + RViz
#   ./src/husky_navigation/run.sh headless [launch args] # the same without windows
#   ./src/husky_navigation/run.sh blind                  # comparison: ignore the terrain map
#   ./src/husky_navigation/run.sh mission <name> [label] # course | ramp_crossing | gps_demo | file.yaml
#   ./src/husky_navigation/run.sh test                   # unit tests
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CMD="${1:-help}"; shift || true
if [[ "$CMD" != help ]]; then
  [[ -f "$REPO_ROOT/install/setup.bash" ]] || { echo "Run ./src/husky_navigation/setup.sh first." >&2; exit 1; }
  set +u; source /opt/ros/humble/setup.bash; source "$REPO_ROOT/install/setup.bash"; set -u
fi
LAUNCH=(ros2 launch husky_navigation full_system.launch.py)
case "$CMD" in
  sim) exec "${LAUNCH[@]}" "$@" ;;
  headless) exec "${LAUNCH[@]}" gui:=false rviz:=false "$@" ;;
  blind) exec "${LAUNCH[@]}" terrain_aware:=false "$@" ;;
  mission)
    args=(-p "mission:=${1:-course}" -p "output_dir:=$REPO_ROOT/generated/navigation")
    [[ -n "${2:-}" ]] && args+=(-p "label:=$2")
    exec ros2 run husky_navigation waypoint_mission --ros-args "${args[@]}" ;;
  test) exec python3 -m pytest -q "$REPO_ROOT/src/husky_navigation/test" ;;
  *) sed -n '2,7p' "$0" | sed 's/^# \{0,1\}//' ;;
esac
