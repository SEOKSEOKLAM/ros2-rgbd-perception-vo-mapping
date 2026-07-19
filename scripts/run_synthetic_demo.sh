#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; set +u; source /opt/ros/jazzy/setup.bash; set -u; set +u; source "$ROOT/install/setup.bash"; set -u
if [[ "${RVIZ:-false}" == "true" ]]; then
  exec ros2 launch rgbd_perception_bringup synthetic_perception_rviz.launch.py scene:="${1:-multi_obstacle}"
fi
exec ros2 launch rgbd_perception_bringup synthetic_perception.launch.py scene:="${1:-multi_obstacle}" rviz:=false
