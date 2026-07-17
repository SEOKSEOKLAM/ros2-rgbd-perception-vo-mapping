#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
set -u

OUT="${1:-$ROOT/results/demo_bag}"
DURATION="${BAG_DURATION_SECONDS:-15}"
CACHE_BYTES="${BAG_CACHE_BYTES:-536870912}"
QOS_OVERRIDES="${BAG_QOS_OVERRIDES:-$ROOT/src/rgbd_perception_bringup/config/rosbag_qos_overrides.yaml}"

set +e
timeout --signal=INT "${DURATION}s" ros2 bag record \
  --storage mcap \
  --storage-preset-profile fastwrite \
  --max-cache-size "$CACHE_BYTES" \
  --qos-profile-overrides-path "$QOS_OVERRIDES" \
  --output "$OUT" \
  --topics \
  /camera/color/image_raw \
  /camera/depth/image_raw \
  /camera/camera_info \
  /points_raw \
  /points_filtered \
  /obstacles \
  /local_costmap
status=$?
set -e

if [[ "$status" -ne 0 && "$status" -ne 124 ]]; then
  exit "$status"
fi
