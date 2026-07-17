#!/usr/bin/env bash
set -euo pipefail
required=(/camera/color/image_raw /camera/depth/image_raw /camera/camera_info /ground_truth/obstacles /points_raw /points_filtered /obstacles /obstacle_markers /local_costmap)
for t in "${required[@]}"; do
  passed=false
  for attempt in 1 2 3; do
    if timeout 8s ros2 topic echo --qos-reliability best_effort --once "$t" >/dev/null 2>&1; then passed=true; break; fi
    sleep 1
  done
  "$passed" || { echo "FAIL: $t"; exit 1; }
  echo "PASS: $t"
done
