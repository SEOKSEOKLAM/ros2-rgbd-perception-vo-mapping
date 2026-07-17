#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; set +u; source /opt/ros/jazzy/setup.bash; source "$ROOT/install/setup.bash"; set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-89}"; log="$(mktemp)"; tf_log="$(mktemp)"
setsid ros2 launch rgbd_perception_bringup synthetic_perception.launch.py scene:=multi_obstacle >"$log" 2>&1 & pid=$!
cleanup(){ kill -INT -- "-$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; rm -f "$log" "$tf_log"; }; trap cleanup EXIT INT TERM
sleep 3; "$ROOT/scripts/verify_topics.sh"
/usr/bin/python3 "$ROOT/tools/validate_runtime.py"
tf_ok=false
for attempt in 1 2 3; do
  timeout 5s ros2 run tf2_ros tf2_echo local_map camera_link >"$tf_log" 2>&1 || true
  if grep -q 'Translation' "$tf_log"; then tf_ok=true; break; fi
  sleep 1
done
"$tf_ok" || { echo "FAIL: TF local_map -> camera_link"; cat "$tf_log"; exit 1; }
echo 'PASS: TF local_map -> camera_link'
