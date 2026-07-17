#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; set +u; source /opt/ros/jazzy/setup.bash; set -u; set +u; source "$ROOT/install/setup.bash"; set -u
STAMP="$(date +%Y%m%d_%H%M%S)_v2"; OUT="${OUTPUT_DIR:-$ROOT/results/$STAMP}"; mkdir -p "$OUT/test_logs"; PIDS=(); PID_FILE="$ROOT/results/.runtime_pids"
WARMUP_FRAMES="${WARMUP_FRAMES:-10}"; MEASURED_FRAMES="${MEASURED_FRAMES:-100}"
cleanup(){ for p in "${PIDS[@]:-}"; do kill -INT -- "-$p" 2>/dev/null || true; wait "$p" 2>/dev/null || true; done; rm -f "$PID_FILE"; }; trap cleanup EXIT INT TERM
{ uname -a; lscpu | sed -n '1,20p'; echo "ROS_DISTRO=$ROS_DISTRO"; } >"$OUT/environment.txt"
index=0
for scene in single_obstacle multi_obstacle noisy_depth partial_occlusion; do
  export ROS_DOMAIN_ID=$((70 + index))  # isolate DDS queues and discovery per scene
  index=$((index + 1))
  setsid ros2 launch rgbd_perception_bringup synthetic_perception.launch.py scene:="$scene" >"$OUT/test_logs/$scene.log" 2>&1 & PIDS=("$!"); printf '%s\n' "${PIDS[@]}" >"$PID_FILE"; sleep 3
  /usr/bin/python3 "$ROOT/tools/benchmark_collector.py" --scene "$scene" --warmup "$WARMUP_FRAMES" --frames "$MEASURED_FRAMES" --timeout 150 --match-distance 0.35 --output "$OUT/benchmark.csv"
  cleanup; PIDS=(); sleep 1
done
/usr/bin/python3 "$ROOT/tools/generate_benchmark_report.py" "$OUT/benchmark.csv"
ln -sfn "$OUT" "$ROOT/results/v2_latest"; echo "$OUT"
