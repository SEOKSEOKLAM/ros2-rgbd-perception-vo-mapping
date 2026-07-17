#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PID_FILE="$ROOT/results/.runtime_pids"
if [[ ! -f "$PID_FILE" ]]; then
  echo "No project-owned runtime PID registry is present."
  exit 0
fi
while IFS= read -r pid; do
  [[ "$pid" =~ ^[0-9]+$ ]] || continue
  [[ -r "/proc/$pid/cmdline" ]] || continue
  command_line="$(tr '\0' ' ' <"/proc/$pid/cmdline")"
  if [[ "$command_line" != *"ros2"* || "$command_line" != *"rgbd_perception_bringup"* ]]; then
    echo "Skip stale or unrelated PID $pid"
    continue
  fi
  echo "Stopping recorded project process group $pid"
  kill -INT -- "-$pid" 2>/dev/null || true
done <"$PID_FILE"
rm -f "$PID_FILE"
