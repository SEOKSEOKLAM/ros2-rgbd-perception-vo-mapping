#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; set +u; source /opt/ros/jazzy/setup.bash; set -u; set +u; source "$ROOT/install/setup.bash"; set -u
cd "$ROOT"; colcon test --event-handlers console_direct+; colcon test-result --verbose
