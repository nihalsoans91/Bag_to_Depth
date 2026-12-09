#!/bin/bash
# Extract timestamp-synchronized RGB + depth from every bag under the current
# directory (or the directories given as arguments). Reads bags directly:
# no roscore and no `rosbag play` needed. Output: <bag>_rgbd/ next to each bag.
# Extra options are passed to bag2rgbd.py, e.g. --max-dt 0.01 --rgb-topic /x
set -euo pipefail
SCRIPTS_DIR="$(cd "$(dirname "$0")" && pwd)"

dirs=()
opts=()
for a in "$@"; do
    if [[ "$a" == -* || ${#opts[@]} -gt 0 ]]; then opts+=("$a"); else dirs+=("$a"); fi
done
[ ${#dirs[@]} -eq 0 ] && dirs=(.)

exec python3 "$SCRIPTS_DIR/bag2rgbd.py" "${dirs[@]}" "${opts[@]+"${opts[@]}"}"
