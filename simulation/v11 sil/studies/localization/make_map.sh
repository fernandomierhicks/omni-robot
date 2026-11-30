#!/usr/bin/env bash
# The study's reference map (WSL): a new map by Explore (normal speed, a fresh console state) on a stack run_stack.sh
# started with MAP=home (no pose graph: the console starts mapping), then saved as NAME. usage: make_map.sh NAME
set -eo pipefail
SCR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$SCR/../../../.." && pwd)"
export ROS_DOMAIN_ID=$((71 + ${SLOT:-0})) PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
source "$HOME/omni_ws/install/setup.bash"
OUT="$HOME/nsp_loc_${SLOT:-0}/map_$1"
rm -rf "$OUT"; mkdir -p "$OUT"
python3 -u "$REPO/ros/tools/nav_speed.py" explore --out "$OUT" --truth-map home --minutes 45 --set explore.no_drops=false
sleep 5
python3 "$SCR/console_cmd.py" slam_save "{\"name\": \"$1\"}"
sleep 20
ls -la "$HOME/omni_ws/maps/$1".* || true
RUNS=/mnt/c/Users/ferna/localization_runs; mkdir -p "$RUNS"; cp -r "$OUT" "$RUNS/"
