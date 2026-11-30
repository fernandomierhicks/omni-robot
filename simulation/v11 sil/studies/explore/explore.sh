#!/usr/bin/env bash
# One Fast Explore (den doors shut, no_drops) on the stack run_explore.sh started: nav_speed.py logs it to ~/nsp/RUN,
# follow_log.py the follower's state and lines, then a copy goes to $OMNI_EXPLORE_RUNS/RUN.
# usage (WSL): explore.sh RUN [no_drops true|false]
set -eo pipefail
SCR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$SCR/../../../.." && pwd)"
RUNS="${OMNI_EXPLORE_RUNS:-/mnt/c/Users/ferna/explore_runs}"
export ROS_DOMAIN_ID=$((61 + ${SLOT:-0})) PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
source "$HOME/omni_ws/install/setup.bash"
OUT="$HOME/nsp/${1:-ex1}"
rm -rf "$OUT"; mkdir -p "$OUT"
python3 -u "$SCR/follow_log.py" "$OUT" &
LOGPID=$!
python3 -u "$REPO/ros/tools/nav_speed.py" explore --out "$OUT" --truth-map home --minutes 30 \
    --set nav.fast=true --set explore.no_drops=${2:-true}
kill -INT $LOGPID 2>/dev/null || true
sleep 1
mkdir -p "$RUNS"; cp -r "$OUT" "$RUNS/"
