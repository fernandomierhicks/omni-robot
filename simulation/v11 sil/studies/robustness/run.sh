#!/usr/bin/env bash
# One robustness run (WSL) on the stack ../localization/run_stack.sh started in SLOT: nav_speed.py drives a Go To
# tour of the home's places or an Explore with people walking round and things put in the robot's way, logs to
# ~/nsp_rb_SLOT/RUN, then a copy goes to C:/Users/ferna/robust_runs/RUN.
# usage: run.sh RUN goto|explore [nav_speed args, e.g. --people 2 --events headon,drop]   env: LEGS, SLOT
set -eo pipefail
SCR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$SCR/../../../.." && pwd)"
SLOT=${SLOT:-2}
export ROS_DOMAIN_ID=$((71 + SLOT)) OMNI_CONTROL_PORT=$((9493 + 10 * SLOT)) PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
source "$HOME/omni_ws/install/setup.bash"
LEGS=${LEGS:-"living room,front door,kitchen island,fridge,bathroom 3,bedroom 3,laundry,bedroom 1,bedroom 2,family room"}
RUN=$1; MODE=$2; shift 2
OUT="$HOME/nsp_rb_$SLOT/$RUN"
rm -rf "$OUT"; mkdir -p "$OUT"
python3 -u "$SCR/grid_log.py" "$OUT" > "$OUT/grid_log.txt" 2>&1 &
GLP=$!
python3 -u "$SCR/scene_log.py" "$OUT" > /dev/null 2>&1 &
SLP=$!
trap 'kill -INT $GLP $SLP 2>/dev/null' EXIT
if [ "$MODE" = goto ]; then
  python3 -u "$REPO/ros/tools/nav_speed.py" goto --out "$OUT" --places home --truth-map home --legs "$LEGS" \
      --leg-timeout 240 --dwell 2 "$@" || echo "nav_speed exited $?"
else
  python3 -u "$REPO/ros/tools/nav_speed.py" explore --out "$OUT" --truth-map home --minutes 60 "$@" \
      || echo "nav_speed exited $?"
fi
kill -INT $GLP $SLP 2>/dev/null; sleep 2
RUNS=/mnt/c/Users/ferna/robust_runs; mkdir -p "$RUNS"; rm -rf "$RUNS/$RUN"; cp -r "$OUT" "$RUNS/"
