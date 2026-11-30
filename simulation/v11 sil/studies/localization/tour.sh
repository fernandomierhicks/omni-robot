#!/usr/bin/env bash
# One Go To tour of the home's places (WSL) on the stack run_stack.sh started in SLOT: nav_speed.py logs it to
# ~/nsp_loc_SLOT/RUN (truth against the map pose at 20 Hz), then a copy goes to C:/Users/ferna/localization_runs/RUN.
# usage: tour.sh RUN [nav_speed args, e.g. --teleport 0=-1.77,0.75,30]   env: LEGS (the tour), SLOT
set -eo pipefail
SCR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$SCR/../../../.." && pwd)"
SLOT=${SLOT:-0}
export ROS_DOMAIN_ID=$((71 + SLOT)) OMNI_CONTROL_PORT=$((9493 + 10 * SLOT)) PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
source "$HOME/omni_ws/install/setup.bash"
# every room the robot may enter, rooms behind doors in the middle (bedroom 3: a pocket door, always open)
LEGS=${LEGS:-"living room,front door,dining table,kitchen island,fridge,bathroom 3,bedroom 3,laundry,bathroom 1,bedroom 1,bedroom 2,family room"}
RUN=$1; shift
OUT="$HOME/nsp_loc_$SLOT/$RUN"
rm -rf "$OUT"; mkdir -p "$OUT"
python3 -u "$SCR/scan_log.py" "$OUT" &
SLP=$!
python3 -u "$REPO/ros/tools/nav_speed.py" goto --out "$OUT" --places home --truth-map home --legs "$LEGS" \
    --leg-timeout 150 --dwell 2 "$@" || echo "nav_speed exited $?"
kill -INT $SLP 2>/dev/null || true
sleep 3
RUNS=/mnt/c/Users/ferna/localization_runs; mkdir -p "$RUNS"; rm -rf "$RUNS/$RUN"; cp -r "$OUT" "$RUNS/"
