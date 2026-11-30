#!/usr/bin/env bash
# omni_slam's loc_monitor from the repo's source beside each stack of SLOT (a baseline batch built before the node
# existed), observe-only: auto_relocalize false, so the runs stay the baseline while health and doors are logged.
# Restarts with every new stack; exits when the slot's batch log says "batch done". usage (WSL): SLOT=0 monitor_side.sh
SLOT=${SLOT:-0}
REPO="$(cd "$(dirname "$0")/../../../.." && pwd)"
PORT=$((5871 + 10 * SLOT))
export ROS_DOMAIN_ID=$((71 + SLOT)) PYTHONDONTWRITEBYTECODE=1 OMNI_MAPS_DIR="$HOME/omni_ws/maps"
source /opt/ros/jazzy/setup.bash
source "$HOME/omni_ws/install/setup.bash"
export PYTHONPATH="$REPO/ros/src/omni_slam:$PYTHONPATH"
LOG=/mnt/c/Users/ferna/localization_runs/batch_base_s$SLOT.log
while ! grep -q "batch done" "$LOG" 2>/dev/null; do
  P=$(pgrep -f "arm.launch.py world:=home .*mcu_port:=$PORT" | head -1)
  if [ -z "$P" ]; then sleep 5; continue; fi
  sleep 30                                               # the stack's map and TF up
  echo "monitor for stack $P $(date +%H:%M:%S)"
  python3 -m omni_slam.loc_monitor_node --ros-args -p use_sim_time:=true -p auto_relocalize:=false \
      -p scan_topic:=/scan_filtered &
  M=$!
  while kill -0 $P 2>/dev/null; do sleep 3; done
  kill -INT $M 2>/dev/null; sleep 2; kill -KILL $M 2>/dev/null
  echo "monitor stopped $(date +%H:%M:%S)"
done
