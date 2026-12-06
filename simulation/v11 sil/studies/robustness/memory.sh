#!/usr/bin/env bash
# The height map's memory study (memory.py) on its own stack: the arm step in the home on home_loc with the D435 where
# the robot has it (OMNI_SIM_STUDY {"d435": "asbuilt"}, design.md 4.11), in SLOT (default 3: ROS domain 74, ports +30).
# Logs and data to ~/mem_runs/RUN, then a copy in C:/Users/ferna/robust_runs/RUN. Stops only its own stack.
# usage: memory.sh RUN [memory.py args, e.g. --speed slow]     env: SLOT, SKIP_BUILD=1, NAV_PROFILE (e.g. pi), PARAMS
set -eo pipefail
SCR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$SCR/../../../.." && pwd)"
export SLOT=${SLOT:-3}
RUN=$1; shift
OUT="$HOME/mem_runs/$RUN"
rm -rf "$OUT"; mkdir -p "$OUT"
[ -n "$SKIP_BUILD" ] || bash "$REPO/ros/omni.sh" build > "$OUT/build.log" 2>&1
export OMNI_SIM_STUDY='{"d435": "asbuilt"}'
EXTRA=""
[ -n "$NAV_PROFILE" ] && EXTRA="nav_profile:=$NAV_PROFILE"
# the stack (run_stack.sh's environment), in the background in its own session
(
  export SKIP_BUILD=1
  WS="$HOME/omni_ws"
  export OMNI_SIM_DIR="$WS/sim" OMNI_MAPS_DIR="$WS/maps" OMNI_FIRMWARE_DIR="$WS/firmware" OMNI_ROS_SRC="$WS/src"
  export OMNI_VERSION_FILE="$WS/version.json" PYTHONDONTWRITEBYTECODE=1 RCUTILS_COLORIZED_OUTPUT=0 LP_NUM_THREADS=4
  export OMNI_WIN_PY=/nonexistent OMNI_WIN_VIEWER= OMNI_WIN_FACE= OMNI_WIN_SIM=
  export ROS_DOMAIN_ID=$((71 + SLOT)) OMNI_ROSBRIDGE_PORT=$((9491 + 10 * SLOT)) OMNI_VIDEO_PORT=$((8491 + 10 * SLOT))
  export OMNI_CONTROL_PORT=$((9493 + 10 * SLOT))
  export OMNI_STATE_DIR="$HOME/.omni_claude_mem_$SLOT"
  rm -rf "$OMNI_STATE_DIR"; mkdir -p "$OMNI_STATE_DIR"
  source /opt/ros/jazzy/setup.bash
  source "$HOME/.venvs/omni-ros/bin/activate"
  source "$WS/install/setup.bash"
  exec setsid ros2 launch omni_bringup arm.launch.py world:=home viewer:=false map:=home_loc localizer:=slam \
      doors:=den_1=0,den_2=0,den_3=0,den_4=0 clutter:=off loc_monitor:=true rviz:=false foxglove:=false joy:=false \
      web:=false face:=false mcu_port:=$((5871 + 10 * SLOT)) servo_port:=$((5873 + 10 * SLOT)) $EXTRA
) > "$OUT/stack.log" 2>&1 &
STACK=$!
echo "$STACK" > "$OUT/stack.pid"
echo "stack pid $STACK (slot $SLOT, domain $((71 + SLOT)))"
cleanup() {
  # the launch's whole session (setsid): INT, then KILL what is left (memory: INT may be ignored)
  local sid; sid=$(ps -o sid= -p "$STACK" 2>/dev/null | tr -d ' ')
  if [ -n "$sid" ]; then
    pkill -INT -s "$sid" 2>/dev/null || true; sleep 8; pkill -KILL -s "$sid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
export ROS_DOMAIN_ID=$((71 + SLOT)) OMNI_CONTROL_PORT=$((9493 + 10 * SLOT)) PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
source "$HOME/omni_ws/install/setup.bash"
if [ -n "$PARAMS" ]; then echo "params: $PARAMS"; fi
python3 -u "$SCR/memory.py" "$OUT" "$@" 2>&1 | tee "$OUT/run.log" || echo "memory.py exited $?"
RUNS=/mnt/c/Users/ferna/robust_runs; mkdir -p "$RUNS"; rm -rf "$RUNS/$RUN"; cp -r "$OUT" "$RUNS/"
echo "copied to $RUNS/$RUN"
