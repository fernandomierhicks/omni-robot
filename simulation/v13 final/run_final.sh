#!/usr/bin/env bash
# One v13 "final" run (WSL): the arm step in the home on home_loc as cad/v17 draws the robot (final_env.json through
# OMNI_SIM_STUDY: README), the dynamic house (dynamic.py) beside it, and a mode on top:
#   goto     nav_speed.py's Go To tour of the home's places with its route events
#   explore  nav_speed.py's Explore from a new map with its events
#   stack    the stack and the dynamic house only, until STACK_MIN minutes pass (for ai_smoke / goalie_smoke / missions
#            from Windows against its ports: rosbridge 9491+10*SLOT, video 8491+10*SLOT, control 9493+10*SLOT)
# Logs and data to ~/v13_runs/RUN, then a copy in C:/Users/ferna/v13_runs/RUN. Stops only its own stack (its session).
# usage: run_final.sh RUN goto|explore|stack [nav_speed args]
# env: SLOT (default 4: domain 75), SKIP_BUILD=1, PEOPLE (2), DYN ("" or extra dynamic.py args, "off" for none),
#      STACK_ARGS (extra launch args, e.g. objects:=colours), LEGS, MINUTES (Explore, 45), STACK_MIN (stack, 40)
set -eo pipefail
SCR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$SCR/../.." && pwd)"
export SLOT=${SLOT:-4}
RUN=$1; MODE=$2; shift 2
OUT="$HOME/v13_runs/$RUN"
# a slot still held by an earlier run's orphans (Dec 5: a stop that INT'd only `ros2 launch` left its nodes on the
# slot's ports; the next run's bridge died and the smokes talked to the old console): stop by the run's session
if ss -ltun | grep -qE ":($((9491 + 10 * SLOT))|$((9493 + 10 * SLOT))|$((5871 + 10 * SLOT))) "; then
  echo "slot $SLOT's ports are in use: stop that run first (pkill -s <its session>)"; exit 1
fi
rm -rf "$OUT"; mkdir -p "$OUT"
[ -n "$SKIP_BUILD" ] || bash "$REPO/ros/omni.sh" build > "$OUT/build.log" 2>&1
export OMNI_SIM_STUDY="$(cat "$SCR/final_env.json")"
echo "robot: $OMNI_SIM_STUDY" | tee "$OUT/robot.txt"
(
  WS="$HOME/omni_ws"
  export OMNI_SIM_DIR="$WS/sim" OMNI_MAPS_DIR="$WS/maps" OMNI_FIRMWARE_DIR="$WS/firmware" OMNI_ROS_SRC="$WS/src"
  export OMNI_VERSION_FILE="$WS/version.json" PYTHONDONTWRITEBYTECODE=1 RCUTILS_COLORIZED_OUTPUT=0 LP_NUM_THREADS=4
  export OMNI_WIN_PY=/nonexistent OMNI_WIN_VIEWER= OMNI_WIN_FACE= OMNI_WIN_SIM=
  export ROS_DOMAIN_ID=$((71 + SLOT)) OMNI_ROSBRIDGE_PORT=$((9491 + 10 * SLOT)) OMNI_VIDEO_PORT=$((8491 + 10 * SLOT))
  export OMNI_CONTROL_PORT=$((9493 + 10 * SLOT))
  export OMNI_STATE_DIR="$HOME/.omni_claude_v13_$SLOT"
  rm -rf "$OMNI_STATE_DIR"; mkdir -p "$OMNI_STATE_DIR"
  source /opt/ros/jazzy/setup.bash
  source "$HOME/.venvs/omni-ros/bin/activate"
  source "$WS/install/setup.bash"
  exec setsid ros2 launch omni_bringup arm.launch.py world:=home viewer:=false map:=home_loc localizer:=slam \
      doors:=den_1=0,den_2=0,den_3=0,den_4=0 clutter:=off loc_monitor:=true rviz:=false foxglove:=false joy:=false \
      face:=false mcu_port:=$((5871 + 10 * SLOT)) servo_port:=$((5873 + 10 * SLOT)) $STACK_ARGS
) > "$OUT/stack.log" 2>&1 &
STACK=$!
echo "$STACK" > "$OUT/stack.pid"
echo "stack pid $STACK (slot $SLOT, domain $((71 + SLOT)))"
DYNP=""
cleanup() {
  [ -n "$DYNP" ] && kill -TERM "$DYNP" 2>/dev/null && sleep 3
  local sid; sid=$(ps -o sid= -p "$STACK" 2>/dev/null | tr -d ' ')
  if [ -n "$sid" ]; then
    pkill -INT -s "$sid" 2>/dev/null || true; sleep 8; pkill -KILL -s "$sid" 2>/dev/null || true
  fi
  # its own drivers and loggers (nav_speed, tidy_home, grid_log, scene_log), after the stack (whose session needs the
  # stack's pid): Dec 5, a stopped run's nav_speed lived on and drove the next run's tour beside its own
  pkill -TERM -P $$ 2>/dev/null || true
  RUNS=/mnt/c/Users/ferna/v13_runs; mkdir -p "$RUNS"; rm -rf "$RUNS/$RUN"; cp -r "$OUT" "$RUNS/" 2>/dev/null || true
  echo "copied to $RUNS/$RUN"
}
trap cleanup EXIT
export ROS_DOMAIN_ID=$((71 + SLOT)) OMNI_CONTROL_PORT=$((9493 + 10 * SLOT)) PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
source "$HOME/omni_ws/install/setup.bash"
if [ "$DYN" != "off" ]; then
  python3 -u "$SCR/dynamic.py" "$OUT" --port "$OMNI_CONTROL_PORT" --people "${PEOPLE:-2}" $DYN > "$OUT/dynamic.log" 2>&1 &
  DYNP=$!
fi
RB="$REPO/simulation/v11 sil/studies/robustness"
python3 -u "$RB/grid_log.py" "$OUT" > "$OUT/grid_log.txt" 2>&1 &
python3 -u "$RB/scene_log.py" "$OUT" > /dev/null 2>&1 &
LEGS=${LEGS:-"living room,front door,kitchen island,fridge,bathroom 3,bedroom 3,laundry,bedroom 1,bedroom 2,family room"}
case "$MODE" in
  goto)
    python3 -u "$REPO/ros/tools/nav_speed.py" goto --out "$OUT" --places home --truth-map home --legs "$LEGS" \
        --leg-timeout 240 --dwell 2 "$@" 2>&1 | tee "$OUT/run.log" || echo "nav_speed exited $?" ;;
  explore)
    python3 -u "$REPO/ros/tools/nav_speed.py" explore --out "$OUT" --truth-map home --minutes "${MINUTES:-45}" "$@" \
        2>&1 | tee "$OUT/run.log" || echo "nav_speed exited $?" ;;
  tidy)      # start the stack with STACK_ARGS="clutter:=toys"
    python3 -u "$SCR/tidy_home.py" "$OUT" "$@" 2>&1 | tee "$OUT/run.log" || echo "tidy_home exited $?" ;;
  stack)
    echo "stack up for ${STACK_MIN:-40} min (wall)"; sleep $((60 * ${STACK_MIN:-40})) ;;
esac
pkill -INT -f "grid_log.py $OUT" 2>/dev/null || true
pkill -INT -f "scene_log.py $OUT" 2>/dev/null || true
