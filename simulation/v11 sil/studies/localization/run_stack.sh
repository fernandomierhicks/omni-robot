#!/usr/bin/env bash
# The arm step in the home world for the localization study, on its own domain/ports (as studies/explore's kit).
# env: SLOT (0 | 1: domain 71 + SLOT, ports +10), MAP (home_loc: slam_toolbox's localization on maps/MAP.posegraph;
# with LOCALIZER=amcl: AMCL on maps/MAP.yaml, e.g. home), LOCALIZER (slam | amcl), DOORS (doors over the defaults, after
# the den's four, always shut: "bedroom_1=0,laundry=0.4"), CLUTTER (off | toys | all), FURNITURE (0 as drawn | N a seeded rearrangement),
# LOC_MONITOR (true | false: omni_slam's loc_monitor; the baseline ran without), SKIP_BUILD=1 (after one ros/omni.sh
# build). Logs to stdout. No viewer.
SLOT=${SLOT:-0}
set -eo pipefail
REPO="$(cd "$(dirname "$0")/../../../.." && pwd)"
[ -n "$SKIP_BUILD" ] || bash "$REPO/ros/omni.sh" build
WS="$HOME/omni_ws"
export OMNI_SIM_DIR="$WS/sim" OMNI_MAPS_DIR="$WS/maps" OMNI_FIRMWARE_DIR="$WS/firmware" OMNI_ROS_SRC="$WS/src"
export OMNI_VERSION_FILE="$WS/version.json" PYTHONDONTWRITEBYTECODE=1 RCUTILS_COLORIZED_OUTPUT=0 LP_NUM_THREADS=4
export OMNI_WIN_PY=/nonexistent OMNI_WIN_VIEWER= OMNI_WIN_FACE= OMNI_WIN_SIM=
export ROS_DOMAIN_ID=$((71 + SLOT)) OMNI_ROSBRIDGE_PORT=$((9491 + 10 * SLOT)) OMNI_VIDEO_PORT=$((8491 + 10 * SLOT))
export OMNI_CONTROL_PORT=$((9493 + 10 * SLOT))
export OMNI_STATE_DIR="$HOME/.omni_claude_loc_$SLOT"
rm -rf "$OMNI_STATE_DIR"; mkdir -p "$OMNI_STATE_DIR"
source /opt/ros/jazzy/setup.bash
source "$HOME/.venvs/omni-ros/bin/activate"
source "$WS/install/setup.bash"
echo "stack: slot $SLOT map ${MAP:-home_loc} localizer ${LOCALIZER:-slam} doors '${DOORS}' clutter ${CLUTTER:-off} furniture ${FURNITURE:-0}"
exec setsid -w ros2 launch omni_bringup arm.launch.py world:=home viewer:=false map:=${MAP:-home_loc} \
    localizer:=${LOCALIZER:-slam} doors:=den_1=0,den_2=0,den_3=0,den_4=0,${DOORS} clutter:=${CLUTTER:-off} \
    furniture:=${FURNITURE:-0} loc_monitor:=${LOC_MONITOR:-true} rviz:=false foxglove:=false joy:=false web:=false face:=false \
    mcu_port:=$((5871 + 10 * SLOT)) servo_port:=$((5873 + 10 * SLOT))
