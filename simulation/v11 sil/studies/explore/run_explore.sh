#!/usr/bin/env bash
# The arm step in the home world, localizing on home_hm41, on its own domain/ports; the bridge's qpos stream
# (TCP 9871) waits for the Windows recorder instead of starting mujoco_view.py. SLOT=1 runs a second stack beside it:
# domain 62, ports +10, no viewer (its port is fixed), its own state dir; SKIP_BUILD=1 skips omni.sh build.
SLOT=${SLOT:-0}
set -eo pipefail
REPO="$(cd "$(dirname "$0")/../../../.." && pwd)"
[ -n "$SKIP_BUILD" ] || bash "$REPO/ros/omni.sh" build
WS="$HOME/omni_ws"
export OMNI_SIM_DIR="$WS/sim" OMNI_MAPS_DIR="$WS/maps" OMNI_FIRMWARE_DIR="$WS/firmware" OMNI_ROS_SRC="$WS/src"
export OMNI_VERSION_FILE="$WS/version.json" PYTHONDONTWRITEBYTECODE=1 RCUTILS_COLORIZED_OUTPUT=0 LP_NUM_THREADS=4
export OMNI_WIN_PY=/nonexistent OMNI_WIN_VIEWER= OMNI_WIN_FACE= OMNI_WIN_SIM=
export ROS_DOMAIN_ID=$((61 + SLOT)) OMNI_ROSBRIDGE_PORT=$((9391 + 10 * SLOT)) OMNI_VIDEO_PORT=$((8391 + 10 * SLOT))
export OMNI_CONTROL_PORT=$((9393 + 10 * SLOT))
export OMNI_STATE_DIR="$HOME/.omni_claude_video$([ $SLOT = 0 ] || echo _$SLOT)"
VIEWER=$([ $SLOT = 0 ] && echo true || echo false)
rm -rf "$OMNI_STATE_DIR"; mkdir -p "$OMNI_STATE_DIR"
source /opt/ros/jazzy/setup.bash
source "$HOME/.venvs/omni-ros/bin/activate"
source "$WS/install/setup.bash"
exec setsid -w ros2 launch omni_bringup arm.launch.py world:=home viewer:=$VIEWER doors:=den_1=0,den_2=0,den_3=0,den_4=0 rviz:=false \
    foxglove:=false joy:=false web:=false face:=false mcu_port:=$((5771 + 10 * SLOT)) servo_port:=$((5773 + 10 * SLOT))
