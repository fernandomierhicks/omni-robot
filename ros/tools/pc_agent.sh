#!/usr/bin/env bash
# The main PC's host_agent (Dec 5; omni_console host_agent.py, role pc): its load and modules on /omni/hosts for the
# console's status bar, and SLAM on the PC when the console asks for it (SLAM › Run on: Main PC). Run in WSL on the
# main PC, after `omni.sh build` (it uses ~/omni_ws), in the robot's ROS domain:
#
#   ROS_DOMAIN_ID=<the robot's> ROS_STATIC_PEERS=omni-cam.local OMNI_ROBOT_SSH=omni-cam bash ros/tools/pc_agent.sh
#
# OMNI_ROBOT_SSH: the robot computer's ssh host, to copy a saved map the PC doesn't have (key login, no prompt); empty
# in the sim (the maps are local). Stop it with Ctrl+C: the robot then falls back to its own SLAM within 1.5 s.
#
# ROS_STATIC_PEERS (the robot computer) becomes a Fast DDS profile listing its discovery port for every participant id
# (Dec 15): a bare static peer reaches only participant ids 0-3 (the UDP transport's maxInitialPeersRange 4), i.e. the
# robot step's first four processes, so the console's mission_node never heard the PC and "Run on: Main PC" said
# "The main PC isn't heard from". Offloading also needs both computers on 5 GHz Wi-Fi (rpi.md): host_agent warns.
set -eo pipefail
WS="${OMNI_WS:-$HOME/omni_ws}"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
if [ -n "${ROS_STATIC_PEERS:-}" ] && [ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]; then
    peer=${ROS_STATIC_PEERS%%;*}
    addr=$(getent ahostsv4 "$peer" | awk '{print $1; exit}')
    [ -n "$addr" ] || { echo "pc_agent: can't resolve the robot computer '$peer'" >&2; exit 1; }
    prof="${XDG_RUNTIME_DIR:-/tmp}/omni_pc_peers_${ROS_DOMAIN_ID:-0}.xml"
    python3 "$(dirname "$0")/dds_peers.py" "$addr" --domain "${ROS_DOMAIN_ID:-0}" > "$prof"
    export FASTRTPS_DEFAULT_PROFILES_FILE="$prof" ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
    unset ROS_STATIC_PEERS
    echo "pc_agent: the robot computer $peer ($addr), every participant id (profile $prof)"
fi
args=(-p role:=pc -p "maps_dir:=${OMNI_MAPS_DIR:-$WS/maps}")
[ -n "${OMNI_ROBOT_SSH:-}" ] && args+=(-p "robot_ssh:=$OMNI_ROBOT_SSH")      # ROS refuses an empty value
exec ros2 run omni_console host_agent --ros-args "${args[@]}"
