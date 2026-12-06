#!/usr/bin/env bash
# The main PC's host_agent (Dec 5; omni_console host_agent.py, role pc): its load and modules on /omni/hosts for the
# console's status bar, and SLAM on the PC when the console asks for it (SLAM › Run on: Main PC). Run in WSL on the
# main PC, after `omni.sh build` (it uses ~/omni_ws), in the robot's ROS domain:
#
#   ROS_DOMAIN_ID=<the robot's> OMNI_ROBOT_SSH=omni-cam bash ros/tools/pc_agent.sh
#
# OMNI_ROBOT_SSH: the robot computer's ssh host, to copy a saved map the PC doesn't have (key login, no prompt); empty
# in the sim (the maps are local). Stop it with Ctrl+C: the robot then falls back to its own SLAM within 1.5 s.
set -eo pipefail
WS="${OMNI_WS:-$HOME/omni_ws}"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
args=(-p role:=pc -p "maps_dir:=${OMNI_MAPS_DIR:-$WS/maps}")
[ -n "${OMNI_ROBOT_SSH:-}" ] && args+=(-p "robot_ssh:=$OMNI_ROBOT_SSH")      # ROS refuses an empty value
exec ros2 run omni_console host_agent --ros-args "${args[@]}"
