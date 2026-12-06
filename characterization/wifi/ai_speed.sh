#!/usr/bin/env bash
# Set the console's ai.max_speed on the robot (the operator's AI speed limit; Fernando asked for AI speed ramps, Dec 5):
#   bash characterization/wifi/ai_speed.sh 0.8
set -euo pipefail
v=${1:?m/s}
ssh -o BatchMode=yes omni-cam "set +u; source /opt/ros/jazzy/setup.bash; source ~/omni_ws/install/setup.bash; \
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; timeout 15 ros2 service call /console/command \
    omni_interfaces/srv/ConsoleCommand \"{verb: set, args: '{\\\"key\\\": \\\"ai.max_speed\\\", \\\"value\\\": $v}'}\"" \
    | grep -o "ok=[A-Za-z]*, message='[^']*'"
