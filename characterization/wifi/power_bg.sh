#!/usr/bin/env bash
# Start power_log.py on the Pi as a background bench job (README.md "Speed ramp", Dec 5):
#   bash power_bg.sh LABEL SECONDS   -> ~/omni_ws/wifi/results/power_LABEL.json on the Pi (offload.sh fetch)
set -euo pipefail
label=${1:?label}; secs=${2:?seconds}
ssh -o BatchMode=yes omni-cam "cd ~/omni_ws/wifi && bash pi_bg.sh start power_$label bash -c 'set +u; \
    source /opt/ros/jazzy/setup.bash; source ~/omni_ws/install/setup.bash; \
    export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; \
    exec nice -n 5 python3 shadow/power_log.py --seconds $secs --out results/power_$label.json'" >/dev/null
for _ in $(seq 20); do
    ssh -o BatchMode=yes omni-cam "pgrep -f 'power_$label.json' >/dev/null" && { echo RUNNING; exit 0; }
    sleep 1
done
echo "power log did not start"; exit 1
