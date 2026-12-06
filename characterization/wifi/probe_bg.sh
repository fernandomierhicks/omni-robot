#!/usr/bin/env bash
# Start the age probe on the Pi as a background bench job, without offload.sh's deploy (README.md "Speed ramp", Dec 5):
#   bash characterization/wifi/probe_bg.sh LABEL SECONDS   -> ~/omni_ws/wifi/results/probe_LABEL.json on the Pi
# (offload.sh fetch brings it back). Prints RUNNING once the probe's process is up.
set -euo pipefail
label=${1:?label}; secs=${2:?seconds}
ssh -o BatchMode=yes omni-cam "cd ~/omni_ws/wifi && bash pi_bg.sh start probe_$label bash -c 'set +u; \
    source /opt/ros/jazzy/setup.bash; source ~/omni_ws/install/setup.bash; \
    export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; \
    exec nice -n 5 python3 shadow/age_probe.py --seconds $secs --out results/probe_$label.json'" >/dev/null
for _ in $(seq 20); do
    ssh -o BatchMode=yes omni-cam "pgrep -f 'probe_$label.json' >/dev/null" && { echo RUNNING; exit 0; }
    sleep 1
done
echo "probe did not start"; exit 1
