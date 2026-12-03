#!/bin/bash
# The robot's half of a Pi-in-the-loop "goals" run, on the Pi: start | sample SECONDS | stop
# ROS domain 43, unicast to the PC, mcu_link to 127.0.0.1:5771 (the ssh tunnel to the PC's bridge), the console on.
source /opt/ros/jazzy/setup.bash; cd ~/omni_ws && source install/setup.bash
export ROS_DOMAIN_ID=43 ROS_STATIC_PEERS=192.168.1.131 OMNI_FIRMWARE_DIR=$HOME/omni_ws/firmware
unset ROS_AUTOMATIC_DISCOVERY_RANGE
case "$1" in
start)
    setsid nohup ros2 launch omni_bringup goals.launch.py side:=robot mcu_host:=127.0.0.1 mcu_port:=5771 \
        console:=true foxglove:=false > /tmp/hil_pi.log 2>&1 &
    echo "pi launch $!" ;;
sample)
    python3 - ${2:-120} <<'PY'
import os, sys, time
sys.path.insert(0, os.path.expanduser("~/omni_ws/src/omni_console"))
from omni_console.recorder import ProcSampler
s = ProcSampler(top=14); t0 = time.time(); s.sample(t0); loads = []
while time.time() - t0 < float(sys.argv[1]):
    time.sleep(5); loads.append(float(open("/proc/loadavg").read().split()[0]))
r = s.sample(time.time())
print(f"Pi during the run: load {min(loads)}-{max(loads)} (mean {sum(loads)/len(loads):.1f}), busy {100 - r['idle']:.1f}%")
print("top:", ", ".join(f"{n} {c}" for n, _, c in r["top"][:12]))
PY
    echo "EKF misses so far: $(grep -c 'Failed to meet update rate' /tmp/hil_pi.log)"
    grep -E "spinning on|MCU link up|nav_profile|profile" /tmp/hil_pi.log | head -5 | cut -c1-160 ;;
stop)
    pkill -INT -f 'ros2 launch [o]mni_bringup goals' || true; sleep 5
    pkill -9 -f '[o]mni_cpp/|[c]omponent_container|[s]lam_toolbox|[e]kf_node|[o]mni_console/lib|[r]osbridge|[r]osapi' || true
    grep -E "Goal (succeeded|failed)|Aborting|Failed to transform|Transform data too old" /tmp/hil_pi.log | sed -E 's/\[[0-9.]+\]//' | cut -c1-150 | sort | uniq -c | sort -rn | head -8
    echo "EKF misses: $(grep -c 'Failed to meet update rate' /tmp/hil_pi.log)"
    pgrep -af "omni_bringup|omni_cpp|component_container" | grep -v pgrep | head -3 ;;
esac
