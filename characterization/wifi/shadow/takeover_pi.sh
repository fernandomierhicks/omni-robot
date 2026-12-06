#!/usr/bin/env bash
# The Pi's half of "SLAM on the PC, the Pi as fallback" (README.md, Dec 5); offload.sh takeover on|off|status drives it.
# Runs on the Pi from ~/omni_ws/wifi/shadow:
#
#   bash takeover_pi.sh standby    # the console's slam_toolbox params -> standby (no map -> odom, map on /slam_pi/map);
#                                  # originals kept as *.orig
#   bash takeover_pi.sh restore    # the originals back
#   bash takeover_pi.sh slam_new   # the console restarts its SLAM (a new map) with whatever the files say now
#   bash takeover_pi.sh status     # the files' state, the SLAM, the arbiter's last status
#
# Only the console's temporary files change (/tmp, written by the robot step at its start): a reboot or a restart of
# the robot step puts everything back by itself. The arbiter runs as the bench job "arbiter" (pi_bg.sh).
set -uo pipefail
cd "$(dirname "$0")"
ros() { set +u; source /opt/ros/jazzy/setup.bash; source ~/omni_ws/install/setup.bash; set -u;
        export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; }
files() { ls -t /tmp/*_slam_mapping.yaml /tmp/*_slam_localization.yaml 2>/dev/null | grep -v console_slam; }

case "${1:-}" in
    standby)
        for f in $(files); do
            [ -f "$f.orig" ] || cp -p "$f" "$f.orig"
            python3 - "$f" <<'EOF'
import sys, yaml
f = sys.argv[1]
doc = yaml.safe_load(open(f + ".orig"))
p = doc["slam_toolbox"]["ros__parameters"]
p.update(transform_publish_period=0.0, map_name="/slam_pi/map")
open(f, "w").write(yaml.safe_dump(doc, sort_keys=False))
print(f"standby: {f}")
EOF
        done
        ;;
    restore)
        for f in $(files); do
            [ -f "$f.orig" ] && mv -f "$f.orig" "$f" && echo "restored: $f"
        done
        ;;
    slam_new)
        ros
        timeout 20 ros2 service call /console/command omni_interfaces/srv/ConsoleCommand \
            "{verb: slam_new, args: ''}" | tail -2
        ;;
    status)
        for f in $(files); do
            echo "$f: $(grep -E 'transform_publish_period|map_name' "$f" | tr -s ' ' | tr '\n' ' ')$([ -f "$f.orig" ] && echo ' (standby, .orig kept)')"
        done
        pgrep -fa async_slam_toolbox_node | grep -v pgrep | cut -c1-120
        pgrep -fa 'shadow/arbiter.py' | grep -v pgrep || { echo "no arbiter process"; exit 0; }
        ros   # a fresh CLI needs a few s for discovery on the busy Pi (4 s missed it, Dec 5)
        timeout 12 ros2 topic echo --once --field data /offload/arbiter std_msgs/msg/String 2>/dev/null | head -1 \
            || echo "arbiter running, no status within 12 s (log: /tmp/offload_arbiter.log)"
        ;;
    *) sed -n '2,12p' "$0"; exit 1 ;;
esac
