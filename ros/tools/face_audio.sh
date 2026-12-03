#!/usr/bin/env bash
# The robot's voice on the Pi's audio jack: a headless face display as a boot service (omni-face-audio; unit in
# omni_face/systemd). From Git Bash, in the repo, the workspace already deployed on the Pi (pi.sh deploy):
#
#   bash ros/tools/face_audio.sh install | status | log | restart | stop | remove | test ["a phrase"]
#
# OMNI_PI (default omni-cam): the robot computer. OMNI_VOICE_SERVER_URL (optional): the main PC's voice service, e.g.
# http://192.168.1.131:9884 (start it with OMNI_VOICE_BIND=0.0.0.0 and let TCP 9884 in; without it espeak-ng speaks).
set -euo pipefail
HOST=${OMNI_PI:-omni-cam}
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
UNIT=omni-face-audio
SSH=(ssh -o BatchMode=yes)
case "${1:-}" in
    install)
        scp -q -o BatchMode=yes "$REPO/ros/src/omni_face/systemd/$UNIT.service" "$HOST:/tmp/$UNIT.service"
        "${SSH[@]}" "$HOST" "VOICE_URL='${OMNI_VOICE_SERVER_URL:-}' bash -s" <<'EOS'
set -e
command -v espeak-ng >/dev/null || sudo apt-get install -y espeak-ng
sed -e "s/^User=omni$/User=$(id -un)/" -e "s#/home/omni#$HOME#g" /tmp/omni-face-audio.service > /tmp/omni-face-audio.unit
[ -z "$VOICE_URL" ] || sed -i "s#^Environment=PYTHONUNBUFFERED=1\$#&\nEnvironment=OMNI_VOICE_SERVER=$VOICE_URL#" /tmp/omni-face-audio.unit
sudo install -m 644 /tmp/omni-face-audio.unit /etc/systemd/system/omni-face-audio.service
rm -f /tmp/omni-face-audio.service /tmp/omni-face-audio.unit
pkill -f "omni_face.display" || true
sudo systemctl daemon-reload
sudo systemctl enable --quiet omni-face-audio
sudo systemctl restart omni-face-audio
sleep 3
systemctl is-active --quiet omni-face-audio && echo "== started" || { journalctl -u omni-face-audio -n 20 --no-pager; exit 1; }
EOS
        ;;
    status) "${SSH[@]}" "$HOST" "systemctl is-active $UNIT; journalctl -u $UNIT -n 8 --no-pager" ;;
    log) "${SSH[@]}" "$HOST" "journalctl -u $UNIT -n 60 --no-pager" ;;
    restart) "${SSH[@]}" "$HOST" "sudo systemctl restart $UNIT && echo restarted" ;;
    stop) "${SSH[@]}" "$HOST" "sudo systemctl stop $UNIT && echo stopped (until the next boot)" ;;
    remove) "${SSH[@]}" "$HOST" "sudo systemctl disable --now $UNIT; sudo rm -f /etc/systemd/system/$UNIT.service; sudo systemctl daemon-reload; echo removed" ;;
    test)
        PHRASE=${2:-"Audio test. Can you hear me?"}
        "${SSH[@]}" "$HOST" "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; source /opt/ros/jazzy/setup.bash; source ~/omni_ws/install/setup.bash; ros2 topic pub --once /face/say std_msgs/msg/String \"{data: '$PHRASE'}\" >/dev/null && echo said" ;;
    *) sed -n 2,9p "$0"; exit 2 ;;
esac
