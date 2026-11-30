# Stop only this kit's stack of SLOT (mcu_port 5871 + 10 * SLOT) and its tour: INT, then TERM/KILL its own setsid
# session if it lingers (ros2 launch can ignore SIGINT). Never omni.sh stop or a broad pkill.
PORT=$((5871 + 10 * ${SLOT:-0}))
for p in $(pgrep -f "nav_speed.py goto .*nsp_loc_${SLOT:-0}/"); do [ "$p" != "$$" ] && kill $p 2>/dev/null; done
P=$(pgrep -f "arm.launch.py world:=home .*mcu_port:=$PORT" | head -1)
[ -z "$P" ] && { echo "no stack in slot ${SLOT:-0}"; exit 0; }
SID=$(ps -o sid= -p $P | tr -d ' ')
kill -INT $P; echo "sent INT to $P (session $SID)"
for i in $(seq 1 20); do sleep 1; kill -0 $P 2>/dev/null || break; done
if [ -n "$SID" ] && [ "$SID" != "0" ]; then
  L=$(ps -eo pid=,sid= | awk -v s=$SID '$2==s{print $1}')
  [ -n "$L" ] && { kill -TERM $L 2>/dev/null; sleep 3; L=$(ps -eo pid=,sid= | awk -v s=$SID '$2==s{print $1}'); [ -n "$L" ] && kill -KILL $L 2>/dev/null; }
fi
pgrep -af "mcu_port:=$PORT" | grep -v pgrep || echo "slot ${SLOT:-0} stopped"
