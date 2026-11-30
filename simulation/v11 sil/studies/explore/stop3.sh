# Stop only this kit's home-world stack of SLOT (0: domain 61, mcu_port 5771; 1: 62, 5781): INT, then TERM/KILL its
# whole session (setsid) if it lingers.
PORT=$((5771 + 10 * ${SLOT:-0}))
P=$(pgrep -f "arm.launch.py world:=home .*mcu_port:=$PORT" | head -1)
[ -z "$P" ] && { echo "no stack"; exit 0; }
SID=$(ps -o sid= -p $P | tr -d ' ')
kill -INT $P; echo "sent INT to $P (session $SID)"
for i in $(seq 1 20); do sleep 1; kill -0 $P 2>/dev/null || break; done
if [ -n "$SID" ] && [ "$SID" != "0" ]; then
  L=$(ps -eo pid=,sid= | awk -v s=$SID '$2==s{print $1}')
  [ -n "$L" ] && { kill -TERM $L 2>/dev/null; sleep 3; L=$(ps -eo pid=,sid= | awk -v s=$SID '$2==s{print $1}'); [ -n "$L" ] && kill -KILL $L 2>/dev/null; }
fi
pgrep -af "mcu_port:=$PORT" || echo "stack stopped"
