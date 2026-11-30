# Stop only this kit's run and stack in SLOT (the localization kit's stop_loc.sh: INT, then its own setsid session).
# Never omni.sh stop or a broad pkill.
SLOT=${SLOT:-2}
for p in $(pgrep -f "nav_speed.py .*nsp_rb_$SLOT/"); do [ "$p" != "$$" ] && kill $p 2>/dev/null; done
SLOT=$SLOT bash "$(cd "$(dirname "$0")" && pwd)/../localization/stop_loc.sh"
