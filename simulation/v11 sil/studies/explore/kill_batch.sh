# Stop a whole two_explores.sh batch and its stack: only this kit's own processes (never omni.sh stop or a broad pkill).
for pat in "two_explores.sh" "ros/tools/nav_speed.py explore" "studies/explore/follow_log.py"; do
  for p in $(pgrep -f "$pat"); do [ "$p" != "$$" ] && [ "$p" != "$PPID" ] && kill $p 2>/dev/null && echo "killed $p ($pat)"; done
done
bash "$(dirname "$0")/stop3.sh"
