# end the current Explore run of the batch (the batch goes on to its next run)
for p in $(pgrep -f "ros/tools/nav_speed.py explore"); do kill -INT $p && echo "ended run $p"; done
