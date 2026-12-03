#!/bin/bash
# The world's half of a Pi-in-the-loop "goals" run (WSL): the bridge (house, firmware SIL) and the goals scorer, ROS
# domain 43, MCU port 5771 (reached by the Pi through an ssh tunnel), sim clock at 10 ms. Leaves Fernando's stack alone.
WS=$HOME/omni_ws
OUT=$HOME/hil; mkdir -p $OUT
export ROS_DOMAIN_ID=43 ROS_STATIC_PEERS=192.168.1.90
unset ROS_AUTOMATIC_DISCOVERY_RANGE
export OMNI_SIM_DIR="$WS/sim" OMNI_MAPS_DIR="$WS/maps" OMNI_FIRMWARE_DIR="$WS/firmware" OMNI_ROS_SRC="$WS/src"
export OMNI_VERSION_FILE="$WS/version.json" PYTHONDONTWRITEBYTECODE=1 RCUTILS_COLORIZED_OUTPUT=0
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
source $HOME/.venvs/omni-ros/bin/activate
setsid ros2 launch omni_bringup goals.launch.py side:=sim mcu_port:=5771 console:=false viewer:=false foxglove:=false \
    clock_period:=0.01 out:=hil_pi_dec2 "$@" > $OUT/pc.log 2>&1 &
L=$!
echo "pc launch $L"
for i in $(seq 1 1200); do                       # up to 20 min; the scorer ends the step
    kill -0 $L 2>/dev/null || break
    grep -qE "goals: done|wrote .*hil_pi_dec2|scored" $OUT/pc.log && sleep 5 && break
    sleep 1
done
grep -E "goal|Goal|arriv|scor|wrote|result" $OUT/pc.log | tail -25
kill -INT -$L 2>/dev/null; sleep 6; kill -KILL -$L 2>/dev/null
ls -t $WS/sim/studies/results | grep -i hil | head -3
echo pc-done
