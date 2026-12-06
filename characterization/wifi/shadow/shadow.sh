#!/usr/bin/env bash
# The PC's shadow of the robot's heavy nodes (README.md, Phase B). Runs in WSL (offload.sh shadow ... calls it):
#
#   OMNI_PI_ADDR=192.168.1.90 bash shadow.sh start slam|height|all   # tf relay + the twin(s), then the graph guard
#   bash shadow.sh stop slam|height|all                               # SIGINT their process groups (by pidfile)
#   bash shadow.sh status
#   OMNI_PI_ADDR=... bash shadow.sh guard                              # graph_guard.py: do we publish outside /offload?
#
# The twins join the robot's ROS domain (0) through a static peer: the robot's nodes use LOCALHOST discovery, which
# still answers a peer that names them. So they see the robot's real /scan_filtered, /tf, /odometry/filtered, depth.
# Everything they publish is remapped under /offload/*; TF goes through tf_relay.py on /offload/tf; rosout is off.
# They must never run beside a sim on domain 0 in WSL (they'd merge the sim's graph with the robot's): start refuses
# while one runs (OFFLOAD_FORCE=1 overrides). OFFLOAD_SLAM_ARGS: shadow_params.py's slam options (default
# "--every-scan": the parked robot's scans all matched); OFFLOAD_HEIGHT_ARGS likewise (default full profile).
set -uo pipefail
cd "$(dirname "$0")"
RUN=/tmp/offload_shadow
mkdir -p "$RUN"

ros_env() {
    set +u                                   # ROS's setup scripts read unset variables
    source /opt/ros/jazzy/setup.bash
    [ -f ~/omni_ws/install/setup.bash ] && source ~/omni_ws/install/setup.bash
    set -u
    export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    export ROS_STATIC_PEERS=${OMNI_PI_ADDR:?set OMNI_PI_ADDR to the Pi address}
}

alive() { [ -f "$RUN/$1.pid" ] && kill -0 "$(cat "$RUN/$1.pid")" 2>/dev/null; }

launch() {   # launch NAME CMD...: its own session, log $RUN/NAME.log
    local name=$1; shift
    alive "$name" && { echo "  $name already running"; return 0; }
    setsid "$@" > "$RUN/$name.log" 2>&1 < /dev/null &
    echo $! > "$RUN/$name.pid"
    sleep 2
    alive "$name" && echo "  $name started (pid $(cat "$RUN/$name.pid"), log $RUN/$name.log)" \
        || { echo "  $name died at start:"; tail -20 "$RUN/$name.log"; return 1; }
}

halt() {
    local name=$1
    if alive "$name"; then
        local pid; pid=$(cat "$RUN/$name.pid")
        kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid"
        for _ in $(seq 10); do alive "$name" || break; sleep 0.5; done
        alive "$name" && kill -KILL -- "-$pid" 2>/dev/null
        echo "  $name stopped"
    fi
    rm -f "$RUN/$name.pid"
}

preflight() {
    local others
    others=$(ps -eo pid,args | grep -E "ros2 launch|omni_sim|mujoco|component_container|_node( |$)" \
        | grep -vE "grep|offload|/tmp/offload_shadow" | grep -v "async_slam_toolbox_node.*offload_slam" || true)
    if [ -n "$others" ] && [ -z "${OFFLOAD_FORCE:-}" ]; then
        echo "REFUSED: ROS is running in WSL (a sim on domain 0 would merge with the robot's graph):"
        echo "$others" | head -8
        echo "stop it first, or OFFLOAD_FORCE=1 if it is on another domain"
        exit 1
    fi
}

relay() { launch tf_relay python3 tf_relay.py; }

start_slam() {
    python3 shadow_params.py slam "$RUN/slam.yaml" ${OFFLOAD_SLAM_ARGS:---every-scan} || return 1
    # in the /offload namespace: slam_toolbox's relative names (map, pose, and slam_toolbox/* topics AND services such
    # as slam_toolbox/serialize_map, which the robot's console calls) land under /offload/; TF is absolute, remapped
    launch slam ros2 run slam_toolbox async_slam_toolbox_node --ros-args -r __ns:=/offload -r __node:=slam \
        --params-file "$RUN/slam.yaml" --disable-rosout-logs \
        -r /tf:=/offload/tf -r /tf_static:=/offload/tf_static || return 1
    python3 lifecycle_up.py offload/slam --timeout 30
}

start_height() {
    python3 shadow_params.py height "$RUN/height.yaml" ${OFFLOAD_HEIGHT_ARGS:-} || return 1
    local r=()
    for t in grid classes state catalog candidates grid_updates label; do
        r+=(-r "/floor_obstacles/$t:=/offload/floor_obstacles/$t")
    done
    launch height ros2 run omni_arm height_map --ros-args -r __node:=offload_height_map \
        --params-file "$RUN/height.yaml" --disable-rosout-logs \
        -r /tf:=/offload/tf -r /tf_static:=/offload/tf_static -r /speed_limit:=/offload/speed_limit "${r[@]}"
}

case "${1:-}" in
    start)
        what=${2:-slam}
        preflight
        ros_env
        echo "== shadow $what (domain 0, peer $ROS_STATIC_PEERS)"
        relay || exit 1
        case $what in
            slam) start_slam ;;
            height) start_height ;;
            all) start_slam; start_height ;;
        esac
        sleep 3
        python3 graph_guard.py || { echo "== the guard failed: stopping the shadow"; bash "$0" stop all; exit 1; }
        ;;
    stop)
        case ${2:-all} in
            slam) halt slam ;;
            height) halt height ;;
            all) halt slam; halt height; halt tf_relay ;;
        esac
        ;;
    status)
        for n in tf_relay slam height; do
            alive "$n" && echo "  $n running (pid $(cat "$RUN/$n.pid"))" || echo "  $n stopped"
        done
        ;;
    guard) ros_env; python3 graph_guard.py ;;
    *) sed -n '2,15p' "$0"; exit 1 ;;
esac
