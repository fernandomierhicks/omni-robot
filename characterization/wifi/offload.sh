#!/usr/bin/env bash
# The offload bench (README.md): can the PC do the robot computer's heavy work over the link? From Git Bash, anywhere:
#
#   bash characterization/wifi/offload.sh deploy               # copy this folder to the Pi (~/omni_ws/wifi)
#   bash characterization/wifi/offload.sh env                  # the two addresses, radios, clocks, what runs
#   bash characterization/wifi/offload.sh baseline [LABEL]     # A1 parked: rtt, UDP 5-50 Mb/s, TCP, both ways
#   bash characterization/wifi/offload.sh soak S LABEL [ARGS]  # A3: the offload's traffic for S s (+ Pi sampler)
#   bash characterization/wifi/offload.sh dds [LABEL] [CASES]  # A2: ROS 2 by size and QoS (domain 47)
#   bash characterization/wifi/offload.sh clock                # PC <-> Pi clock offset (clock_offset.py)
#   bash characterization/wifi/offload.sh shadow start|stop|status [slam|height|all]   # B: the PC's twins
#   bash characterization/wifi/offload.sh guard                # what the PC publishes into the robot's graph
#   bash characterization/wifi/offload.sh probe S LABEL        # B: on the Pi, how old each result is on arrival
#   bash characterization/wifi/offload.sh takeover on|off|status   # SLAM on the PC for real, the Pi's as fallback
#   bash characterization/wifi/offload.sh fetch                # the Pi's results/ -> results/
#   bash characterization/wifi/offload.sh status | stop-all    # the Pi's bench jobs (by pidfile)
#
# Nothing here changes the robot: the link and DDS tests use their own ports and domain 47; the shadow nodes join the
# robot's domain 0 through a static peer (its LOCALHOST discovery answers one), publish only under /offload/* (TF on
# /offload/tf through a relay) and `guard` checks that. The robot step, its nodes and its settings are left alone,
# except by `takeover on`: the console's SLAM params in /tmp go to standby and a new map starts (`off`, a reboot or a
# restart of the robot step puts them back).
# OMNI_PI (ssh host, default omni-cam); OMNI_PI_ADDR / OMNI_PC_ADDR override the addresses found.
set -euo pipefail

HOST=${OMNI_PI:-omni-cam}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
WSL_HERE=$(echo "$HERE" | sed -E 's#^/([a-zA-Z])/#/mnt/\L\1/#')
WSL_REPO=$(echo "$REPO" | sed -E 's#^/([a-zA-Z])/#/mnt/\L\1/#')
PY=${OMNI_PY:-/c/Users/ferna/.venvs/omni-robot-sim/Scripts/python.exe}
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=10)
REMOTE_DIR='~/omni_ws/wifi'
RESULTS="$HERE/results"
DOMAIN_TEST=47

remote() { "${SSH[@]}" "$HOST" "cd $REMOTE_DIR 2>/dev/null || true; $*"; }
bg() { remote "bash pi_bg.sh $*"; }
wsl_run() { MSYS_NO_PATHCONV=1 /c/Windows/System32/wsl.exe -d Ubuntu-24.04 -- bash -c "$1"; }

pi_addr() { [ -n "${OMNI_PI_ADDR:-}" ] && { echo "$OMNI_PI_ADDR"; return; }
    "${SSH[@]}" "$HOST" "ip -4 -o addr show scope global | awk '{print \$4}' | cut -d/ -f1 | head -1"; }
pc_addr() {   # the PC's IPv4 on the Pi's own /24 (the PC also has the 192.168.0.x switch; SSH may go over IPv6)
    [ -n "${OMNI_PC_ADDR:-}" ] && { echo "$OMNI_PC_ADDR"; return; }
    local p; p=$(pi_addr); p=${p%.*}.
    /c/Windows/System32/ipconfig.exe | tr -d '\r' | awk -v pre="$p" '/IPv4/ && index($NF, pre) == 1 {print $NF; exit}'
}

deploy() {
    tar -C "$HERE/.." -cf - --exclude=results --exclude=__pycache__ "$(basename "$HERE")" \
        | "${SSH[@]}" "$HOST" "mkdir -p ~/omni_ws && tar -C ~/omni_ws -xf - && mkdir -p $REMOTE_DIR/results && echo deployed to $HOST:$REMOTE_DIR"
}

band_check() {   # Dec 15 (Fernando): warn when either side is on 2.4 GHz (offloading needs both on 5 GHz: README, Dec 4)
    local pf pcb
    pf=$("${SSH[@]}" "$HOST" "iw dev wlan0 link 2>/dev/null | awk '/freq:/ {print int(\$2)}'" || true)
    pcb=$(/c/Windows/System32/netsh.exe wlan show interfaces 2>/dev/null | tr -d '\r' | awk -F': ' '/^ +Band /{print $2}' | head -1)
    [ -n "$pf" ] && [ "$pf" -lt 3000 ] && echo "   WARNING: the Pi is on 2.4 GHz ($pf MHz): offloading needs Minnexico_5ghz (rpi.md)"
    case "$pcb" in 2.4*) echo "   WARNING: the PC is on 2.4 GHz: offloading needs Minnexico_5ghz (rpi.md); netsh wlan connect name=Minnexico_5ghz" ;; esac
    return 0
}

sampler() {   # sampler NAME SECONDS: the Pi's load and radio beside a test
    bg start "sample_$1" python3 pi_sample.py "results/pi_$1.jsonl" --seconds "$2" >/dev/null
}

fetch() {
    mkdir -p "$RESULTS"
    "${SSH[@]}" "$HOST" "cd $REMOTE_DIR/results && tar -cf - ." | tar -C "$RESULTS" -xf -
    echo "fetched the Pi's results -> $RESULTS"
}

link_server() { bg start link python3 link_test.py serve --seconds 14400 >/dev/null; }

case "${1:-}" in
    deploy) deploy ;;
    env)
        P=$(pi_addr); C=$(pc_addr)
        echo "== Pi $HOST at $P, the PC at $C (as the Pi sees it)"
        remote "iw dev wlan0 link 2>/dev/null | grep -E 'Connected|SSID|freq|signal|bitrate' | sed 's/^/   Pi  /'; \
            timedatectl | grep -E 'synchronized' | sed 's/^ */   Pi  /'; \
            echo \"   Pi  load \$(cut -d' ' -f1-3 /proc/loadavg), up \$(uptime -p)\"; \
            systemctl is-active omni-console >/dev/null && echo '   Pi  omni-console active'"
        /c/Windows/System32/netsh.exe wlan show interfaces 2>/dev/null | tr -d '\r' \
            | grep -E '^\s+(SSID|BSSID|Band|Channel|Radio type|Receive rate|Transmit rate|Signal)\s' | sed 's/^ */   PC  /'
        /c/Windows/System32/w32tm.exe /query /status 2>&1 | tr -d '\r' | grep -E 'Source|Last Successful|error' \
            | sed 's/^/   PC  time: /' || true
        band_check
        ;;
    baseline)
        label=${2:-parked}
        deploy >/dev/null; link_server; sampler "baseline_$label" 110
        "$PY" "$HERE/link_test.py" all "$(pi_addr)" --label "$label" --out "$RESULTS"
        sleep 5; fetch >/dev/null
        remote "tail -1 results/pi_baseline_$label.jsonl"
        ;;
    soak)
        secs=${2:?seconds}; label=${3:?label}; shift 3
        deploy >/dev/null; link_server; sampler "soak_$label" "$((secs + 5))"
        "$PY" "$HERE/link_test.py" soak "$(pi_addr)" --seconds "$secs" --label "$label" --out "$RESULTS" "$@"
        sleep 6; fetch >/dev/null
        ;;
    dds)
        label=${2:-parked}; cases=${3:-all}
        deploy >/dev/null
        P=$(pi_addr); C=$(pc_addr)
        bg stop dds >/dev/null || true
        bg start dds env ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS="$C" bash -c \
            "'source /opt/ros/jazzy/setup.bash && exec python3 dds_sweep.py pi --domain $DOMAIN_TEST --lifetime 1800'"
        sampler "dds_$label" 400
        wsl_run "source /opt/ros/jazzy/setup.bash; export ROS_STATIC_PEERS=$P ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET; \
            cd '$WSL_HERE' && python3 dds_sweep.py pc --domain $DOMAIN_TEST --cases $cases --label $label --out '$WSL_HERE/results'"
        bg stop dds >/dev/null || true
        bg stop "sample_dds_$label" >/dev/null || true
        sleep 1; fetch >/dev/null
        ;;
    clock)
        C=$(pc_addr); P=$(pi_addr)
        "${SSH[@]}" "$HOST" "cd ~/omni_ws/tools 2>/dev/null && (timeout 30 python3 clock_offset.py serve --seconds 25 >/dev/null 2>&1 &)"
        sleep 1
        wsl_run "cd '$WSL_REPO/ros/tools' && python3 clock_offset.py probe $P --n 200"
        echo "(offset = the Pi's clock minus the PC's; the PC's Windows Time service: offload.sh env)"
        ;;
    shadow)
        what=${3:-slam}
        case "${2:-status}" in
            start)
                P=$(pi_addr)
                wsl_run "cd '$WSL_HERE/shadow' && OMNI_PI_ADDR=$P bash shadow.sh start $what"
                ;;
            stop) wsl_run "cd '$WSL_HERE/shadow' && bash shadow.sh stop $what" ;;
            status) wsl_run "cd '$WSL_HERE/shadow' && bash shadow.sh status" ;;
            *) echo "shadow start|stop|status [slam|height|all]"; exit 1 ;;
        esac
        ;;
    guard)
        P=$(pi_addr)
        wsl_run "cd '$WSL_HERE/shadow' && OMNI_PI_ADDR=$P bash shadow.sh guard"
        ;;
    probe)
        secs=${2:?seconds}; label=${3:?label}
        deploy >/dev/null
        C=$(pc_addr)
        sampler "probe_$label" "$((secs + 5))"
        remote "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=$C; source /opt/ros/jazzy/setup.bash; \
            source ~/omni_ws/install/setup.bash; nice -n 5 python3 shadow/age_probe.py --seconds $secs \
            --out results/probe_$label.json"
        sleep 6; fetch >/dev/null
        ;;
    takeover)   # SLAM on the PC drives the robot, the Pi's own SLAM the fallback (README.md, Dec 5)
        case "${2:-status}" in
            on)
                deploy >/dev/null
                C=$(pc_addr); P=$(pi_addr)
                echo "== the PC twin, fresh (${OFFLOAD_SLAM_ARGS:=--profile full})"
                wsl_run "cd '$WSL_HERE/shadow' && bash shadow.sh stop all" >/dev/null || true
                wsl_run "cd '$WSL_HERE/shadow' && OMNI_PI_ADDR=$P OFFLOAD_SLAM_ARGS='$OFFLOAD_SLAM_ARGS' bash shadow.sh start slam" || exit 1
                echo "== the Pi's SLAM to standby, a new map on both"
                remote "bash shadow/takeover_pi.sh standby && bash shadow/takeover_pi.sh slam_new"
                sleep 8
                echo "== the arbiter (on the Pi)"
                bg start arbiter bash -c "'set +u; source /opt/ros/jazzy/setup.bash; source ~/omni_ws/install/setup.bash; \
                    export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=$C; \
                    exec python3 shadow/arbiter.py'"
                sleep 4; remote "bash shadow/takeover_pi.sh status"
                ;;
            off)
                bg stop arbiter || true
                remote "bash shadow/takeover_pi.sh restore && bash shadow/takeover_pi.sh slam_new"
                wsl_run "cd '$WSL_HERE/shadow' && bash shadow.sh stop all" || true
                ;;
            status) remote "bash shadow/takeover_pi.sh status"; bg log arbiter 8 || true ;;
            *) echo "takeover on|off|status"; exit 1 ;;
        esac
        ;;
    fetch) fetch ;;
    status) bg status ;;
    stop-all)
        for j in $(remote "ls /tmp/offload_run/ 2>/dev/null" | sed -n 's/\.pid$//p'); do bg stop "$j"; done
        wsl_run "cd '$WSL_HERE/shadow' && bash shadow.sh stop all" || true
        ;;
    *) sed -n '2,17p' "${BASH_SOURCE[0]}"; exit 1 ;;
esac
