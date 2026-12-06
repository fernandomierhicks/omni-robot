#!/usr/bin/env bash
# Background jobs of the offload bench on the robot computer, by pidfile (never pkill -f over SSH: the pattern is in
# the remote shell's own command line, rpi.md Gotchas). Runs on the Pi from ~/omni_ws/wifi:
#
#   bash pi_bg.sh start NAME CMD...    # CMD in the background, its own session; log /tmp/offload_NAME.log
#   bash pi_bg.sh stop NAME            # SIGINT, then SIGKILL after 3 s, the whole session
#   bash pi_bg.sh status [NAME]        # running or not (all jobs without NAME)
#   bash pi_bg.sh log NAME [N]         # the last N lines of its log
set -uo pipefail
cd "$(dirname "$0")"
RUN=/tmp/offload_run
mkdir -p "$RUN"

alive() { [ -f "$RUN/$1.pid" ] && kill -0 "$(cat "$RUN/$1.pid")" 2>/dev/null; }

case "${1:-}" in
    start)
        name=$2; shift 2
        if alive "$name"; then echo "$name already running (pid $(cat "$RUN/$name.pid"))"; exit 0; fi
        setsid nohup "$@" > "/tmp/offload_$name.log" 2>&1 < /dev/null &
        echo $! > "$RUN/$name.pid"
        sleep 1
        alive "$name" && echo "$name started (pid $(cat "$RUN/$name.pid"))" \
            || { echo "$name died at start:"; tail -20 "/tmp/offload_$name.log"; exit 1; }
        ;;
    stop)
        name=$2
        if alive "$name"; then
            pid=$(cat "$RUN/$name.pid")
            kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid"
            for _ in 1 2 3 4 5 6; do alive "$name" || break; sleep 0.5; done
            alive "$name" && { kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid"; }
            echo "$name stopped"
        else
            echo "$name not running"
        fi
        rm -f "$RUN/$name.pid"
        ;;
    status)
        for f in "$RUN"/${2:-*}.pid; do
            [ -e "$f" ] || { echo "no jobs"; break; }
            n=$(basename "$f" .pid)
            alive "$n" && echo "$n running (pid $(cat "$f"))" || echo "$n stopped"
        done
        ;;
    log) tail -n "${3:-30}" "/tmp/offload_$2.log" ;;
    *) sed -n '2,9p' "$0"; exit 1 ;;
esac
