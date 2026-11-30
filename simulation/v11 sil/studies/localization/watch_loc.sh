#!/usr/bin/env bash
# Progress of this kit's batches (Git Bash, for a Monitor): after 2 min, then every 5 min, one line per batch log
# (C:/Users/ferna/localization_runs/batch_NAME.log): its latest progress line (Explore's status, a Go To leg's end, a
# teleport), STALL? when it hasn't changed since the last check, CRASH when a node's traceback is in a stack log; exits
# when every batch has printed "batch done". usage: watch_loc.sh NAME ...
D=/c/Users/ferna/localization_runs
declare -A prev
sleep 120
while true; do
  done_n=0
  for r in "$@"; do
    L="$D/batch_$r.log"
    cur=$(grep -oE "^run [a-z0-9_]+" "$L" 2>/dev/null | tail -1 | cut -d' ' -f2)     # batch2: the run's own tour log
    T="$D/tour_$cur.log"; [ -n "$cur" ] && [ -f "$T" ] || T=/dev/null
    line=$(grep -hE "s wall, sim|explore ended|  end |teleport|doors |^run |retrying|Traceback|Error|failed|no console" "$L" "$T" 2>/dev/null | tail -1 | cut -c1-170)
    grep -q "batch done" "$L" 2>/dev/null && done_n=$((done_n + 1))
    f=""; [ -n "${prev[$r]}" ] && [ "$line" = "${prev[$r]}" ] && f="STALL? (no change in 5 min) "
    crash=$(grep -l -E "\[[a-z_0-9]+-[0-9]+\] Traceback|process has died" $D/stack_*.log 2>/dev/null | xargs -r -n1 basename | tr '\n' ' ')
    [ -n "$crash" ] && f="CRASH? ($crash) $f"
    echo "$(date +%H:%M) $r $f$line"
    prev[$r]="$line"
  done
  [ "$done_n" -ge "$#" ] && { echo "$(date +%H:%M) all batches done"; exit 0; }
  sleep 300
done
