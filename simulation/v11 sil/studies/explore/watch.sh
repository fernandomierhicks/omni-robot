#!/usr/bin/env bash
# Progress of parallel batches (Git Bash on Windows, for a Monitor): the first line after 90 s, then one every 5 min per
# run: its latest status (sim time, task, area), STALL? when its mapped area hasn't grown since the last check; exits when every
# run has ended (its "explore_end") or no batch is left in WSL. usage: watch.sh RUN ... (batch logs batch_RUN.log)
D=${OMNI_EXPLORE_RUNS_WIN:-/c/Users/ferna/explore_runs}
declare -A prev
sleep 90
while true; do
  ended=0
  for r in "$@"; do
    L="$D/batch_$r.log"
    line=$(grep -E "s wall, sim|explore ended|Traceback|Error|failed" "$L" 2>/dev/null | grep -v explore_end | tail -1 | cut -c1-150)
    grep -q '"explore_end"' "$L" 2>/dev/null && ended=$((ended + 1))
    area=$(echo "$line" | grep -oE "known [0-9.]+ m2")                # the mapped area: a stall when it stops growing
    f=""; [ -n "${prev[$r]}" ] && [ "$area$line" != "" ] && [ "${area:-$line}" = "${prev[$r]}" ] && f="STALL? (area unchanged in 5 min) "
    crash=$(grep -m1 -oE "\[[a-z_]+-[0-9]+\] Traceback" "$D/stack_$r.log" 2>/dev/null)   # a node died in the stack
    [ -n "$crash" ] && f="CRASH ($crash) $f"
    echo "$(date +%H:%M) $r $f$line"
    prev[$r]="${area:-$line}"
  done
  [ "$ended" -ge "$#" ] && { echo "$(date +%H:%M) all runs ended"; exit 0; }
  n=$(MSYS_NO_PATHCONV=1 /c/Windows/System32/wsl.exe -d Ubuntu-24.04 -- pgrep -fc two_explores.sh)
  [ "$n" = "0" ] && { echo "$(date +%H:%M) no batch left in WSL"; exit 0; }
  sleep 300
done
