#!/usr/bin/env bash
# The 5-minute progress check (Git Bash, for a Monitor): per batch log, its last run line and the run log's last
# progress line; STALL? when nothing in that run log changed since the last check; exits when every batch is done.
# usage: watch.sh BATCH_NAME...   (C:/Users/ferna/robust_runs/batch_NAME.log)
D=/c/Users/ferna/robust_runs
declare -A last
while true; do
  done_all=1
  for b in "$@"; do
    B="$D/batch_$b.log"
    grep -q "batch done" "$B" 2>/dev/null && { echo "$(date +%H:%M) $b: batch done"; continue; }
    done_all=0
    run=$(grep -oE "^run [^ ]+ \(try" "$B" 2>/dev/null | tail -1 | awk '{print $2}')
    R="$D/run_$run.log"
    line=$(grep -E "\] (goto|  end|event|explore)|known " "$R" 2>/dev/null | tail -1 | cut -c1-150)
    sum=$(md5sum "$R" 2>/dev/null | cut -c1-8)
    flag=""; [ -n "${last[$b]}" ] && [ "${last[$b]}" = "$sum" ] && flag=" STALL?"
    last[$b]=$sum
    crash=""; grep -q "Traceback" "$D/stack_$run.log" 2>/dev/null && crash=" CRASH?"
    echo "$(date +%H:%M) $b/$run: $line$flag$crash"
  done
  [ $done_all = 1 ] && exit 0
  sleep 300
done
