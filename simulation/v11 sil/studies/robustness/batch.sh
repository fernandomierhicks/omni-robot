#!/usr/bin/env bash
# Robustness runs one after another, each on a fresh stack, with a start watchdog (Nav2's composed container can stall
# at load in WSL: retried). usage: SLOT=2 batch.sh FILE
# Each line: RUN | stack env (MAP= DOORS= FURNITURE= CLUTTER=, as ../localization/run_stack.sh) | goto|explore | args
# '#' lines skipped. Logs: C:/Users/ferna/robust_runs/{stack,run}_RUN.log
K="$(cd "$(dirname "$0")" && pwd)"
L="$K/../localization"
OUTD=/mnt/c/Users/ferna/robust_runs; mkdir -p "$OUTD"
SLOT=${SLOT:-2}
START_S=${START_S:-420}
TRIES=${TRIES:-3}
while IFS='|' read -r run envs mode targs; do
  run=$(echo "$run" | xargs); [ -z "$run" ] || [ "${run:0:1}" = "#" ] && continue
  mode=$(echo "$mode" | xargs)
  for try in $(seq 1 $TRIES); do
    echo "run $run (try $try): env [$envs] $mode [$targs] $(date +%H:%M:%S)"
    env SLOT=$SLOT SKIP_BUILD=1 $envs bash "$L/run_stack.sh" > "$OUTD/stack_$run.log" 2>&1 &
    sleep 5
    TL="$OUTD/run_$run.log"
    ( eval "SLOT=$SLOT bash \"$K/run.sh\" $run $mode $targs" < /dev/null > "$TL" 2>&1; echo "run exit $?" >> "$TL" ) &
    TP=$!
    t0=$(date +%s); started=0
    while kill -0 $TP 2>/dev/null; do
      grep -qE "goto |explore: " "$TL" 2>/dev/null && started=1
      if [ $started = 0 ] && [ $(( $(date +%s) - t0 )) -gt $START_S ]; then
        echo "run $run: nothing sent in ${START_S} s (stack stalled at start?): retrying"
        for p in $(pgrep -f "nav_speed.py .*nsp_rb_$SLOT/$run"); do kill $p; done
        break
      fi
      sleep 10
    done
    wait $TP 2>/dev/null
    tail -5 "$TL"
    SLOT=$SLOT bash "$K/stop.sh"
    wait
    [ $started = 1 ] && break
  done
  echo "run $run: finished $(date +%H:%M:%S)"
done < "$1"
echo "batch done"
