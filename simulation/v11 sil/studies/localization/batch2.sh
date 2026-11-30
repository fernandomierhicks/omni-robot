#!/usr/bin/env bash
# batch.sh with a start watchdog: a run whose first Go To hasn't gone out within START_S (wall; Nav2's composed
# container can stall at load in WSL) is stopped and started again, up to TRIES times. usage: SLOT=0 batch2.sh FILE
# Each line: RUN | stack env (MAP= LOCALIZER= DOORS= CLUTTER= FURNITURE= LOC_MONITOR=) | tour.sh args; '#' skipped.
K="$(cd "$(dirname "$0")" && pwd)"
OUTD=/mnt/c/Users/ferna/localization_runs
SLOT=${SLOT:-0}
START_S=${START_S:-300}
TRIES=${TRIES:-3}
while IFS='|' read -r run envs targs; do
  run=$(echo "$run" | xargs); [ -z "$run" ] || [ "${run:0:1}" = "#" ] && continue
  for try in $(seq 1 $TRIES); do
    echo "run $run (try $try): env [$envs] tour [$targs] $(date +%H:%M:%S)"
    env SLOT=$SLOT SKIP_BUILD=1 $envs bash "$K/run_stack.sh" > "$OUTD/stack_$run.log" 2>&1 &
    sleep 5
    TL="$OUTD/tour_$run.log"
    ( eval "SLOT=$SLOT bash \"$K/tour.sh\" $run $targs" < /dev/null > "$TL" 2>&1; echo "tour exit $?" >> "$TL" ) &
    TP=$!
    t0=$(date +%s); started=0
    while kill -0 $TP 2>/dev/null; do
      grep -q "goto " "$TL" 2>/dev/null && started=1
      if [ $started = 0 ] && [ $(( $(date +%s) - t0 )) -gt $START_S ]; then
        echo "run $run: no goal sent in ${START_S} s (stack stalled at start?): retrying"
        for p in $(pgrep -f "nav_speed.py goto .*nsp_loc_$SLOT/$run"); do kill $p; done
        break
      fi
      sleep 10
    done
    wait $TP 2>/dev/null
    cat "$TL"
    SLOT=$SLOT bash "$K/stop_loc.sh"
    wait
    [ $started = 1 ] && break
  done
  echo "run $run: finished $(date +%H:%M:%S)"
done < "$1"
echo "batch done"
