#!/usr/bin/env bash
# Scenarios one after another in SLOT, each on a fresh stack (WSL). usage: SLOT=0 batch.sh SCENARIO_FILE
# Each line: RUN | stack env (MAP= LOCALIZER= DOORS= CLUTTER= FURNITURE=) | tour.sh args; '#' lines skipped.
# Stack logs: localization_runs/stack_RUN.log; the tour's log: this script's stdout.
K="$(cd "$(dirname "$0")" && pwd)"
OUTD=/mnt/c/Users/ferna/localization_runs
SLOT=${SLOT:-0}
while IFS='|' read -r run envs targs; do
  run=$(echo "$run" | xargs); [ -z "$run" ] || [ "${run:0:1}" = "#" ] && continue
  echo "run $run: env [$envs] tour [$targs] $(date +%H:%M:%S)"
  env SLOT=$SLOT SKIP_BUILD=1 $envs bash "$K/run_stack.sh" > "$OUTD/stack_$run.log" 2>&1 &
  sleep 5
  eval "SLOT=$SLOT bash \"$K/tour.sh\" $run $targs" < /dev/null || echo "run $run: tour exited $?"
  SLOT=$SLOT bash "$K/stop_loc.sh"
  wait
  echo "run $run: finished $(date +%H:%M:%S)"
done < "$1"
echo "batch done"
