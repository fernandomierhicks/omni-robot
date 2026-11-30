#!/usr/bin/env bash
# Explore runs, each on a fresh stack (a new map each). usage (WSL): RUNS="exA exB" bash two_explores.sh
# Stack logs go to $OMNI_EXPLORE_RUNS/stack_RUN.log, each run's logs to $OMNI_EXPLORE_RUNS/RUN.
S="$(cd "$(dirname "$0")" && pwd)"
OUTD="${OMNI_EXPLORE_RUNS:-/mnt/c/Users/ferna/explore_runs}"
mkdir -p "$OUTD"
for r in ${RUNS:-ex9 ex10}; do
  bash "$S/run_explore.sh" > "$OUTD/stack_$r.log" 2>&1 &
  sleep 5
  bash "$S/explore.sh" $r true
  bash "$S/stop3.sh"
  wait
done
