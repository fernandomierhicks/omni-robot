#!/usr/bin/env bash
# One progress line every 5 min for a batch of Explore runs: the run's latest status line (sim time, task, area),
# explorer goals sent, robot travel; STALL when nothing changed since the last check. usage: progress.sh TASK_OUTPUT
OUT="$1"
prev=""
while true; do
  line=$(grep -E "s wall, sim|explore ended|explore: " "$OUT" 2>/dev/null | tail -1 | cut -c1-150)
  goals=""
  run=$(grep -oE '"dir": "[^"]*"|--out [^ ]*' "$OUT" 2>/dev/null | tail -1)
  cur="$line"
  flag=""
  [ "$cur" = "$prev" ] && flag="STALL? no change in 5 min: "
  echo "$(date +%H:%M) ${flag}${line}"
  prev="$cur"
  grep -q "exited with code" "$OUT" 2>/dev/null && { echo "$(date +%H:%M) batch finished"; exit 0; }
  sleep 300
done
