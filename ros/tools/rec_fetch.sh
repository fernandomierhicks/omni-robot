#!/usr/bin/env bash
# The flight recorder's recordings (omni_console/recorder.py: the status bar's ● Rec) from the robot to the PC.
# From Git Bash:
#   bash ros/tools/rec_fetch.sh list              the recordings on the robot: name, size, length, why it stopped
#   bash ros/tools/rec_fetch.sh fetch NAME        copy one (its folder, NAME.meta.json, .cpu.jsonl, .mcu.bin, .sd.bin)
#   bash ros/tools/rec_fetch.sh sd NAME           copy its MCU SD log if it landed after the fetch (sd_log.py reads it)
#   bash ros/tools/rec_fetch.sh latest            copy the newest
#   bash ros/tools/rec_fetch.sh faults            copy mcu_link's fault-stop dumps (faults/*.mcu.bin) not yet here
#   bash ros/tools/rec_fetch.sh trip              copy the trip log (trip_log.py: 1 Hz, always) files not yet here,
#                                                 and the newest again (it grows): ~/omni_data/triplog -> DEST/../triplog
# Then read the MCU's side: $py ros/tools/mcu_log.py DEST/NAME (tables in DEST/NAME_mcu/; the sim venv); the trip
# log: $py ros/tools/trip_log.py.
# Where: the robot's ~/omni_data/recordings -> C:/Users/ferna/robot_data/recordings (outside Dropbox: real recordings
# stay out of the source tree, AGENTS.md). OMNI_PI names the robot (default omni-cam; omni-cam-eth over the cable),
# OMNI_REC_DEST the PC folder. A copy that exists already is skipped (delete it on the PC to fetch it again).
set -euo pipefail
HOST=${OMNI_PI:-omni-cam}
SRC='~/omni_data/recordings'
DEST=${OMNI_REC_DEST:-/c/Users/ferna/robot_data/recordings}
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=15 -o ServerAliveInterval=10 -o ServerAliveCountMax=3)
SCP=(scp -q -o BatchMode=yes -o ServerAliveInterval=10 -o ServerAliveCountMax=3)

list() {
    "${SSH[@]}" "$HOST" 'bash -s' <<'EOF'
cd ~/omni_data/recordings 2>/dev/null || { echo "no recordings yet"; exit 0; }
for d in $(ls -1d */ 2>/dev/null | sort -r); do
    n=${d%/}
    printf '%s  %s  ' "$n" "$(du -sh "$n" | cut -f1)"
    python3 - "$n.meta.json" <<'PY' 2>/dev/null || echo "no meta"
import json, sys
m = json.load(open(sys.argv[1]))
c = m.get("cpu") or {}
b = m.get("blackbox") or {}
print(f"{m.get('duration_s', '?')} s, {m.get('profile', 'full')}, {m.get('stopped', 'recording')}"
      + (f", note: {m['note']}" if m.get("note") else "")
      + (f", load {c.get('load_mean')} (max {c.get('load_max')})" if c else "")
      + (f", MCU {(b.get('bytes') or 0) / 1e6:.1f} MB, {b.get('dropped', '?')} dropped" if b else ""))
PY
done
if ls faults/*.mcu.bin >/dev/null 2>&1; then echo; echo "fault-stop dumps (faults/):"; ls -1sh faults/*.mcu.bin | tail -n +2; fi
echo
df -h ~ | tail -1 | awk '{print "free on the robot: " $4}'
EOF
}

fetch() {
    local name=$1
    [[ "$name" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "bad name: $name"; exit 1; }
    mkdir -p "$DEST"
    if [ -d "$DEST/$name" ]; then echo "already here: $DEST/$name"; return 0; fi
    echo "fetching $name -> $DEST/$name"
    "${SCP[@]}" -r "$HOST:omni_data/recordings/$name" "$DEST/$name.part"
    "${SCP[@]}" "$HOST:omni_data/recordings/$name.meta.json" "$DEST/$name.meta.json" || echo "(no meta file)"
    # the computer's load beside the bag (recorder.py ProcSampler, since Dec 1 evening; older recordings have none)
    "${SCP[@]}" "$HOST:omni_data/recordings/$name.cpu.jsonl" "$DEST/$name.cpu.jsonl" 2>/dev/null || true
    # the MCU black box (mcu_link, since Dec 2): every byte to and from the MCU
    if "${SCP[@]}" "$HOST:omni_data/recordings/$name.mcu.bin" "$DEST/$name.mcu.bin" 2>/dev/null; then
        echo "MCU black box: $(du -h "$DEST/$name.mcu.bin" | cut -f1) (read it: \$py ros/tools/mcu_log.py $DEST/$name)"
    fi
    # the MCU's own SD log (Dec 2): pulled by mcu_link after the recording once the robot is disarmed (.sd-2.bin ...
    # if the MCU restarted mid-recording)
    local sd
    for sd in $("${SSH[@]}" "$HOST" "cd omni_data/recordings && ls -1 $name.sd.bin $name.sd-*.bin 2>/dev/null" || true); do
        "${SCP[@]}" "$HOST:omni_data/recordings/$sd" "$DEST/$sd" && \
            echo "MCU SD log: $(du -h "$DEST/$sd" | cut -f1) $sd (read it: \$py ros/tools/sd_log.py $DEST/$sd)"
    done
    if "${SSH[@]}" "$HOST" "ls omni_data/recordings/$name.sd*.pending >/dev/null 2>&1"; then
        echo "MCU SD log: not pulled yet (disarm the robot: mcu_link pulls it; then: bash ros/tools/rec_fetch.sh sd $name)"
    fi
    mv "$DEST/$name.part" "$DEST/$name"
    # the same files and sizes on both sides
    local here there
    here=$(cd "$DEST/$name" && find . -type f -printf '%s %p\n' | sort)
    there=$("${SSH[@]}" "$HOST" "cd omni_data/recordings/$name && find . -type f -printf '%s %p\n' | sort")
    if [ "$here" == "$there" ]; then echo "ok: $(du -sh "$DEST/$name" | cut -f1) in $DEST/$name"
    else echo "MISMATCH between the robot and the PC copy:"; diff <(echo "$there") <(echo "$here") || true; exit 1; fi
}

case "${1:-list}" in
    list) list ;;
    fetch) fetch "${2:?fetch NAME}" ;;
    sd)                                          # a recording's SD log that landed after it was fetched
        name=${2:?sd NAME}
        [[ "$name" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "bad name: $name"; exit 1; }
        mkdir -p "$DEST"
        got=0
        for sd in $("${SSH[@]}" "$HOST" "cd omni_data/recordings && ls -1 $name.sd.bin $name.sd-*.bin 2>/dev/null" || true); do
            [ -f "$DEST/$sd" ] && { echo "already here: $sd"; got=1; continue; }
            "${SCP[@]}" "$HOST:omni_data/recordings/$sd" "$DEST/$sd" && got=1 && \
                echo "MCU SD log: $(du -h "$DEST/$sd" | cut -f1) $sd (read it: \$py ros/tools/sd_log.py $DEST/$sd)"
        done
        [ "$got" = 1 ] || echo "no SD log for $name on the robot yet (pending until the robot is disarmed, or no card)" ;;
    faults)
        mkdir -p "$DEST/faults"
        for f in $("${SSH[@]}" "$HOST" "cd omni_data/recordings/faults 2>/dev/null && ls -1 *.mcu.bin 2>/dev/null"); do
            [ -f "$DEST/faults/$f" ] && continue
            "${SCP[@]}" "$HOST:omni_data/recordings/faults/$f" "$DEST/faults/$f" && echo "fetched faults/$f"
        done ;;
    trip)                                        # the trip log (omni_console/trip_log.py): one gzip file per hour
        TDEST=${OMNI_TRIP_DEST:-$(dirname "$DEST")/triplog}
        mkdir -p "$TDEST"
        files=$("${SSH[@]}" "$HOST" "cd omni_data/triplog 2>/dev/null && ls -1 *.jsonl.gz 2>/dev/null | sort" || true)
        [ -n "$files" ] || { echo "no trip log on the robot"; exit 0; }
        newest=$(echo "$files" | tail -1)
        n=0
        for f in $files; do
            [[ "$f" =~ ^[0-9_-]+\.jsonl\.gz$ ]] || continue
            [ -f "$TDEST/$f" ] && [ "$f" != "$newest" ] && continue
            "${SCP[@]}" "$HOST:omni_data/triplog/$f" "$TDEST/$f" && n=$((n + 1))
        done
        echo "trip log: $n file(s) copied to $TDEST ($(du -sh "$TDEST" | cut -f1) here; read: \$py ros/tools/trip_log.py)" ;;
    latest)
        n=$("${SSH[@]}" "$HOST" "cd $SRC 2>/dev/null && ls -1d */ | sort -r | head -1 | tr -d /")
        [ -n "$n" ] || { echo "no recordings on the robot"; exit 1; }
        fetch "$n" ;;
    *) sed -n '2,15p' "$0"; exit 1 ;;
esac
