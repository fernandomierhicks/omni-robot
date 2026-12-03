#!/usr/bin/env bash
# Copy the PC's rendered voice lines (voice_prerender, and everything the PC's face window has said) to the robot
# computer's display cache, so the Pi says them in the picked voice with no voice service in reach.
#   bash ros/tools/voice_cache_sync.sh            # OMNI_PI (default omni-cam)
# Only the display's copies (tts/server_copy), not the voice service's own cache. Restart nothing: the display reads the
# cache file by file.
set -euo pipefail
HOST=${OMNI_PI:-omni-cam}
SRC="$HOME/.cache/omni_face/tts/server_copy"
[ -d "$SRC" ] || { echo "no $SRC: run python -m omni_face.voice_prerender first"; exit 1; }
tar -C "$SRC" -cf - . | ssh -o BatchMode=yes "$HOST" 'mkdir -p ~/.cache/omni_face/tts/server_copy && tar -C ~/.cache/omni_face/tts/server_copy -xf - && find ~/.cache/omni_face/tts/server_copy -name "*.wav" | wc -l'
