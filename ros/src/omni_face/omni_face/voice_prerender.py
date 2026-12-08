"""Render the robot's fixed lines ahead, in the PC's picked voice, so a robot with no voice service in reach (the Pi
bench, or the PC off) still says them in that voice: the display's cache (voice.server_copy_path) answers before it
asks the server. Only what can be known ahead: the feelings' lines (lines.py), the missions' and games' lines
(moments.py) without a {field}. New realtime sentences (the chat, the voice brain, a line with a number in it) still
need the voice service; without it they fall back to the robot's own voice.

    python -m omni_face.voice_prerender [--preset cbt_vocoder] [--url http://127.0.0.1:9884] [--feeling neutral]
    bash ros/tools/voice_cache_sync.sh      # then copy the cache to the robot computer

Run it on the PC with the voice service up (the voice venv is not needed: it only asks the service over HTTP). Lines
already rendered are skipped, so it can be rerun after the lines change.
"""

from __future__ import annotations

import argparse
import os
import time

from omni_face import lines, moments
from omni_face.voice import PRESETS, Server, server_copy_path


def fixed_lines() -> list:
    out: set = set()

    def walk(o):
        if isinstance(o, str):
            out.add(o)
        elif isinstance(o, dict):
            for v in o.values():
                walk(v)
        elif isinstance(o, (list, tuple, set)):
            for v in o:
                walk(v)
    for mod, names in ((lines, ("REACT", "HOW_I_FEEL")), (moments, ("SAY", "MISSION_SAY"))):
        for n in names:
            if hasattr(mod, n):
                walk(getattr(mod, n))
    return sorted(t for t in out if t.strip() and "{" not in t)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--preset", default=os.environ.get("OMNI_VOICE_PRESET", "cbt_vocoder"))
    ap.add_argument("--url", default=os.environ.get("OMNI_VOICE_SERVER", "http://127.0.0.1:9884"))
    ap.add_argument("--feeling", default="neutral", help="the feeling each line is rendered in ('' or neutral)")
    a = ap.parse_args()
    voice = PRESETS[a.preset].get("server")
    if not voice:
        raise SystemExit(f"preset {a.preset} has no PC voice (it is a local one): nothing to render ahead")
    server = Server(a.url, listen=False)
    if not server.up():
        raise SystemExit(f"the voice service doesn't answer at {a.url}: start the face window, or voice_server.py")
    todo = fixed_lines()
    made = skipped = failed = 0
    t0 = time.monotonic()
    for i, text in enumerate(todo, 1):
        p = server_copy_path(voice, a.feeling, text)
        if p.exists() and p.stat().st_size > 1000:
            skipped += 1
            continue
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_suffix(".tmp.wav")
        if server.synth(text, tmp, voice, a.feeling):
            os.replace(tmp, p)
            made += 1
        else:
            failed += 1
            print(f"failed: {text}")
        if i % 20 == 0:
            print(f"{i}/{len(todo)} ({time.monotonic() - t0:.0f} s)")
    print(f"{len(todo)} lines in {voice}/{a.feeling}: {made} made, {skipped} already there, {failed} failed")


if __name__ == "__main__":
    main()
