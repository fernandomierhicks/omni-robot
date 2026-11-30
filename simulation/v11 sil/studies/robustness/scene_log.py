"""Records the sim's people and the things put in the house (the control port's {"scene": 1}, sim_world.scene) every
0.1 s of wall time to OUT/scene.jsonl, for render_tour.py. No ROS; stops on SIGINT / SIGTERM.

    OMNI_CONTROL_PORT=9513 python3 scene_log.py OUT
"""

import json
import os
import signal
import socket
import sys
import time
from pathlib import Path

stop = []
signal.signal(signal.SIGINT, lambda *a: stop.append(1))
signal.signal(signal.SIGTERM, lambda *a: stop.append(1))
port = int(os.environ.get("OMNI_CONTROL_PORT", 9873))
out = open(Path(sys.argv[1]) / "scene.jsonl", "a")
last_t = None
while not stop:
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=2.0) as s:
            s.sendall(b'{"scene": 1}\n')
            rep = json.loads(s.makefile().readline() or "{}")
        if rep.get("ok") and rep.get("t") != last_t:
            last_t = rep["t"]
            rep.pop("ok", None)
            out.write(json.dumps(rep) + "\n")
            out.flush()
    except (OSError, ValueError):
        pass
    time.sleep(0.1)
out.close()
