"""The robot's own missions not covered by ai_smoke.py / goalie_smoke.py, through the AI toolkit (omni_mcp's Robot), on
a running arm step (run_final.sh RUN stack, STACK_ARGS="objects:=colours"): Dance, Message (room by room until someone
is seen; the dynamic house's people walk round), Tower (stack the coloured blocks on the floor ahead), say / express.
Each mission's final task state and evidence; the tower judged on the sim's truth (/sim/objects z).

  & C:\\Users\\ferna\\.venvs\\omni-mcp\\Scripts\\python.exe "simulation/v13 final/missions_smoke.py" --rosbridge-port 9531
      --video-port 8531 --control-port 9533 [--only dance,message,tower,say] [--out result.json]
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "ros" / "tools"))
sys.path.insert(0, str(REPO / "ros" / "tools" / "omni_mcp"))

from ai_smoke import free_robot, hold_lease, mission_done, world_req  # noqa: E402
from server import Robot  # noqa: E402


def run(robot, name, args, timeout):
    t0 = time.monotonic()
    r = robot.mission(name, args, timeout, None)
    if not r["ok"]:
        return dict(mission=name, ok=False, started=False, reply=r.get("message"))
    d = mission_done(robot, r, timeout + 60.0)
    return dict(mission=name, ok=d.get("state") == "SUCCEEDED", state=d.get("state"), why=d.get("message"),
                evidence=d.get("evidence"), wall_s=round(time.monotonic() - t0, 1))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--rosbridge-port", type=int, default=9531)
    ap.add_argument("--video-port", type=int, default=8531)
    ap.add_argument("--control-port", type=int, default=9533)
    ap.add_argument("--only", default="say,dance,message,tower")
    ap.add_argument("--out")
    a = ap.parse_args()
    env = dict(OMNI_HOST=a.host, OMNI_CONTROL_PORT=str(a.control_port))
    robot = Robot(a.host, a.rosbridge_port, a.video_port, session="v13-missions", lease=False, log=lambda m: None)
    if not robot.rb.wait_up(15.0):
        sys.exit("no rosbridge")
    hold_lease(robot, True)
    res = []
    for name in a.only.split(","):
        free_robot(robot)
        try:
            if name == "say":
                r = robot.call("say", dict(text="Hello, I am checking my missions.", expression="happy"))
                res.append(dict(mission="say", ok=bool(r.get("ok")), reply=r.get("message")))
            elif name == "dance":
                res.append(run(robot, "dance", dict(routine="groove"), 180.0))
            elif name == "message":
                res.append(run(robot, "message", dict(text="Dinner is ready."), 900.0))
            elif name == "tower":
                res.append(run(robot, "tower", dict(max_blocks=3), 900.0))
        except Exception as e:                          # a broken check is a failed check
            res.append(dict(mission=name, ok=False, exception=repr(e)))
        print(json.dumps(res[-1], default=str)[:600], flush=True)
    robot.stop()
    robot.close()
    print(f"{sum(r['ok'] for r in res)}/{len(res)} missions passed")
    if a.out:
        Path(a.out).write_text(json.dumps(res, indent=1, default=str))


if __name__ == "__main__":
    main()
