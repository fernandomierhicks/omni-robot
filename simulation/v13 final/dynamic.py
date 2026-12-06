"""The dynamic house (Dec 4, Fernando: "people walking, obstacles that appear and disappear every so often, open and closed
doors"): a background driver for a running arm step in world:=home, through the sim bridge's control port. Beside
nav_speed.py's events on the robot's route (people head-on / crossing / standing, things dropped ahead), it keeps the
whole house changing on the sim's clock:

  people     N walking room to room (sim_people), set once
  things     every --thing-every s (+-50%): a thing set down at a random free spot in a room >= 1.5 m from the robot
             (sim_world.scatter) while fewer than --things-max are out, else the oldest one taken away (not while the
             robot is within 1.2 m of it)
  doors      every --door-every s (+-50%): an inner door (not the den's, outside doors or closets) >= 1.8 m from the robot
             shut, or a shut one opened again; at most --doors-max shut at once, each reopened after 60-150 s
Every change goes to OUT/dynamic.jsonl with the sim time and the robot's true pose. Ctrl-C (or SIGTERM) opens every door
it shut and takes its things away.

  python3 dynamic.py OUT [--port 9513] [--people 2] [--thing-every 45] [--door-every 70] [--seed 0]   (WSL or Windows)
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import signal
import socket
import sys
import time
from pathlib import Path

# the home's inner hinged doors (simulation/v11 sil/home.py DOORS: hinge x, y); the den's four stay shut (off limits), the
# outside doors and the closets as the world sets them
INNER = {"bathroom 2": (-7.225, 7.321), "bedroom 2": (-5.396, 2.19), "pantry": (7.71, -0.287),
         "laundry": (-6.438, -0.734), "bathroom 3": (6.314, -1.339), "bathroom 1": (-6.412, -2.965),
         "bedroom 1": (-5.372, -5.48)}


def ask(port: int, req: dict, host: str = "127.0.0.1") -> dict:
    with socket.create_connection((host, port), timeout=10.0) as s:
        s.sendall((json.dumps(req) + "\n").encode())
        return json.loads(s.makefile().readline())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("out")
    ap.add_argument("--port", type=int, default=int(os.environ.get("OMNI_CONTROL_PORT", 9873)))
    ap.add_argument("--people", type=int, default=2)
    ap.add_argument("--thing-every", type=float, default=45.0)
    ap.add_argument("--things-max", type=int, default=3)
    ap.add_argument("--door-every", type=float, default=70.0)
    ap.add_argument("--doors-max", type=int, default=2)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-doors", action="store_true")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    log = open(out / "dynamic.jsonl", "a")
    rng = random.Random(a.seed)
    stop = {"now": False}
    signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))

    def note(event, **kw):
        rec = dict(event=event, wall=round(time.time(), 1), **kw)
        log.write(json.dumps(rec) + "\n")
        log.flush()
        print(json.dumps(rec), flush=True)

    while True:                                   # the stack may still be starting
        try:
            sc = ask(a.port, {"scene": 1})
            if sc.get("ok"):
                break
        except OSError:
            pass
        time.sleep(2.0)
    if a.people:
        note("people", reply=ask(a.port, {"people": a.people}).get("message"))
    things = []                                   # [(obj, xy, t)]
    shut = {}                                     # door -> sim time to reopen
    t0 = float(sc["t"])
    next_thing = t0 + a.thing_every * rng.uniform(0.5, 1.5)
    next_door = t0 + a.door_every * rng.uniform(0.5, 1.5)
    n_scatter = 0
    def step(sc):
        nonlocal next_door, next_thing, n_scatter
        t = float(sc["t"])
        rx, ry, _ = sc["robot"]
        near = lambda xy, r: math.hypot(xy[0] - rx, xy[1] - ry) < r      # noqa: E731
        # doors due to reopen
        for d, t_open in list(shut.items()):
            if t >= t_open and not near(INNER[d], 1.8):
                ask(a.port, {"doors": {d: 1.0}})
                del shut[d]
                note("door_open", door=d, t=t, robot=sc["robot"])
        if not a.no_doors and t >= next_door:
            next_door = t + a.door_every * rng.uniform(0.5, 1.5)
            cands = [d for d in INNER if d not in shut and not near(INNER[d], 1.8)]
            if len(shut) < a.doors_max and cands:
                d = rng.choice(cands)
                ask(a.port, {"doors": {d: 0.0}})
                shut[d] = t + rng.uniform(60.0, 150.0)
                note("door_shut", door=d, t=t, robot=sc["robot"], until=round(shut[d], 1))
        if t >= next_thing:
            next_thing = t + a.thing_every * rng.uniform(0.5, 1.5)
            if len(things) < a.things_max:
                n_scatter += 1
                rep = ask(a.port, {"scatter": {"n": 1, "seed": a.seed * 1000 + n_scatter, "away": 1.5}})
                for rec in rep.get("placed", []):
                    things.append((rec["obj"], rec["xy"], t))
                    note("thing_put", robot=sc["robot"], **rec)
                if not rep.get("placed"):
                    note("thing_failed", t=t, message=rep.get("message"))
            else:
                k, xy, _ = things[0]
                if not near(xy, 1.2):
                    ask(a.port, {"undrop": k})
                    things.pop(0)
                    note("thing_taken", t=t, obj=k, xy=xy, robot=sc["robot"])

    try:
        while not stop["now"]:
            time.sleep(1.0)
            try:
                sc = ask(a.port, {"scene": 1})
                if not sc.get("ok"):
                    raise OSError(sc.get("message"))
            except (OSError, ValueError) as e:
                note("error", message=str(e))
                time.sleep(5.0)
                continue
            try:
                step(sc)
            except Exception as e:                # one failed change never ends the dynamic house
                note("error", message=f"{type(e).__name__}: {e}")
    except KeyboardInterrupt:
        pass
    finally:
        for d in list(shut):
            try:
                ask(a.port, {"doors": {d: 1.0}})
                note("door_open", door=d, final=True)
            except OSError:
                pass
        for k, xy, _ in things:
            try:
                ask(a.port, {"undrop": k})
            except OSError:
                pass
        note("end")


if __name__ == "__main__":
    sys.exit(main())
