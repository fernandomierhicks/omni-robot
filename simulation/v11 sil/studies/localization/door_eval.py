"""omni_slam.doors replayed on a run's scans (scans.npz) against the doors' true states.

  python door_eval.py RUN [--doors "bedroom_1=0,laundry=0.4"] [--places home] [--believed]

The truth: home.doors() with the den shut (as run_stack.sh) and --doors over it. Each scan is placed at the true pose
(or the believed one, --believed) and fed to a DoorTracker; prints each door's final belief, its truth and the looks.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(REPO / "ros" / "src" / "omni_slam"))
sys.path.insert(0, str(HERE.parents[1]))
from omni_slam.doors import DoorTracker, doors_from_places, scan_points  # noqa: E402

RUNS = Path("C:/Users/ferna/localization_runs")


def truth(spec: str) -> dict:
    import home
    from types import SimpleNamespace
    over = [("den 1", 0.0), ("den 2", 0.0), ("den 3", 0.0), ("den 4", 0.0)]
    for part in filter(None, (t.strip() for t in spec.split(","))):
        k, v = part.rsplit("=", 1)
        over.append((k.replace("_", " "), float(v)))
    return {name: frac for name, _, _, _, _, frac, _ in home.doors(SimpleNamespace(home_doors=tuple(over)))}


def cls(f):
    return "shut" if f < 0.12 else "open" if f > 0.7 else "ajar"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--doors", default="")
    ap.add_argument("--places", default="home")
    ap.add_argument("--believed", action="store_true")
    a = ap.parse_args()
    d = Path(a.run) if Path(a.run).exists() else RUNS / a.run
    z = np.load(d / "scans.npz")
    doors = doors_from_places(json.loads((REPO / "ros" / "maps" / f"{a.places}.places.json").read_text()))
    trk = DoorTracker(doors, 6.0)
    poses = z["mpose"] if a.believed else z["tpose"]
    for t, rg, p in zip(z["t"], z["ranges"], poses):
        o, ends = scan_points(p, tuple(z["laser"]), rg, float(z["angle_min"]), float(z["angle_increment"]))
        trk.update(o, ends, float(t))
    tr = truth(a.doors)
    ok = seen = 0
    for k, s in trk.states().items():
        want = cls(tr[k])
        mark = "" if s["state"] == "unknown" else ("ok" if s["state"] == want else "WRONG")
        if s["state"] != "unknown":
            seen += 1
            ok += mark == "ok"
        print(f"{k:22s} {s['state']:8s} open {s['open']!s:5s} conf {s['confidence']:.2f} looks {s['looks']:4d}   "
              f"truth {want} ({tr[k]:.2f}) {mark}")
    print(f"{d.name}: {ok}/{seen} seen doors right ({'believed' if a.believed else 'true'} poses)")


if __name__ == "__main__":
    main()
