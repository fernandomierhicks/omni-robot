"""Where the arm can pick a thing up off the floor without the base moving (Dec 14, Fernando: "show arm workspace or
reach on the 3d model close to where we think the floor would be ... a blue translucent volume ... combine it with what
the realsense can actually see": the page draws reach AND the depth camera's view, web/js/armreach.js).

The reach is the pick's own test (pick.TidyTask._reachable: a clear hover and a straight way down from the stowed arm,
then the grasp planner's tilted grips past it) for a cube of SIZE on the floor, scanned row by row across the robot:
a coarse scan along x finds each reachable run, bisection finds its ends. ~47 ms a test on the PC (114 with the
planner), so it is worked out offline, not on the robot:

    python -m omni_arm.reach_map [config name, default d435]      (from ros/src/omni_arm, the sim venv)

which writes config/robot_arm_<name>_reach.json next to the arm's config, keyed by the config's sha256: load() gives
None when the config has changed since (test_reach_map.py checks it; rerun after robot_export.py). What the camera
sees is not here: the page works it out from the live scene's calibrated camera (else the config's, in this file)."""

from __future__ import annotations

import hashlib
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

SIZE = 0.03                      # m: the cube the reach is for (a small toy)
Y_STEP = 0.02                    # m: between rows
X_COARSE = 0.02                  # m: the scan along a row
X_FINE = 0.0025                  # m: each run's ends to this
X_RANGE = (0.08, 0.66)           # m ahead of base_link
Y_RANGE = (-0.40, 0.40)


def reach_path(config: Path) -> Path:
    return config.with_name(config.stem + "_reach.json")


def config_key(config: Path) -> str:
    return hashlib.sha256(Path(config).read_bytes()).hexdigest()[:16]


def _runs(ok, xs) -> list[tuple[int, int]]:
    """Index runs [i, j] where ok(xs[k]) holds."""
    out, start = [], None
    for i, x in enumerate(xs):
        if ok(x):
            start = i if start is None else start
        elif start is not None:
            out.append((start, i - 1))
            start = None
    if start is not None:
        out.append((start, len(xs) - 1))
    return out


def _edge(ok, inside: float, outside: float) -> float:
    """Bisect between a reachable x and an unreachable one: the last reachable x, to X_FINE."""
    while abs(outside - inside) > X_FINE:
        mid = 0.5 * (inside + outside)
        if ok(mid):
            inside = mid
        else:
            outside = mid
    return inside


def footprint(cfg) -> float:
    """m: the robot's outline (the bumper ring's outside, else the widest cylinder keep-out): nothing on the floor
    inside it. The pick's own test doesn't know (it reaches down beside the deck, x 0.10 at y 0.18)."""
    rings = [k["r1"] for k in cfg.keep_out if k.get("kind") == "ring"]
    cyls = [k["r"] for k in cfg.keep_out if k.get("kind") == "cylinder"]
    return max(rings or cyls or [0.0])


def _outside(runs: list, y: float, rmin: float) -> list:
    """Runs of x clipped to where a cube's middle is outside rmin."""
    if abs(y) >= rmin:
        return runs
    x0 = math.sqrt(rmin * rmin - y * y)
    return [[max(a, round(x0, 4)), b] for a, b in runs if b > x0]


def compute(name: str = "d435", log=print) -> dict:
    from omni_arm import floor_vision as fv
    from omni_arm.kinematics import ArmConfig, ArmKinematics, config_path
    from omni_arm.pick import TidyTask

    path = config_path(name)
    kin = ArmKinematics(ArmConfig(path))
    task = TidyTask(kin)
    q = task.poses["stow"]
    rmin = footprint(kin.cfg) + SIZE / 2
    rows = []
    t0 = time.perf_counter()
    n = 0
    for y in np.arange(Y_RANGE[0], Y_RANGE[1] + 1e-9, Y_STEP):
        y = round(float(y), 3)

        def ok(x, y=y):
            nonlocal n
            n += 1
            return task._reachable((0.0, 0.0, 0.0), fv.Detection(float(x), y, SIZE, SIZE, SIZE, 0.0, 100), q)

        xs = [round(float(x), 4) for x in np.arange(X_RANGE[0], X_RANGE[1] + 1e-9, X_COARSE)]
        runs = []
        for i, j in _runs(ok, xs):
            lo = xs[i] if i == 0 else _edge(ok, xs[i], xs[i - 1])
            hi = xs[j] if j == len(xs) - 1 else _edge(ok, xs[j], xs[j + 1])
            runs.append([round(lo, 4), round(hi, 4)])
        runs = _outside(runs, y, rmin)
        if runs:
            rows.append(dict(y=y, x=runs))
        log(f"y {y:+.2f}: {runs or 'none'}")
    cam = kin.cfg.cameras[0]
    return dict(key=config_key(path), config=path.name, size=SIZE, y_step=Y_STEP, footprint=round(rmin, 4), rows=rows,
                camera={k: cam[k] for k in ("pos", "R", "fovy_deg", "width", "height", "min_z") if k in cam},
                how="pick.TidyTask._reachable from the stowed arm (hover, straight down; the planner's tilted grips "
                    "past it), a cube of `size` on the floor; rows across the robot (base_link y), runs of x",
                made=time.strftime("%Y-%m-%d"), tests=n, seconds=round(time.perf_counter() - t0, 1))


def load(config: Path) -> dict | None:
    """The reach map for this arm config, or None (none made, or the config changed since: rerun this module)."""
    p = reach_path(Path(config))
    if not p.exists():
        return None
    try:
        r = json.loads(p.read_text())
    except ValueError:
        return None
    return r if r.get("key") == config_key(Path(config)) else None


def main(argv: list[str]) -> int:
    from omni_arm.kinematics import config_path

    name = argv[1] if len(argv) > 1 else "d435"
    r = compute(name)
    out = reach_path(config_path(name))
    out.write_text(json.dumps(r, indent=1) + "\n")
    area = sum(Y_STEP * (b - a) for row in r["rows"] for a, b in row["x"])
    print(f"{out}: {len(r['rows'])} rows, {1e4 * area:.0f} cm2, {r['tests']} tests in {r['seconds']} s")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
