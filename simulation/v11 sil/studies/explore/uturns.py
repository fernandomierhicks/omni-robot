"""Where a run's U-turns (goals.reversals: the way of travel turning > 135 deg within ~1 m) come from: at each, a new goal
within 2 s before it, split by where the robot was then: at the goal it had (within 1.2 m: a dead end, turning back
after reaching it) or short of it (it gave its goal up mid-way for one behind: the avoidable kind); a back-out or creep
(the console's task), the drive home, or none of these (Nav2's route or the follower's line doubling back by itself). python uturns.py RUN_DIR ... [-v]"""
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from goals import room  # noqa: E402

verbose = "-v" in sys.argv
for d in [a for a in sys.argv[1:] if a != "-v"]:
    R = Path(d)
    rows = [r for r in csv.DictReader(open(R / "log.csv", encoding="utf-8")) if r["mission"] == "EXPLORE"]
    t = np.array([float(r["t"]) for r in rows])
    xy = np.array([[float(r["tx"]), float(r["ty"])] for r in rows])
    task = [r["task"] for r in rows]
    lines = json.load(open(R / "lines.json"))
    goals, last = [], None                                   # (t, goal) whenever the line's end moved > 0.3 m
    for L in lines:
        g = L["pts"][-1]
        if last is None or np.hypot(g[0] - last[0], g[1] - last[1]) > 0.3:
            goals.append((L["t"], g))
            last = g
    gt = np.array([g[0] for g in goals])
    mxy = np.array([[float(r["mx"]), float(r["my"])] for r in rows])
    seg = np.hypot(*np.diff(xy, axis=0).T)
    s = np.r_[0.0, np.cumsum(seg)]
    q = np.arange(0.0, s[-1], 0.25)
    tq = np.interp(q, s, t)
    p = np.c_[np.interp(q, s, xy[:, 0]), np.interp(q, s, xy[:, 1])]
    k = 2
    a = p[k:-k] - p[:-2 * k]
    b = p[2 * k:] - p[k:-k]
    cos = np.sum(a * b, axis=1) / np.maximum(np.hypot(*a.T) * np.hypot(*b.T), 1e-9)
    hit = cos < np.cos(np.radians(135.0))
    starts = np.nonzero(hit & ~np.r_[False, hit[:-1]])[0]
    kinds = {}
    for i in starts:
        tu = tq[i + k]
        j = min(np.searchsorted(t, tu), len(t) - 1)
        tk = " ".join(task[max(0, j - 40):j + 20])
        if "backing out" in tk or "Creep" in tk or "creep" in tk:
            why = "back-out / creep"
        elif "driving back" in task[j]:
            why = "drive home"
        elif len(gt) and np.any((gt <= tu + 0.5) & (gt >= tu - 2.0)):
            n = int(np.nonzero((gt <= tu + 0.5) & (gt >= tu - 2.0))[0][-1])
            prev = goals[n - 1][1] if n > 0 else None
            jn = min(np.searchsorted(t, gt[n]), len(t) - 1)
            at = prev is not None and np.hypot(mxy[jn][0] - prev[0], mxy[jn][1] - prev[1]) < 1.2
            why = "dead end (at its goal)" if at else "gave its goal up for one behind"
        else:
            why = "route / line (no new goal)"
        kinds[why] = kinds.get(why, 0) + 1
        if verbose:
            print(f"   {tu:6.1f} s at ({p[i + k][0]:5.1f},{p[i + k][1]:5.1f}) {room(p[i + k]):14s} {why}")
    print(f"{R.name}: {len(starts)} U-turns: " + ", ".join(f"{v} {k_}" for k_, v in sorted(kinds.items(), key=lambda z: -z[1])))
