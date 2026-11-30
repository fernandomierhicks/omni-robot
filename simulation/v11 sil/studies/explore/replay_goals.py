"""Replay an Explore run's goals on the maps it planned on (a run logged by follow_log.py with maps/): for each goal the
map just before it, the reached / skipped lists rebuilt from the goals and the console's events, and
explore.frontier_goal run again. Prints, per goal, whether the replay picks the same goal (the reconstruction holds),
and at every goal that leaves a room, the frontier clusters left in that room and why each wasn't picked: masked by a
reached spot (reached_r) or a skipped one (blacklist_r), no reachable floor near it, too small, or just costlier.
python replay_goals.py RUN_DIR [--set NAME=VALUE ...] [--all]"""
import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
from matplotlib.path import Path as MPath
from scipy import ndimage

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "ros/src/omni_console"))
import omni_console.explore as ex  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("run")
ap.add_argument("--set", action="append", default=[])
ap.add_argument("--all", action="store_true", help="print every goal, not only room departures and mismatches")
ap.add_argument("--old", action="store_true", help="the rule before Nov 28: a goal handed off short counts reached "
                "(runs to fx2); default: passed (frontier_goal's passed, PASSED_R)")
a = ap.parse_args()
R = Path(a.run)
params = ex.ExploreParams()
for kv in a.set:
    k, v = kv.split("=")
    setattr(params if hasattr(params, k) else ex, k, float(v))

rooms = json.load(open(ROOT / "ros/maps/home.places.json"))["rooms"]
polys = {k: MPath(np.array(v)) for k, v in rooms.items()}


def room(p):
    for k, P in polys.items():
        if P.contains_point(p):
            return k
    return "-"


_rd = {}


def reach_dist(g, robot):
    """cells to the reachable goal floor, as frontier_goal computes it (the robot's and the start's components)."""
    key = (id(g.data), robot[:2])
    if key in _rd:
        return _rd[key]
    d = g.data
    occ = d >= ex.OCC_MIN
    free = (d >= 0) & (d <= ex.FREE_MAX)
    wall = ndimage.distance_transform_edt(~occ) * g.res
    passable = free & (wall >= min(params.pass_clearance, params.clearance))
    safe = free & (wall >= params.clearance)
    lab, _ = ndimage.label(passable, structure=ex.EIGHT)
    rr, rc = g.cell(*robot[:2])
    ids = ex._near_labels(g, free, passable, lab, rr, rc, params.near)
    sr, sc = g.cell(*start[:2])
    ids += ex._near_labels(g, free, passable, lab, sr, sc, params.near)
    reach = np.isin(lab, ids) & safe
    _rd.clear()
    _rd[key] = ndimage.distance_transform_edt(~reach) if reach.any() else np.full(d.shape, np.inf)
    return _rd[key]


rows = [r for r in csv.DictReader(open(R / "log.csv", encoding="utf-8")) if r["mission"] == "EXPLORE"]
t = np.array([float(r["t"]) for r in rows])
mxy = np.array([[float(r["mx"]), float(r["my"]), float(r["myaw"])] for r in rows])
off = np.array([[float(r["tx"]) - float(r["mx"]), float(r["ty"]) - float(r["my"])] for r in rows])
maps = sorted((R / "maps").glob("*.npz"))
mt = np.array([float(np.load(m)["t"]) for m in maps])
lines = json.load(open(R / "lines.json"))
goals = []
for L in lines:
    g = L["pts"][-1]
    if goals and math.dist(g, goals[-1][1]) < 0.3:
        continue
    goals.append((L["t"], g))
evs = [json.loads(l) for l in open(R / "console_events.jsonl")] if (R / "console_events.jsonl").exists() else []
skips = [(e["t"], tuple(float(v) for v in m.groups())) for e in evs
         for m in [re.search(r"Skipping an opening at \(([-\d.]+), ([-\d.]+)\)", e["ev"].get("text", ""))] if m]
second = [e["t"] for e in evs if "skipped openings once more" in e["ev"].get("text", "")]
_f = int(np.argmax(np.isfinite(mxy[:, 0])))                         # Explore's start: its first map pose
start = (float(mxy[_f][0]), float(mxy[_f][1]), 0.0)
arrived = []
for q, (tq, gq) in enumerate(goals):
    t1 = goals[q + 1][0] if q + 1 < len(goals) else t[-1]
    i1 = min(np.searchsorted(t, t1), len(t) - 1)
    arrived.append(math.dist(mxy[i1][:2], gq) < 0.5)
print(f"{len(goals)} goals, {sum(arrived)} arrived (within 0.5 m), {len(maps)} maps, {len(skips)} skips, second pass at {second}")
match, n_dep = 0, 0
causes = {}
for k, (tg, g) in enumerate(goals):
    if k == len(goals) - 1 and math.dist(g, start[:2]) < 0.5:
        break                                                         # the drive home
    j = np.searchsorted(mt, tg) - 1
    if j < 0:
        continue
    z = np.load(maps[j])
    grid = ex.Grid(z["data"], float(z["res"]), float(z["ox"]), float(z["oy"]))
    i = min(np.searchsorted(t, tg), len(t) - 1)
    robot = tuple(mxy[i])
    sec = [s for s in second if s <= tg]
    t_bl = sec[-1] if sec else -1
    blacklist = [p for ts, p in skips if t_bl < ts <= tg]
    skipped = {p for _, p in skips}
    done = [q for q in range(k) if not any(math.dist(goals[q][1], s) < 0.05 for s in skipped)]
    reached = [tuple(goals[q][1]) for q in done if a.old or arrived[q]]
    passed = [] if a.old else [tuple(goals[q][1]) for q in done if not arrived[q]]
    pick, info = ex.frontier_goal(grid, robot, start, params, blacklist, reached, passed)
    same = pick is not None and math.hypot(pick[0] - g[0], pick[1] - g[1]) < 0.5
    match += same
    o = off[i]
    r_new = room((g[0] + o[0], g[1] + o[1]))
    r_old = room((goals[k - 1][1][0] + o[0], goals[k - 1][1][1] + o[1])) if k else "-"
    leaving = k > 0 and r_new != r_old and r_old != "-"
    if not (a.all or leaving or not same):
        continue
    ps = f"({pick[0]:.1f},{pick[1]:.1f}) {room((pick[0] + off[i][0], pick[1] + off[i][1]))}" if pick else "none"
    print(f"{tg:6.1f} goal ({g[0]:5.1f},{g[1]:5.1f}) {r_new:14s} replay {ps:13s} {'same' if same else 'DIFF'}"
          + (f"  leaves {r_old}" if leaving else ""))
    if not leaving:
        continue
    n_dep += 1
    # the frontier clusters left in the room being left, and why each was passed over
    d = grid.data
    free = (d >= 0) & (d <= ex.FREE_MAX)
    front = free & ndimage.binary_dilation(d < 0, structure=ndimage.generate_binary_structure(2, 1))
    fl, nf = ndimage.label(front, structure=ex.EIGHT)
    for c in range(1, nf + 1):
        cells = np.argwhere(fl == c)
        size = len(cells) * grid.res
        cy, cx = cells.mean(0)
        x, y = grid.xy(int(cy), int(cx))
        if room((x + o[0], y + o[1])) != r_old:
            continue
        pts = np.c_[grid.ox + (cells[:, 1] + 0.5) * grid.res, grid.oy + (cells[:, 0] + 0.5) * grid.res]
        masked = np.zeros(len(pts), bool)
        for b in passed:
            masked |= np.hypot(pts[:, 0] - b[0], pts[:, 1] - b[1]) < ex.PASSED_R
        for b in reached:
            masked |= np.hypot(pts[:, 0] - b[0], pts[:, 1] - b[1]) < params.reached_r
        black = np.zeros(len(pts), bool)
        for b in blacklist:
            black |= np.hypot(pts[:, 0] - b[0], pts[:, 1] - b[1]) < params.blacklist_r + params.max_reach
        by_arr = np.zeros(len(pts), bool)
        for q in range(k):
            if arrived[q] and tuple(goals[q][1]) in set(reached) and q < k:
                by_arr |= np.hypot(pts[:, 0] - goals[q][1][0], pts[:, 1] - goals[q][1][1]) < params.reached_r
        if size < params.min_frontier:
            why = "small"
        elif masked.all():
            why = "masked by reached" if by_arr.all() else "masked by a handed-off goal"
        elif (masked | black).all():
            why = "masked/skipped"
        else:
            rd = reach_dist(grid, robot)
            near = rd[cells[:, 0], cells[:, 1]] * grid.res <= params.max_reach
            if not near.any():
                why = "unreachable"
            elif (masked | black | ~near).all():
                why = "masked/unreachable"
            else:
                why = "costlier"
        causes[why] = causes.get(why, 0) + 1
        print(f"        left: {size:4.1f} m frontier at ({x:5.1f},{y:5.1f}) {math.hypot(x - robot[0], y - robot[1]):4.1f} m "
              f"away: {why} ({masked.mean():.0%} masked)")
print(f"replay picks the run's goal {match}/{len(goals) - 1}; {n_dep} room departures; frontiers left behind by cause: {causes}")
