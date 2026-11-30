"""Explore goal sequence from lines.json (a line's end = the goal): t, goal, its room, robot's room, time to the next
goal, how far the robot was from the goal when it changed. Then the goal revisits: goals sent into a room the goals had
already left (rooms of consecutive goals merged; the drive home and goals outside every room left out), the sharper
metric than room_visits.py's entries, which also count passing through. python goals.py RUN_DIR [-q]"""
import csv, json, sys
from pathlib import Path
import numpy as np
from matplotlib.path import Path as MPath

rooms = json.load(open(Path(__file__).resolve().parents[4] / "ros/maps/home.places.json"))["rooms"]
polys = {k: MPath(np.array(v)) for k, v in rooms.items()}


def room(p):
    hit = [k for k, P in polys.items() if P.contains_point(p)]
    return hit[0] if hit else "-"


def goal_revisits(goal_rooms: list) -> tuple[int, list]:
    """(revisits, merged room order) of a sequence of goal rooms ('-' skipped)."""
    seq = []
    for r in goal_rooms:
        if r == "-":
            continue
        if not seq or seq[-1] != r:
            seq.append(r)
    seen, rev = set(), 0
    for r in seq:
        rev += r in seen
        seen.add(r)
    return rev, seq


def reversals(xy, step: float = 0.25, span: float = 0.5, turn_deg: float = 135.0) -> int:
    """U-turns in a path (N x 2): the direction over span m before and after a point differing by more than turn_deg
    (the path resampled every step m; one U-turn counted once). The "go-backs" Fernando saw (Nov 28)."""
    xy = np.asarray(xy, float)
    if len(xy) < 2:
        return 0
    seg = np.hypot(*np.diff(xy, axis=0).T)
    s = np.r_[0.0, np.cumsum(seg)]
    if s[-1] < 4 * span:
        return 0
    q = np.arange(0.0, s[-1], step)
    p = np.c_[np.interp(q, s, xy[:, 0]), np.interp(q, s, xy[:, 1])]
    k = int(round(span / step))
    a = p[k:-k] - p[:-2 * k]
    b = p[2 * k:] - p[k:-k]
    cos = np.sum(a * b, axis=1) / np.maximum(np.hypot(*a.T) * np.hypot(*b.T), 1e-9)
    hit = cos < np.cos(np.radians(turn_deg))
    return int(np.sum(hit[1:] & ~hit[:-1]) + (1 if len(hit) and hit[0] else 0))


if __name__ == "__main__":
    d = sys.argv[1]
    quiet = "-q" in sys.argv
    rows = [r for r in csv.DictReader(open(d + "/log.csv", encoding="utf-8")) if r["mission"] == "EXPLORE"]
    t = np.array([float(r["t"]) for r in rows])
    xy = np.array([[float(r["tx"]), float(r["ty"])] for r in rows])
    mxy = np.array([[float(r["mx"]), float(r["my"])] for r in rows])
    lines = json.load(open(d + "/lines.json"))
    goals = []
    for L in lines:
        g = L["pts"][-1]
        if goals and np.hypot(g[0] - goals[-1][1][0], g[1] - goals[-1][1][1]) < 0.3:
            continue
        goals.append((L["t"], g))
    grooms = []
    # truth frame vs map frame: lines are in map; rooms in truth (=spawn) frame; offset via the log
    for k, (tg, g) in enumerate(goals):
        t1 = goals[k + 1][0] if k + 1 < len(goals) else t[-1]
        i0, i1 = np.searchsorted(t, tg), min(np.searchsorted(t, t1), len(t) - 1)
        off = xy[i0] - mxy[i0]                       # map -> truth shift (small)
        gt = np.array(g) + off
        seg = xy[i0:i1 + 1]
        path = float(np.sum(np.hypot(*np.diff(seg, axis=0).T))) if len(seg) > 1 else 0.0
        left = float(np.hypot(*(mxy[i1] - np.array(g))))
        home = k == len(goals) - 1 and np.hypot(*(gt - xy[0])) < 0.5
        if not home:
            grooms.append(room(gt))
        if not quiet:
            print(f"{tg:6.1f} {t1 - tg:5.1f}s {path:5.1f}m goal ({gt[0]:5.1f},{gt[1]:5.1f}) {room(gt):15s} from "
                  f"{room(xy[i0]):15s} end {left:4.1f}m short{'  (home)' if home else ''}")
    rev, seq = goal_revisits(grooms)
    print(f"== {d}: {len(grooms)} goals, goal revisits {rev}: {' > '.join(seq)}")
