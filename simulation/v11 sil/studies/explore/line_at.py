"""The follower's racing line rebuilt offline at a moment of an Explore run: the run's map as it was at time T (the final
SLAM map, ray-cast from the robot's trail up to T; unknown and walls are obstacles, as omni_follower_node's ClearGrid),
and omni_cpp's racing_line (test/core_check.cpp's "line" core, built on first use) on a plan. The plan: the line the run
logged nearest T (lines.json) with its jumps (steps over 0.25 m) taken out, densified to 5 cm like NavFn's.
Prints the line's time against the plan's, its largest step and sharpest turn, and whether it folded (the fallback).
Found ex12's folded line (Nov 28): python line_at.py RUN_DIR 56.8 [--pts "x y, x y, ..."]"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "ros/src/omni_cpp/test"))
from test_cores import run  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("run")
ap.add_argument("t", type=float)
ap.add_argument("--pts", default="", help="the plan's corners 'x y, x y, ...' instead of the logged line")
ap.add_argument("--v0", default="1.0 0.0", help="the robot's velocity (map frame)")
ap.add_argument("--cfg", default="cfg 1.5 2.5 2.0 2.5 0.30 1.2 0.24 0.15 400 100 0.5",
                help="core_check's line cfg: v_max a_acc a_brake a_lat clear_min max_shift guard_r guard_buffer budget "
                     "smooth guard_floor (Fast Explore's v_max 1.5)")
a = ap.parse_args()
R = Path(a.run)
m = np.load(R / "map.npy"); fi = json.load(open(R / "map_info.json")); res = fi["res"]
H, W = m.shape
wall = m >= 65
rows = [r for r in csv.DictReader(open(R / "log.csv", encoding="utf-8")) if float(r["t"]) <= a.t and r["mx"] != "nan"]
known = np.zeros(m.shape, bool)
ang = np.linspace(-math.pi, math.pi, 900, endpoint=False); steps = np.arange(0, 10, res * 0.5)
for r in rows[::10]:
    x, y = float(r["mx"]), float(r["my"])
    px = x + np.cos(ang)[:, None] * steps; py = y + np.sin(ang)[:, None] * steps
    c = np.clip(((px - fi["ox"]) / res).astype(int), 0, W - 1); rr = np.clip(((py - fi["oy"]) / res).astype(int), 0, H - 1)
    hit = wall[rr, c]; first = np.where(hit.any(1), hit.argmax(1), steps.size - 1)
    for k in range(len(ang)):
        known[rr[k, :first[k] + 1], c[k, :first[k] + 1]] = True
occ = wall | ~known | (m < 0)
if a.pts:
    corners = [tuple(float(v) for v in p.split()) for p in a.pts.split(",")]
else:
    lines = json.load(open(R / "lines.json"))
    ln = min(lines, key=lambda L: abs(L["t"] - a.t))
    print(f"the logged line at {ln['t']:.1f} s, {len(ln['pts'])} points")
    corners = [tuple(ln["pts"][0])]
    for p in ln["pts"][1:]:
        if math.dist(p, corners[-1]) <= 0.25:
            corners.append(tuple(p))
pts = []
for p, q in zip(corners, corners[1:]):
    n = max(1, int(math.dist(p, q) / 0.05))
    pts += [(p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n) for k in range(n)]
pts.append(corners[-1])
xs, ys = [p[0] for p in pts], [p[1] for p in pts]
x0, x1, y0, y1 = min(xs) - 2.5, max(xs) + 2.5, min(ys) - 2.5, max(ys) + 2.5
c0, c1 = max(0, int((x0 - fi["ox"]) / res)), min(W, int((x1 - fi["ox"]) / res))
r0, r1 = max(0, int((y0 - fi["oy"]) / res)), min(H, int((y1 - fi["oy"]) / res))
sub = occ[r0:r1, c0:c1]; ox, oy = fi["ox"] + c0 * res, fi["oy"] + r0 * res; h, w = sub.shape
out = run("line", [f"grid {w} {h} {res} {ox} {oy}", " ".join("1" if v else "0" for v in sub.ravel()), a.cfg,
                   "plan " + a.v0, " ".join(f"{x} {y}" for x, y in pts)])
head = out[0].split()
xy = np.array([float(v) for v in out[1].split()]).reshape(-1, 2)
d = np.diff(xy, axis=0); st = np.hypot(d[:, 0], d[:, 1])
cos = np.sum(d[:-1] * d[1:], axis=1) / np.maximum(st[:-1] * st[1:], 1e-9)
turn = float(np.degrees(np.arccos(np.clip(cos, -1, 1))).max()) if len(cos) else 0.0
print(f"line {float(head[0]):.2f} s (plan {float(head[1]):.2f} s), {head[2]} points, {head[3]} moves, folded "
      f"{int(float(head[4])) if len(head) > 4 else '?'}; largest step {st.max():.2f} m, sharpest turn {turn:.0f} deg")
print(" ".join("(%.2f,%.2f)" % tuple(p) for p in xy))
