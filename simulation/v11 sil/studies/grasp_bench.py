"""The grasp planner against the box grasp (design.md 11; Dec 9): the same things, the same places, picked by the
robot's own tidy (sil_pick.SilPick: the C++ firmware and arm driver, the D435's depth, the wrist camera) with
PickParams.planner on (omni_arm/grasp.py: the grasp from the close look's own points) and off (the box grasp: fingers
down across the footprint's short side, as before Dec 9).

Each case: one thing 0.9 m ahead of the robot (y within 10 cm, any heading), alone or with a 40 mm cube 12-25 mm beside
it (either side); the robot drives up, looks, creeps in and picks (max_objects: every thing there), its retries as the
task makes them. The arm's links touch the things here (SilPick arm_touch: in the sim only the finger pads did, so a
palm on a mug's rim or a wrist on a neighbour went unseen), both ways alike. Scored on the truth: the thing in the bin,
how many grasps it took (first try or not), the time, the neighbour knocked (moved more than 2 cm before its own pick).

  python studies/grasp_bench.py                    11 things x {alone, beside} x 3 seeds x {box, planner} (~15 min)
  python studies/grasp_bench.py --things ell,mug --seeds 2
Writes results/grasp_bench.json and grasp_bench.md.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import RESULTS, pool, retried, save  # noqa: E402

THINGS = ("cube30", "cube40", "brick", "crayon", "marker", "ball40", "cap", "block", "ell", "mug", "hammer")
NEIGHBOUR = "cube40"


def case(thing: str, beside: bool, seed: int):
    """[(name, x, y, yaw deg)] in the robot's frame at the start: the thing first."""
    rng = np.random.default_rng(1000 * seed + 7 * THINGS.index(thing) + (1 if beside else 0))
    x, y, yaw = 0.9, rng.uniform(-0.1, 0.1), rng.uniform(0, 180)
    out = [(thing, x, y, yaw)]
    if beside:
        # beside it, across the robot's view: the gap between the thing's footprint box and the cube's 12-25 mm
        import arm_objects
        kind, size, *_ = arm_objects.CATALOG[thing]
        L, W = size[0], (size[1] if kind != "sphere" else size[0])
        half = 0.5 * (abs(math.cos(math.radians(yaw))) * W + abs(math.sin(math.radians(yaw))) * L)   # its half extent in y
        gap = rng.uniform(0.012, 0.025)
        side = 1.0 if rng.random() < 0.5 else -1.0
        out.append((NEIGHBOUR, x + rng.uniform(-0.01, 0.01), y + side * (half + gap + 0.02), rng.uniform(-8, 8)))
    return out


def one(args):
    r = retried(_one, args)
    if "error" in r:
        thing, beside, seed, planner, t_max = args
        r.update(thing=thing, beside=beside, seed=seed, planner=planner, target_in_bin=False, grasps=0, t=0.0)
    return r


def _one(args):
    thing, beside, seed, planner, t_max = args
    import arm_objects
    from sil_pick import SilPick
    placed = case(thing, beside, seed)
    g = SilPick(placed=placed, seed=seed, depth_camera="d435", arm_touch=True)
    g.task.p.planner = planner
    g.task.p.max_objects = len(placed)
    start = arm_objects.positions(g.m, g.d).copy()
    knocked = [False] * len(placed)
    picked_t = [None] * len(placed)

    def watch():
        P = arm_objects.positions(g.m, g.d)
        for k in range(len(placed)):
            if picked_t[k] is None and P[k, 2] > 0.06:               # lifted: its own pick
                picked_t[k] = g.d.time
            if picked_t[k] is None and np.linalg.norm(P[k, :2] - start[k, :2]) > 0.02:
                knocked[k] = True
    try:
        g.task.start(g.d.time)
        n = 0
        while g.task.state != "DONE" and g.d.time < t_max:
            g.step()
            n += 1
            if n % 50 == 0:
                watch()
        s = g.summary()
    finally:
        g.cams.close()
    ib = g.in_bin()
    ev = [e[2] for e in s["events"]]
    # grasps the task made: its CLOSE steps (one per descent)
    closes = sum(1 for e in s["events"] if e[1] == "CLOSE")
    misses = sum(1 for e in ev if "missed" in e or "dropped" in e)
    planned = [e for e in ev if e.startswith("over object") and ":" in e]
    return dict(thing=thing, beside=beside, seed=seed, planner=planner, placed=placed,
                target_in_bin=bool(ib[0]), all_in_bin=bool(all(ib)), in_bin=[bool(b) for b in ib],
                closes=closes, misses=misses, neighbour_knocked=bool(beside and knocked[1] and not ib[1]),
                target_knocked=bool(knocked[0]), t=s["t"], wall=s["wall"], reason=s["reason"],
                task_picked=s["task_picked"], task_failed=s["task_failed"], task_skipped=s["task_skipped"],
                grasps_logged=planned[:4], events=s["events"][-30:])


def report(runs) -> str:
    def rate(rs, key):
        rs = [r for r in rs if "error" not in r]
        return (sum(bool(r[key]) for r in rs), len(rs))
    lines = ["# The grasp planner against the box grasp (sim, Dec 9)", "",
             "studies/grasp_bench.py: the robot's tidy in the v11 sim (D435, wrist camera, arm links touching the "
             "things), each thing 0.9 m ahead, alone or with a 40 mm cube 12-25 mm beside it. Target: the thing in the "
             "bin; first try: picked with one grasp; knocked: the neighbour moved > 2 cm before its own pick and ended "
             "outside the bin.", ""]
    for beside in (False, True):
        lines += [f"## {'Beside a cube' if beside else 'Alone'}", "",
                  "| thing | box: in bin | planner: in bin | box: grasps | planner: grasps |" + (
                      " box: knocked | planner: knocked |" if beside else ""),
                  "|---|---|---|---|---|" + ("---|---|" if beside else "")]
        for th in THINGS:
            row = [th]
            cells = {}
            for planner in (False, True):
                rs = [r for r in runs if r["thing"] == th and r["beside"] == beside and r["planner"] == planner]
                if not rs:
                    cells[planner] = None
                    continue
                a, n = rate(rs, "target_in_bin")
                g = np.mean([r.get("closes", 0) for r in rs])
                k = sum(r.get("neighbour_knocked", False) for r in rs)
                cells[planner] = (f"{a}/{n}", f"{g:.1f}", f"{k}/{n}")
            if not any(cells.values()):
                continue
            row += [cells[False][0] if cells[False] else "-", cells[True][0] if cells[True] else "-",
                    cells[False][1] if cells[False] else "-", cells[True][1] if cells[True] else "-"]
            if beside:
                row += [cells[False][2] if cells[False] else "-", cells[True][2] if cells[True] else "-"]
            lines.append("| " + " | ".join(row) + " |")
        lines.append("")
    tot = {}
    for planner in (False, True):
        rs = [r for r in runs if r["planner"] == planner and "error" not in r]
        if rs:
            a, n = rate(rs, "target_in_bin")
            first = sum(1 for r in rs if r["target_in_bin"] and r.get("closes", 0) <= (2 if r["beside"] else 1))
            tot[planner] = (a, n, first, np.mean([r["t"] for r in rs]))
    def drops(rs):
        # the task picked every thing (it opened over the bin) inside the time, yet the target is not in the bin: it
        # missed or bounced out of the bin, the bin's matter (design.md 7), not the grasp's
        return [r for r in rs if not r["target_in_bin"] and r.get("task_picked", 0) >= len(r.get("in_bin", [0]))
                and r.get("t", 0) < r.get("t_max", 200.0) - 1]
    lines += ["## Totals", "", "Out of the bin: *beside the bin* the task opened over the bin with it, but it ended "
              "outside; *grasp* the grasp or the search failed.", "",
              "| | in bin | out: beside the bin | out: grasp | time (s, mean) |", "|---|---|---|---|---|"]
    for planner, (a, n, first, t) in tot.items():
        rs = [r for r in runs if r["planner"] == planner and "error" not in r]
        b = len(drops(rs))
        lines.append(f"| {'planner' if planner else 'box'} | {a}/{n} ({100 * a / n:.0f}%) | {b} | {n - a - b} | "
                     f"{t:.0f} |")
    errs = [r for r in runs if "error" in r]
    if errs:
        lines += ["", f"{len(errs)} runs failed in the sim itself: " + "; ".join(sorted({r['error'][:80] for r in errs}))]
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--things", default=",".join(THINGS))
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--t-max", type=float, default=200.0)
    ap.add_argument("--workers", type=int, default=0, help="0: all cores but one")
    ap.add_argument("--only", choices=("box", "planner"), default=None)
    ap.add_argument("--report", action="store_true", help="only redraw grasp_bench.md from grasp_bench.json")
    a = ap.parse_args()
    if a.report:
        import json
        runs = json.loads((RESULTS / "grasp_bench.json").read_text(encoding="utf-8"))
        runs = runs.get("runs", runs) if isinstance(runs, dict) else runs
        md = report(runs)
        (RESULTS / "grasp_bench.md").write_text(md, encoding="utf-8")
        print(md)
        return
    things = [t for t in a.things.split(",") if t]
    methods = (False, True) if a.only is None else ((a.only == "planner"),)
    jobs = [(th, beside, s, planner, a.t_max) for th in things for beside in (False, True) for s in range(a.seeds)
            for planner in methods]
    workers = a.workers or max(1, (os.cpu_count() or 2) - 1)
    runs = []
    with pool(workers) as ex:
        for k, r in enumerate(ex.map(one, jobs)):
            runs.append(r)
            tag = "planner" if r["planner"] else "box"
            print(f"[{k + 1}/{len(jobs)}] {r['thing']:7s} {'beside' if r['beside'] else 'alone ':6s} s{r['seed']} "
                  f"{tag:7s} target {'IN ' if r.get('target_in_bin') else 'out'} grasps {r.get('closes', '-')} "
                  f"t {r.get('t', 0):.0f}" + (f" ERROR {r['error'][:60]}" if "error" in r else ""), flush=True)
    save("grasp_bench", runs)
    md = report(runs)
    (RESULTS / "grasp_bench.md").write_text(md, encoding="utf-8")
    print(md)


if __name__ == "__main__":
    main()
