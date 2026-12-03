"""Fit v12's unknown physics to a flight recording: a grid of replay.py runs in parallel, scored against the real robot.

  python fit.py DIR [--t0 S --t1 S] [--workers N] [--grid NAME]     -> fit_runs/<grid>.json, prints the ranking
  python fit.py DIR --choose RUN.json                                  writes fit_result.json (asbuilt.FIT reads it)
"""

from __future__ import annotations

import argparse
import itertools
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import replay as R  # noqa: E402

GRIDS = {
    # round 1: the floor's grip, the tread's stiffness and damping, the rollers' bearing drag
    "r1": dict(wheel_mu=[0.45, 0.6, 0.75], tread_hz=[15.0, 22.0, 30.0], tread_zeta=[0.1, 0.3],
               roller_friction_torque=[0.004, 0.03]),
    # round 2 (r1: mu 0.45 at the grid's edge, a little under the real grip; vibration 2.5-3x low whatever the tread,
    # so the excitation is missing): grip just above, softer treads, and coarser roller hulls (v11: 14 flats around
    # "hammered the floor") standing in for the printed rollers' roughness and the rows' handover gaps
    "r2": dict(wheel_mu=[0.5, 0.55], tread_hz=[15.0, 20.0], tread_zeta=[0.05, 0.1],
               roller_mesh=[(13, 64), (9, 20), (9, 14)]),
}


def one(args):
    d, t0, t1, ov = args
    rec = R.real_data(Path(d), t0, t1)
    real = R.metrics(rec)
    sim = R.metrics(R.simulate(rec, ov))
    return dict(overrides=ov, real=real, sim=sim, score=R.score(real, sim))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--t0", type=float)
    ap.add_argument("--t1", type=float)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--grid", default="r1")
    ap.add_argument("--choose")
    a = ap.parse_args()
    if a.choose:
        res = json.loads(Path(a.choose).read_text())
        best = min(res["runs"], key=lambda r: r["score"])
        (HERE / "fit_result.json").write_text(json.dumps(dict(chosen=best["overrides"], score=best["score"],
                                                              recording=res["recording"], grid=res["grid"]), indent=1))
        print("chosen", best["overrides"], best["score"])
        return
    g = GRIDS[a.grid]
    keys = list(g)
    combos = [dict(zip(keys, v)) for v in itertools.product(*(g[k] for k in keys))]
    t = time.time()
    runs = []
    with ProcessPoolExecutor(a.workers) as ex:
        futs = [ex.submit(one, (a.dir, a.t0, a.t1, c)) for c in combos]
        for f in as_completed(futs):
            r = f.result()
            runs.append(r)
            print(f"{len(runs)}/{len(combos)} {r['overrides']} score {r['score']:.3f} ({time.time() - t:.0f} s)", flush=True)
    out = HERE / "fit_runs"
    out.mkdir(exist_ok=True)
    path = out / f"{a.grid}.json"
    path.write_text(json.dumps(dict(recording=a.dir, grid=a.grid, window=[a.t0, a.t1], runs=runs), indent=1))
    runs.sort(key=lambda r: r["score"])
    for r in runs[:5]:
        print(f"\nscore {r['score']:.3f} {r['overrides']}\n{R.compare(r['real'], r['sim'])}")
    print(f"-> {path}")


if __name__ == "__main__":
    main()
