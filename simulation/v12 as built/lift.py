"""Are the wheels leaving the floor? The fitted v12 replaying a recording, each wheel's normal force logged.

  python lift.py DIR [--set k=v ...] [--tag NAME]      -> lift_<tag>.json, printed

A wheel is "off" below OFF_N (its static share is ~14.7 N). The sim shakes less than the robot above 1 m/s (README), so
its lift is a lower bound there. It also says whether the real robot's current drop-outs can mark a lifted wheel: the
same statistic in the sim, against the sim's own contact force.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import replay as R  # noqa: E402

OFF_N = 2.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--tag", default="fitted")
    a = ap.parse_args()
    ov = {}
    for kv in a.set:
        k, v = kv.split("=")
        ov[k] = tuple(int(x) for x in v.split(",")) if "," in v else float(v)
    rec = R.real_data(Path(a.dir), None, None)
    sim = R.simulate(rec, ov)
    ts, W, I, N = sim["ts"], sim["W"], sim["I"], sim["N"]
    ok = np.ones(len(ts), bool)
    for g0, g1 in rec["gaps"]:
        ok &= ~((ts > g0 - 0.3) & (ts < g1 + 0.3))
    sp = np.hypot(*(R.J_PINV @ W.T)[:2])
    static = float(np.median(N[(sp < 0.005) & ok]))
    out = dict(tag=a.tag, overrides={k: list(v) if isinstance(v, tuple) else v for k, v in ov.items()},
               static_N=round(static, 2), by_speed={})
    print(f"[{a.tag}] {ov}  static wheel load {static:.1f} N")
    names = ["FL", "RL", "RR", "FR"]
    for lo, hi in [(0.3, 0.7), (0.7, 1.1), (1.1, 1.6), (1.6, 2.3)]:
        b = ok & (sp >= lo) & (sp < hi)
        if b.sum() < 20:
            continue
        off = (N[b] < OFF_N).mean(0)
        anyoff = (N[b] < OFF_N).any(1).mean()
        row = dict(n=int(b.sum()), off_each=[round(float(x) * 100, 1) for x in off], any_off=round(float(anyoff) * 100, 1),
                   n_min=round(float(N[b].min()), 1), n_p99_over_static=round(float(np.percentile(N[b], 99) / static), 2))
        out["by_speed"][f"{lo}-{hi}"] = row
        print(f"  {lo}-{hi} m/s: off {dict(zip(names, row['off_each']))} %, some wheel off {row['any_off']}% of the time; "
              f"peak load {row['n_p99_over_static']}x static")
    # the current drop-out signature in the sim
    mv = ok & (sp > 0.5)
    lo_i = np.zeros_like(N, bool)
    for k in range(4):
        b = mv & (np.abs(W[:, k]) > 5)
        lo_i[:, k] = b & (np.abs(I[:, k]) < 0.1)
    lifted = (N < OFF_N) & (mv[:, None]) & (np.abs(W) > 5)
    drop = lo_i.sum() / max((mv[:, None] & (np.abs(W) > 5)).sum(), 1)
    p_lift_given_drop = (lo_i & lifted).sum() / max(lo_i.sum(), 1)
    p_drop_given_lift = (lo_i & lifted).sum() / max(lifted.sum(), 1)
    out.update(drop_rate=round(float(drop) * 100, 1), p_lift_given_drop=round(float(p_lift_given_drop) * 100, 1),
               p_drop_given_lift=round(float(p_drop_given_lift) * 100, 1))
    print(f"  current drop-outs (|i| < 0.1 A, > 5 rad/s, > 0.5 m/s): {out['drop_rate']}% of samples (real 14-18%); "
          f"of those, wheel off {out['p_lift_given_drop']}%; of the off samples, a drop-out {out['p_drop_given_lift']}%")
    sm = R.metrics(sim)
    out.update(vib=sm["vib"], grip=sm["grip"], held_0p1s=sm["held_0p1s"])
    print(f"  vibration z rms by speed {[(k, v['z_rms']) for k, v in sm['vib'].items()]}; body held {sm['held_0p1s']} m/s^2; "
          f"grip ceiling (10-30 bin) {sm['grip'].get('10-30', {}).get('body')}")
    (HERE / f"lift_{a.tag}.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
