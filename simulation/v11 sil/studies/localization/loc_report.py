"""Localization metrics of tour runs (nav_speed.py goto logs: log.csv, events.json), one line per run.

  python loc_report.py RUN ... [--md] [--legs]      (RUN: a folder name in C:/Users/ferna/localization_runs, or a path)

Per run: pose error (the robot's map pose against the sim's truth) median / p95 / max and yaw p95; sim seconds with the
error over 0.3 m and 0.5 m and the longest stretch over 0.5 m; after each teleport (a kidnap or a bad start) the time
until the error stays under 0.3 m for 5 s ("never" if it doesn't); Go To legs arrived (the console said "Arrived" and
the truth is within 0.25 m of the goal), arrived falsely (said "Arrived", truly further), failed; the tour's time;
with a localization health column, the share of the > 0.5 m time it flagged (level not ok) and its delay.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

RUNS = Path("C:/Users/ferna/localization_runs")
ARRIVE_M = 0.25
# the place "dining table" (home.PLACES) stands 0.39 m between the north chairs and the sideboard as furnished, less than
# the robot's 0.47 m: unreachable whatever the localization; "bathroom 1" lies in unknown space on home_loc (Explore never
# went in when the map was made; NavFn won't plan into unknown): its legs are driven, not scored
UNSCORED = ("dining table", "bathroom 1")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def pct(xs, p):
    if not xs:
        return float("nan")
    s = sorted(xs)
    return s[min(len(s) - 1, int(round(p / 100 * (len(s) - 1))))]


def analyse(d: Path) -> dict:
    rows = list(csv.DictReader(open(d / "log.csv")))
    ev = json.loads((d / "events.json").read_text())["events"]
    f = lambda r, k: float(r[k]) if r.get(k) not in (None, "") else float("nan")  # noqa: E731
    t, err, yerr, lvl = [], [], [], []
    for r in rows:
        if math.isnan(f(r, "mx")):
            continue
        t.append(f(r, "t"))
        err.append(math.hypot(f(r, "mx") - f(r, "tx"), f(r, "my") - f(r, "ty")))
        yerr.append(abs(math.degrees(wrap(f(r, "myaw") - f(r, "tyaw")))))
        lvl.append(r.get("loc", ""))
    dt = [min(0.2, b - a) for a, b in zip(t, t[1:])] + [0.05]
    over = lambda th: sum(x for x, e in zip(dt, err) if e > th)          # noqa: E731
    longest = cur = 0.0
    for x, e in zip(dt, err):
        cur = cur + x if e > 0.5 else 0.0
        longest = max(longest, cur)
    out = dict(run=d.name, n=len(err), p50=pct(err, 50), p95=pct(err, 95), max=max(err) if err else float("nan"),
               yaw95=pct(yerr, 95), over03=over(0.3), over05=over(0.5), long05=longest)
    # recovery after each teleport
    rec = []
    for e in ev:
        if "teleport" not in e:
            continue
        t0, ok_since, got = e["t0"], None, None
        for ti, ei in zip(t, err):
            if ti < t0 + 0.5:
                continue
            if ei < 0.3:
                ok_since = ti if ok_since is None else ok_since
                if ti - ok_since >= 5.0:
                    got = ok_since - t0
                    break
            else:
                ok_since = None
        rec.append(got)
    out["recover"] = rec
    legs = [e for e in ev if "leg" in e]
    arrived = false_arr = failed = 0
    detail = []
    for e in legs:
        if e["leg"] in UNSCORED:
            continue
        seg = [r for r in rows if e["t0"] <= f(r, "t") <= e["t1"]]
        if not seg:
            continue
        gx, gy, _ = e["goal"]
        last = seg[-1]
        true_err = math.hypot(f(last, "tx") - gx, f(last, "ty") - gy)
        said = e.get("task", "").startswith("Arrived")
        if said and true_err <= ARRIVE_M:
            arrived += 1
            k = "ok"
        elif said:
            false_arr += 1
            k = "FALSE"
        else:
            failed += 1
            k = "fail"
        detail.append(dict(leg=e["leg"], k=k, time=round(e["t1"] - e["t0"], 1), true_err=round(true_err, 2),
                           task=e.get("task", "")))
    out.update(legs=len(detail), arrived=arrived, false_arrived=false_arr, failed=failed, detail=detail,
               tour_s=round(sum(x["time"] for x in detail), 1))
    # the health signal, where one was logged
    if any(lvl):
        bad = [x for x, e, lv in zip(dt, err, lvl) if e > 0.5]
        flagged = [x for x, e, lv in zip(dt, err, lvl) if e > 0.5 and lv.lower() not in ("", "ok")]
        out["flagged05"] = sum(flagged) / sum(bad) if bad else None
        false_alarm = [x for x, e, lv in zip(dt, err, lvl) if e < 0.15 and lv.lower() not in ("", "ok")]
        out["false_alarm_s"] = sum(false_alarm)
    return out


def fmt(o, md=False):
    rec = ",".join("never" if r is None else f"{r:.0f}" for r in o["recover"]) or "-"
    cells = [o["run"], f"{o['p50']:.3f}", f"{o['p95']:.3f}", f"{o['max']:.2f}", f"{o['yaw95']:.1f}",
             f"{o['over03']:.0f}", f"{o['over05']:.0f}", f"{o['long05']:.0f}", rec,
             f"{o['arrived']}/{o['legs']}", str(o["false_arrived"]), str(o["failed"]), f"{o['tour_s']:.0f}"]
    if "flagged05" in o:
        cells.append("-" if o["flagged05"] is None else f"{100 * o['flagged05']:.0f}%")
        cells.append(f"{o['false_alarm_s']:.0f}")
    return ("| " + " | ".join(cells) + " |") if md else "  ".join(f"{c:>8}" for c in cells)


HEAD = ["run", "p50 m", "p95 m", "max m", "yaw95", ">0.3 s", ">0.5 s", "long>0.5", "recover s", "arrived", "false",
        "failed", "tour s"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--md", action="store_true")
    ap.add_argument("--legs", action="store_true")
    a = ap.parse_args()
    res = []
    for r in a.runs:
        d = Path(r) if Path(r).exists() else RUNS / r
        if not (d / "log.csv").exists():
            print(f"{r}: no log.csv", file=sys.stderr)
            continue
        res.append(analyse(d))
    health = any("flagged05" in o for o in res)
    head = HEAD + (["flagged", "false alarm s"] if health else [])
    if a.md:
        print("| " + " | ".join(head) + " |")
        print("|" + " --- |" * len(head))
    else:
        print("  ".join(f"{h:>8}" for h in head))
    for o in res:
        print(fmt(o, a.md))
        if a.legs:
            for x in o["detail"]:
                print(f"      {x['k']:>5} {x['leg']:<16} {x['time']:6.1f} s  true {x['true_err']:5.2f} m  {x['task']}")


if __name__ == "__main__":
    main()
