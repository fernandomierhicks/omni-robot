"""One table of robustness runs (C:/Users/ferna/robust_runs/RUN: nav_speed.py's summary.json / events.json).

  python report.py RUN ... [--md] [--legs]

Go To: goals arrived (the console said "Arrived" and the robot is within 0.25 m of the goal on the truth), failed,
stuck faults, the tour's time, the worst arrival, pose error p95 / max. Explore: the end, its time, floor and walls
(drawn map), home or not. Both: encounters sent / refused, people contacts (the robot's fault: driving >= 0.15 m/s
into them), times within 10 cm, the closest approach, contacts with dropped things while moving, the farthest one
was pushed.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

RUNS = Path("C:/Users/ferna/robust_runs")


def row(run: str) -> dict:
    d = Path(run) if Path(run).is_dir() else RUNS / run          # a run folder anywhere (v13 final: v13_runs)
    s = json.loads((d / "summary.json").read_text())
    ev = json.loads((d / "events.json").read_text())
    a = ev["args"]
    rb = s.get("robust") or {}
    out = dict(run=run, mode=a["mode"], people=a.get("people", 0), events=a.get("events", "") or "-",
               fast="fast" if any("nav.fast=true" in x for x in a.get("set", [])) else "normal",
               pose_p95=round(s["pose_err"]["p95"], 3), pose_max=round(s["pose_err"]["max"], 3),
               sent=rb.get("events_ok", 0), refused=rb.get("events", 0) - rb.get("events_ok", 0),
               p_contact=rb.get("person_contacts", 0), p_fault=rb.get("person_contacts_robot_fault", 0),
               p_near=rb.get("person_near_10cm", 0), p_min=rb.get("min_person_clear"),
               o_contact=rb.get("obstacle_contacts_moving", 0), pushed=rb.get("drop_pushed_max"))
    if a["mode"] == "goto":
        legs = s.get("legs", [])
        ok = [l for l in legs if "Arrived" in l["task"] and l["arrival_true"] <= 0.25]
        out.update(goals=f"{len(ok)}/{len(legs)}", time=s.get("total_time"), arr_max=s.get("arrival_max"),
                   failed="; ".join(f"{l['leg']}: {l['task'][:60]}" for l in legs if l not in ok) or "-",
                   stuck=sum(1 for e in ev["events"] if e.get("stuck")))
    else:
        m = s.get("map") or {}
        out.update(end=s.get("explore_end", "")[len("explore ended: "):][:70], time=s.get("explore_time_sim"),
                   floor=m.get("known_floor"), walls=m.get("walls_within_10cm"))
    return out


def main():
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    rows = [row(r) for r in args]
    if "--md" in sys.argv:
        for mode in ("goto", "explore"):
            rs = [r for r in rows if r["mode"] == mode]
            if not rs:
                continue
            keys = [k for k in rs[0] if k != "mode"]
            print("| " + " | ".join(keys) + " |")
            print("|" + "---|" * len(keys))
            for r in rs:
                print("| " + " | ".join(str(r.get(k)) for k in keys) + " |")
            print()
    else:
        for r in rows:
            print(json.dumps(r))
    if "--legs" in sys.argv:
        for run in args:
            s = json.loads((RUNS / run / "summary.json").read_text())
            for l in s.get("legs", []):
                rb = l.get("robust") or {}
                print(run, f"{l['leg']:16s} {l['time']:6.1f} s arr {l['arrival_true']:.3f} "
                      f"min_person {rb.get('min_person_clear')} ev {rb.get('events')} | {l['task'][:70]}")
            for c in (s.get("robust") or {}).get("contacts", []):
                print(run, "contact", json.dumps(c))


if __name__ == "__main__":
    main()
