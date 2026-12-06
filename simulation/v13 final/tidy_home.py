"""Tidy the home (v13 final, the dynamic house beside it): against a running arm step started with clutter:=toys (the
live world's toys scattered in the home's rooms), toy_route.py's tidy loop: drive 0.8 m short of the nearest toy still
on the floor (the sim's truth), the console's Tidy, until none is left (a toy given up after two tries) or the budget
ends. Writes OUT/tidy.json (every leg: the drive, picks, failures, the bin before / after) and prints a summary.

  python3 tidy_home.py OUT [--budget 2400] [--timeout 400]          (WSL, ROS and ~/omni_ws sourced)
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "ros" / "tools"))

import rclpy  # noqa: E402

from toy_route import ToyDriver, tidy  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("out")
    ap.add_argument("--budget", type=float, default=2400.0, help="s wall")
    ap.add_argument("--timeout", type=float, default=400.0, help="s wall per Tidy")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    n = ToyDriver()
    t0 = time.monotonic()
    while (n.objects is None or n.truth is None or n.origin is None) and time.monotonic() - t0 < 300:
        n.spin_for(1.0)
    objs = n.objects or {}
    n0 = sum(1 for p in objs.get("positions", []) if abs(p[0]) < 20)
    print(f"toys on the floor: {n0}, in the bin {objs.get('n_in_bin')}", flush=True)
    # the console takes a Go To only once Nav2 is up and the map loaded (its status's "avail" lists what can't start):
    # started earlier, every drive was refused at once (Dec 5, t2)
    t1 = time.monotonic()
    while "goto" in ((n.status or {}).get("avail") or {"goto": "no status"}) and time.monotonic() - t1 < 300:
        n.spin_for(1.0)
    print(f"Go To available after {time.monotonic() - t1:.0f} s: "
          f"{((n.status or {}).get('avail') or {}).get('goto', 'yes')}", flush=True)
    legs = tidy(n, a.timeout, a.budget)
    after = n.objects or {}
    res = dict(toys=n0, binned=after.get("n_in_bin"), legs=legs, wall_s=round(time.monotonic() - t0, 1),
               drives_ok=sum(1 for g in legs if g["drive"]["reached"]), tidy_legs=len(legs),
               picked=sum(g.get("picked") or 0 for g in legs), failed=sum(g.get("failed") or 0 for g in legs))
    (out / "tidy.json").write_text(json.dumps(res, indent=1, default=str))
    print(f"SUMMARY toys {n0}, binned {res['binned']}, legs {len(legs)} (drives ok {res['drives_ok']}), "
          f"picked {res['picked']}, failed {res['failed']}, {res['wall_s']} s", flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
