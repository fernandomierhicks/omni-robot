"""Something in the gripper, from the jaw servo's own position and current (Dec 6, the bench SO-101). ROS-free.

The servo is the truth here, not the CAD jaw model: on the bench arm the fingers meet at -1.8 deg (the model's -9.7),
so the model's gap read 13.5 mm for an empty closed jaw and a missed grasp counted as held.

JawCal, measured by cycling the jaw (characterization/arm/pen.py jaw: open to 60 deg, close to -10 deg, past where the
fingers meet, at each grip torque): where it closes on nothing, the current while it moves freely, the current once
it stalls closed. Dec 6, the bench arm: closed -1.76 deg at grip_torque 300/500 (-1.32 at 200); moving 20 mA median,
~40 mA p95; stalled 114 / 260 / 435 mA at grip_torque 200 / 300 / 500 (the current follows the torque limit).

JawGrip: while the jaw closes, contact is the current over the threshold (between free motion and the stall) for a
few cycles with the jaw still short of its measured closed position by more than `margin`: the fingers are on
something. Closed on nothing, it reaches the closed position before the current climbs.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np


@dataclass
class JawCal:
    closed: float          # rad: where the jaw stops closing on nothing (the servo's position)
    opened: float          # rad: the widest it reached in the cycles
    free_a: float          # A: |current| p95 while the jaw moves freely
    stall_a: float         # A: |current| once it stalls closed
    torque: int            # grip_torque (0.1 % of stall) these were measured at
    threshold_a: float     # A: over this (for `cycles` samples) the fingers are on something
    margin: float = math.radians(3.0)   # rad: contact this far short of `closed` or more is an object
    cycles: int = 3        # samples over the threshold in a row (50 Hz: 60 ms)
    note: str = ""

    def save(self, path) -> None:
        Path(path).write_text(json.dumps(asdict(self), indent=2) + "\n")

    @staticmethod
    def load(path) -> "JawCal | None":
        p = Path(path)
        if not p.is_file():
            return None
        d = json.loads(p.read_text())
        return JawCal(**{k: d[k] for k in JawCal.__dataclass_fields__ if k in d})


def fit(rows: list[dict], torque: int, note: str = "") -> JawCal:
    """A JawCal from pen.py jaw's rows (t, torque, phase, goal, pos, vel, current, duty) at one grip torque: per phase,
    the moving samples (|vel| > 0.2 rad/s, the last 0.3 s before it stops left out: that is the stall coming) and the
    final 0.6 s (the jaw at rest: closed, or open)."""
    rs = [r for r in rows if int(float(r["torque"])) == torque]
    if not rs:
        raise ValueError(f"no rows at grip_torque {torque}")
    phases, cur = [], [rs[0]]
    for r in rs[1:]:
        if r["phase"] != cur[-1]["phase"]:
            phases.append(cur)
            cur = []
        cur.append(r)
    phases.append(cur)
    closed, opened, free, stall = [], [], [], []
    for ph in phases:
        t = np.array([float(r["t"]) for r in ph])
        pos = np.array([float(r["pos"]) for r in ph])
        vel = np.array([float(r["vel"]) for r in ph])
        a = np.abs(np.array([float(r["current"]) for r in ph]))
        end = t > t[-1] - 0.6
        moving = np.abs(vel) > 0.2
        if moving.any():
            t_stop = t[moving][-1]
            free.extend(a[moving & (t < t_stop - 0.3)])
        if ph[0]["phase"] == "close":
            closed.append(float(np.median(pos[end])))
            stall.append(float(np.median(a[end])))
        else:
            opened.append(float(np.median(pos[end])))
    if not closed or not free:
        raise ValueError("no close phase or no free motion in the rows")
    free_a = float(np.percentile(free, 95))
    stall_a = float(np.median(stall))
    if stall_a < 2.0 * free_a:
        raise ValueError(f"the stall ({1000 * stall_a:.0f} mA) isn't clear of free motion ({1000 * free_a:.0f} mA)")
    return JawCal(closed=float(np.median(closed)), opened=float(np.median(opened)) if opened else float("nan"),
                  free_a=free_a, stall_a=stall_a, torque=torque,
                  threshold_a=free_a + 0.4 * (stall_a - free_a), note=note)


class JawGrip:
    """Feed it the jaw while it closes; contact() once the fingers are on something."""

    def __init__(self, cal: JawCal):
        self.cal = cal
        self.reset()

    def reset(self):
        self.n_over = 0
        self.contact_q: float | None = None      # the jaw where the current climbed (rad)
        self.reached_closed = False

    def update(self, q: float, current: float) -> None:
        c = self.cal
        if q <= c.closed + c.margin:
            self.reached_closed = True            # closed on (next to) nothing
        if abs(current) > c.threshold_a:
            self.n_over += 1
            if self.n_over >= c.cycles and self.contact_q is None and not self.reached_closed:
                self.contact_q = q
        else:
            self.n_over = 0

    def contact(self) -> bool:
        return self.contact_q is not None

    def holding(self, q: float, current: float) -> bool:
        """Still holding (after the close, lifting, carrying): short of closed and pushing."""
        c = self.cal
        return q > c.closed + c.margin and abs(current) > c.threshold_a
