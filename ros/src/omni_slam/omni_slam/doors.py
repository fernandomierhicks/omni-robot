"""The house's doors as known objects, and their state from the lidar (Nov 28: "the robot should know the concept of
doors"; ROS-free).

A door comes from the map's places file ("doors": hinge, the leaf's free end shut and fully open, width, outside,
rooms either side; simulation/v11 sil/home.py map_doors writes the home's). Its state is how far the leaf has swung,
0 (shut) .. 1 (fully open), believed as a histogram over BINS opening fractions:

  observe(door, origin, ends)   one scan: for each opening fraction, the scan's points on the leaf there (hits) and
                                the beams that cross the leaf there and end well past it (passes: the leaf can't be
                                there). Scored hits - PASS_W * passes, as a log-likelihood per bin, only when enough
                                beams look into the door's swing (else None: not seen)
  DoorBelief.update             adds it (clipped), after a decay toward the prior (shut or wide open, PRIOR) with the
                                time since the last look
  DoorBelief.state              "shut" (< 0.12) / "ajar" / "open" (> 0.7) by the most likely bin, its probability
                                mass in that class as the confidence; "unknown" until seen

The scan must be in the map frame at a trusted pose: a lost robot sees doors where there are none, so callers update
only while the localization's health is OK. Thresholds are est (sim-tuned).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

BINS = np.linspace(0.0, 1.0, 21)
HIT_M = 0.05             # m: a scan point within this of the leaf's line is on the leaf
PASS_M = 0.15            # m: a beam ending this far past the leaf passed through where the leaf would be
PASS_W = 2.0             # a beam through the leaf counts against it twice as much as a point on it
HINGE_SKIP = 0.10        # m: points this near the hinge are the frame's (every bin's leaf goes through them)
TIP_SKIP = 0.08          # m: nor the leaf's last bit: shut, its free end meets the jamb's trim, which an open door
                         # shows too
MIN_LOOK = 6             # beams into the door's swing for a scan to count as a look
LLR_SCALE = 0.25         # log-likelihood per net hit
LLR_CLIP = 6.0           # one scan moves a bin's log-belief at most this much
MEMORY_S = 600.0         # s: a belief halves toward flat in this long without a look
SHUT_F, OPEN_F = 0.12, 0.7
# doors rest shut or wide open: a leaf the scan can't see but knows is out of the doorway (seen edge-on, or from the
# hinge side) is believed fully open, not halfway
PRIOR = np.where((BINS == 0.0) | (BINS == 1.0), 1.0, 0.0)


@dataclass
class Door:
    name: str
    hinge: np.ndarray
    shut: np.ndarray
    open: np.ndarray
    width: float
    outside: bool = False
    rooms: tuple = ()

    def leaf_angle(self, f: float) -> float:
        """The leaf's direction from the hinge at opening fraction f."""
        a0 = math.atan2(*(self.shut - self.hinge)[::-1])
        a1 = math.atan2(*(self.open - self.hinge)[::-1])
        return a0 + f * math.remainder(a1 - a0, 2 * math.pi)

    def leaf(self, f: float) -> tuple:
        """(start, end) of the leaf's segment at f judged by the scan (HINGE_SKIP out to TIP_SKIP short)."""
        a = self.leaf_angle(f)
        u = np.array([math.cos(a), math.sin(a)])
        return self.hinge + HINGE_SKIP * u, self.hinge + (self.width - TIP_SKIP) * u

    def doorway(self) -> tuple:
        """The opening: the shut leaf's line, hinge to free end."""
        return self.hinge, self.shut


def doors_from_places(extras: dict) -> list:
    out = []
    for name, d in (extras.get("doors") or {}).items():
        try:
            out.append(Door(name, np.asarray(d["hinge"], float), np.asarray(d["shut"], float),
                            np.asarray(d["open"], float), float(d["width"]), bool(d.get("outside", False)),
                            tuple(d.get("rooms") or ())))
        except (KeyError, TypeError, ValueError):
            continue
    return out


def _seg_point_dist(p, a, b):
    """Distances of points p (N, 2) to segment a-b, and their position along it (0..1)."""
    ab = b - a
    t = np.clip(((p - a) @ ab) / max(ab @ ab, 1e-12), 0.0, 1.0)
    return np.linalg.norm(p - (a + t[:, None] * ab), axis=1), t


def _crossings(o, ends, a, b):
    """For beams o -> ends (N, 2): whether each crosses segment a-b, and how far past it it ends (m)."""
    d = ends - o
    e = b - a
    den = d[:, 0] * e[1] - d[:, 1] * e[0]
    ok = np.abs(den) > 1e-9
    w = a - o
    s = np.where(ok, (w[0] * e[1] - w[1] * e[0]) / np.where(ok, den, 1), -1.0)       # along the beam, 0..1
    u = np.where(ok, (w[0] * d[:, 1] - w[1] * d[:, 0]) / np.where(ok, den, 1), -1.0)  # along the segment
    cross = ok & (s > 0) & (s < 1) & (u >= 0) & (u <= 1)
    past = (1 - s) * np.linalg.norm(d, axis=1)
    return cross, past


@dataclass
class Look:
    llr: np.ndarray           # log-likelihood per bin
    hits: np.ndarray
    passes: np.ndarray
    n_look: int


def observe(door: Door, origin, ends, max_range: float = 8.0) -> Look | None:
    """One scan's evidence on the door's opening. origin: the lidar (x, y) in the map; ends: its valid returns (N, 2)
    in the map frame."""
    o = np.asarray(origin, float)
    if np.linalg.norm(door.hinge - o) > max_range + door.width:
        return None
    ends = np.asarray(ends, float).reshape(-1, 2)
    if not len(ends):
        return None
    # the beams that look into the swing: their end or their path within the leaf's reach of the hinge
    near_end = np.linalg.norm(ends - door.hinge, axis=1) <= door.width + 0.1
    d = ends - o
    t = np.clip(((door.hinge - o) @ d.T) / np.maximum((d * d).sum(1), 1e-12), 0, 1)
    closest = o + t[:, None] * d
    in_reach = np.linalg.norm(closest - door.hinge, axis=1) <= door.width
    look = near_end | in_reach
    n_look = int(look.sum())
    if n_look < MIN_LOOK:
        return None
    E = ends[look]
    hits = np.zeros(len(BINS))
    passes = np.zeros(len(BINS))
    for k, f in enumerate(BINS):
        a, b = door.leaf(f)
        dist, _ = _seg_point_dist(E, a, b)
        hits[k] = np.count_nonzero(dist <= HIT_M)
        cross, past = _crossings(o, E, a, b)
        passes[k] = np.count_nonzero(cross & (past > PASS_M))
    score = hits - PASS_W * passes
    if score.max() - score.min() < 1.0:                  # nothing on any leaf, nothing through: no evidence
        return None
    llr = np.clip(LLR_SCALE * (score - score.max()), -LLR_CLIP, 0.0)
    return Look(llr, hits, passes, n_look)


@dataclass
class DoorBelief:
    door: Door
    logp: np.ndarray = field(default_factory=lambda: PRIOR.copy())
    t_seen: float | None = None
    looks: int = 0

    def update(self, look: Look | None, t: float):
        if look is None:
            return
        if self.t_seen is not None:                                         # forget toward the prior
            k = 0.5 ** (max(0.0, t - self.t_seen) / MEMORY_S)
            self.logp = PRIOR + k * (self.logp - PRIOR)
        self.logp = np.clip(self.logp + look.llr - (self.logp + look.llr).max(), -40.0, 0.0)
        self.t_seen = t
        self.looks += 1

    def probs(self) -> np.ndarray:
        p = np.exp(self.logp - self.logp.max())
        return p / p.sum()

    def state(self) -> dict:
        """{state, open (fraction), confidence, seen (s of the last look or None), looks}."""
        if self.t_seen is None:
            return dict(state="unknown", open=None, confidence=0.0, seen=None, looks=0)
        p = self.probs()
        f = float(BINS[int(np.argmax(p))])
        cls = "shut" if f < SHUT_F else "open" if f > OPEN_F else "ajar"
        mask = BINS < SHUT_F if cls == "shut" else BINS > OPEN_F if cls == "open" else (BINS >= SHUT_F) & (BINS <= OPEN_F)
        return dict(state=cls, open=round(f, 2), confidence=round(float(p[mask].sum()), 2), seen=self.t_seen,
                    looks=self.looks)


class DoorTracker:
    """Every door of a map, updated from scans."""

    def __init__(self, doors: list, max_range: float = 8.0):
        self.beliefs = {d.name: DoorBelief(d) for d in doors}
        self.max_range = max_range

    def update(self, origin, ends, t: float):
        for b in self.beliefs.values():
            b.update(observe(b.door, origin, ends, self.max_range), t)

    def states(self) -> dict:
        return {k: b.state() for k, b in self.beliefs.items()}


def scan_points(pose, laser, ranges, angle_min: float, angle_inc: float, rmin: float = 0.15, rmax: float = 12.0):
    """(origin (2,), ends (N, 2)) of a scan in the map frame: pose = base_link (x, y, yaw) in the map, laser = the
    lidar's (x, y, yaw) on base_link."""
    x, y, yaw = pose
    lx, ly, lyaw = laser
    c, s = math.cos(yaw), math.sin(yaw)
    o = np.array([x + c * lx - s * ly, y + s * lx + c * ly])
    r = np.asarray(ranges, float)
    a = yaw + lyaw + angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    return o, np.stack([o[0] + r[ok] * np.cos(a[ok]), o[1] + r[ok] * np.sin(a[ok])], axis=1)
