"""The lidar scan against the saved map, ROS-free (Nov 28, the localization study): how well the map explains a scan at
a pose (the localization's health without tags), and where on the map a scan fits best (global relocalization after
a kidnap or a bad start).

  MapField(grid, res, ox, oy)     the occupancy grid (row 0 at oy; occupied True) as a distance field
  explain(field, pose, pts)       shares of a scan's points (base_link (N, 2)) at pose (x, y, yaw in the map) that land
                                  within NEAR_M of a wall ("explained") and that land in mapped free space well away
                                  from any wall ("in free": a moved chair or a person; a robot off its map has many of
                                  both kinds wrong). Points in `ignore` discs (doors' swings) count for neither
  through(field, pose, pts)       the share of beams that cross a mapped wall well before their end
  relocalize(field, pts, ...)     the best poses for the scan over the whole map's free space (or a disc round a
                                  guess): a coarse grid of positions x headings scored by the points' likelihood
                                  (exp(-d^2 / 2 sigma^2)), the best few refined and scored less THROUGH_W x their beams
                                  through walls; the answer, its score, and the best pose more than 1 m / 30 deg from it
                                  (the runner-up: a look-alike room)

Thresholds are est (to tune on the robot); the study tunes them on the sim's runs.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

NEAR_M = 0.10            # m: a point this close to a mapped wall is explained by the map
FREE_M = 0.30            # m: a point further than this from any wall, in mapped free space, is something new
SIGMA = 0.08             # m: the likelihood field's width
THROUGH_W = 1.0          # a candidate's score loses this times its share of beams through walls


class MapField:
    def __init__(self, occ: np.ndarray, res: float, ox: float, oy: float, free: np.ndarray | None = None):
        from scipy.ndimage import distance_transform_edt
        self.occ = np.asarray(occ, bool)
        self.res, self.ox, self.oy = float(res), float(ox), float(oy)
        self.free = np.asarray(free, bool) if free is not None else ~self.occ
        self.dist = distance_transform_edt(~self.occ) * self.res
        self.h, self.w = self.occ.shape

    @classmethod
    def from_pgm(cls, image: np.ndarray, res: float, origin) -> "MapField":
        """From a map_server trinary image (rows top-down: 0 wall, 254 free, 205 unknown)."""
        img = np.asarray(image)[::-1]
        return cls(img < 50, res, origin[0], origin[1], free=img > 250)

    def cells(self, x, y):
        j = np.floor((np.asarray(x) - self.ox) / self.res).astype(int)
        i = np.floor((np.asarray(y) - self.oy) / self.res).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < self.h) & (j < self.w)
        return i.clip(0, self.h - 1), j.clip(0, self.w - 1), inside

    def dist_at(self, x, y):
        i, j, inside = self.cells(x, y)
        return np.where(inside, self.dist[i, j], 10.0)


def to_map(pose, pts):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.asarray(pts, float).reshape(-1, 2)
    return np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]], axis=1)


@dataclass
class Explain:
    explained: float          # share of the points within NEAR_M of a wall
    in_free: float            # share in mapped free space further than FREE_M from any wall
    n: int                    # points counted


def explain(f: MapField, pose, pts, ignore=()) -> Explain:
    """ignore: ((x, y, r), ...) discs in the map frame whose points count for neither (doors' swings)."""
    q = to_map(pose, pts)
    keep = np.ones(len(q), bool)
    for x, y, r in ignore:
        keep &= np.hypot(q[:, 0] - x, q[:, 1] - y) > r
    q = q[keep]
    if len(q) < 10:
        return Explain(float("nan"), float("nan"), len(q))
    i, j, inside = f.cells(q[:, 0], q[:, 1])
    d = np.where(inside, f.dist[i, j], 10.0)
    free = inside & f.free[i, j]
    return Explain(float(np.mean(d <= NEAR_M)), float(np.mean(free & (d > FREE_M))), len(q))


def through(f: MapField, pose, pts, past: float = 0.3, step: float = 0.05) -> float:
    """Share of the scan's beams that cross a mapped wall more than `past` before their end: the map says the beam
    should have stopped there. Few at the right pose (an opened door's leaf, glass), many at a wrong one."""
    x, y, yaw = pose
    q = to_map(pose, pts)
    d = q - np.array([x, y])
    r = np.linalg.norm(d, axis=1)
    u = d / np.maximum(r, 1e-9)[:, None]
    hit = np.zeros(len(r), bool)
    for k in np.arange(0.2, max(float(r.max(initial=0.0)) - past, 0.2), step):
        live = r - past > k
        if not live.any():
            break
        i, j, ins = f.cells(x + k * u[live, 0], y + k * u[live, 1])
        idx = np.nonzero(live)[0]
        hit[idx[ins & f.occ[i, j]]] = True
    return float(hit.mean()) if len(r) else float("nan")


@dataclass
class Fix:
    pose: tuple               # (x, y, yaw) map
    score: float              # mean point likelihood 0..1 at the refined pose
    explained: float          # explain()'s share there
    runner_up: tuple | None   # the best pose > 1 m or 30 deg away, and its score
    runner_score: float
    n: int = 0                # the scan's points


def _score(f: MapField, poses: np.ndarray, pts: np.ndarray, sigma: float) -> np.ndarray:
    """Mean likelihood of pts (M, 2) at each of poses (K, 3)."""
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    X = poses[:, 0:1] + c * pts[None, :, 0] - s * pts[None, :, 1]
    Y = poses[:, 1:2] + s * pts[None, :, 0] + c * pts[None, :, 1]
    d = f.dist_at(X, Y)
    return np.exp(-(d * d) / (2 * sigma * sigma)).mean(axis=1)


def relocalize(f: MapField, pts, guess=None, radius: float | None = None, step: float = 0.20,
               yaw_step: float = math.radians(6.0), n_pts: int = 90, keep: int = 25, clearance: float = 0.20) -> Fix | None:
    """The scan pts (base_link (N, 2)) placed on the map. guess (x, y) and radius limit the search to a disc; else the
    whole map's free space at least `clearance` from walls (where the robot can stand)."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    if len(pts) < 20:
        return None
    rng = np.random.default_rng(0)
    sub = pts[rng.choice(len(pts), min(n_pts, len(pts)), replace=False)]
    ii, jj = np.nonzero(f.free & (f.dist >= clearance))
    xs, ys = f.ox + (jj + 0.5) * f.res, f.oy + (ii + 0.5) * f.res
    stride = max(1, int(round(step / f.res)))
    sel = (ii % stride == 0) & (jj % stride == 0)
    xs, ys = xs[sel], ys[sel]
    if guess is not None and radius is not None:
        near = np.hypot(xs - guess[0], ys - guess[1]) <= radius
        xs, ys = xs[near], ys[near]
    if not len(xs):
        return None
    yaws = np.arange(-math.pi, math.pi, yaw_step)
    best = []
    for k in range(0, len(xs), 400):                     # positions in chunks: memory
        P = np.array(np.meshgrid(np.arange(k, min(k + 400, len(xs))), np.arange(len(yaws)))).reshape(2, -1).T
        poses = np.stack([xs[P[:, 0]], ys[P[:, 0]], yaws[P[:, 1]]], axis=1)
        sc = _score(f, poses, sub, 2.0 * SIGMA)
        top = np.argsort(sc)[-keep:]
        best += [(float(sc[t]), tuple(poses[t])) for t in top]
    best.sort(key=lambda b: -b[0])
    cands = []
    for sc, p in best:                                   # distinct candidates: 0.5 m / 20 deg apart
        if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 0.5 or abs(math.remainder(p[2] - q[2], 2 * math.pi)) > 0.35
               for _, q in cands):
            cands.append((sc, p))
        if len(cands) >= keep:
            break
    # each candidate refined, then judged by its fit less the beams it would send through walls (a wrong room that
    # fits the walls near the robot sends the far beams through walls; Nov 28, real scans: a 180 deg flip 5.5 m off
    # fitted almost as well as the truth)
    refined = []
    for _, p in cands[:8]:
        q, sc = _refine(f, np.array(p), pts)
        refined.append((q, sc - THROUGH_W * through(f, q, pts)))
    refined.sort(key=lambda r: -r[1])
    (p0, s0) = refined[0]
    runner = next(((p, s) for p, s in refined[1:]
                   if math.hypot(p[0] - p0[0], p[1] - p0[1]) > 1.0
                   or abs(math.remainder(p[2] - p0[2], 2 * math.pi)) > math.radians(30)), (None, 0.0))
    return Fix(tuple(float(v) for v in p0), float(s0), explain(f, p0, pts).explained,
               None if runner[0] is None else tuple(float(v) for v in runner[0]), float(runner[1]), len(pts))


def _refine(f: MapField, p: np.ndarray, pts: np.ndarray):
    """Hill-climb on the full scan from p: halving steps from 0.1 m / 3 deg to 1 cm / 0.25 deg."""
    sc = _score(f, p[None, :], pts, SIGMA)[0]
    dx, dth = 0.10, math.radians(3.0)
    while dx >= 0.01:
        moves = np.array([[dx, 0, 0], [-dx, 0, 0], [0, dx, 0], [0, -dx, 0], [0, 0, dth], [0, 0, -dth]])
        cand = p[None, :] + moves
        s = _score(f, cand, pts, SIGMA)
        k = int(np.argmax(s))
        if s[k] > sc:
            p, sc = cand[k], s[k]
        else:
            dx, dth = dx / 2, dth / 2
    return p, sc
