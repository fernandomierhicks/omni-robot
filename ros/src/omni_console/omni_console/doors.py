"""The house's doors in the console (Nov 28; ROS-free): omni_slam's loc_monitor judges each door from the lidar
(/doors/state); a door it believes shut is a thin no-go strip in Nav2's keepout mask (Fernando: through open doors,
never through a shut one; the den is a no-go zone of its own, open or shut), and a goal only a shut door leads to is
refused with that reason instead of a planner failure.

  shut_names(states, min_conf, doors)   the doors it can't pass: believed shut, or ajar narrower than MIN_GAP
  strip(door)                           the no-go polygon along a door's shut leaf (map frame)
  blocking_doors(grid, a, b, doors, shut)  which shut doors keep the robot at a from b: [] when a reaches b with them
                                        shut, or when it can't even with every door open (not a door's doing)
"""

from __future__ import annotations

import math

import numpy as np

STRIP_T = 0.14           # m: the strip's thickness (the leaf ~4 cm, the frame, the map's blur)
STRIP_PAST = 0.06        # m past the leaf's ends (into the jambs)
MIN_CONF = 0.6
MIN_GAP = 0.60           # m: an ajar door leaving less than this (the robot 0.47 m across) is as good as shut (Nov 28:
                         # bedroom 1 ajar at 0.4, ~0.47 m, held the robot in its doorway until the jam check)


def gap(door: dict, frac: float) -> float:
    """The doorway's clear width with the leaf opened frac (0..1 of 90 deg)."""
    return float(door.get("width", 0.8)) * math.sin(max(0.0, min(1.0, frac)) * math.pi / 2)


def shut_names(states: dict, min_conf: float = MIN_CONF, doors: dict | None = None) -> set:
    """The doors the robot can't pass: believed shut, or ajar with less than MIN_GAP clear (doors: the places file's,
    for the widths)."""
    out = set()
    for k, s in (states or {}).items():
        if float(s.get("confidence") or 0.0) < min_conf:
            continue
        if s.get("state") == "shut":
            out.add(k)
        elif s.get("state") == "ajar" and doors and k in doors and gap(doors[k], float(s.get("open") or 0.0)) < MIN_GAP:
            out.add(k)
    return out


def strip(door: dict) -> list:
    """[(x, y)] x 4: the rectangle along hinge -> shut, STRIP_T thick, STRIP_PAST longer at each end."""
    hx, hy = door["hinge"]
    sx, sy = door["shut"]
    L = math.hypot(sx - hx, sy - hy) or 1e-6
    ux, uy = (sx - hx) / L, (sy - hy) / L
    nx, ny = -uy * STRIP_T / 2, ux * STRIP_T / 2
    ax, ay = hx - ux * STRIP_PAST, hy - uy * STRIP_PAST
    bx, by = sx + ux * STRIP_PAST, sy + uy * STRIP_PAST
    return [(ax + nx, ay + ny), (bx + nx, by + ny), (bx - nx, by - ny), (ax - nx, ay - ny)]


def _burn(occ: np.ndarray, grid, door: dict):
    """Mark the cells under a door's strip occupied (in place)."""
    hx, hy = door["hinge"]
    sx, sy = door["shut"]
    L = math.hypot(sx - hx, sy - hy)
    n = max(2, int(L / (grid.res / 2)) + 1)
    k = int(math.ceil(STRIP_T / 2 / grid.res))
    for t in np.linspace(-STRIP_PAST / max(L, 1e-6), 1 + STRIP_PAST / max(L, 1e-6), n):
        r, c = grid.cell(hx + t * (sx - hx), hy + t * (sy - hy))
        occ[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1] = True


def _clear(occ: np.ndarray, free: np.ndarray, grid, door: dict):
    """Mark the cells under a door's strip, hinge to free end (not into the jambs), free (in place): the door opened.
    The live /map (slam_toolbox, localization) draws a shut leaf the lidar sees; without this, opening that door in
    blocking_doors still found the way shut, and the robot standing at the door got a planner failure instead of the
    door's name (Dec 5, v13 final d1)."""
    hx, hy = door["hinge"]
    sx, sy = door["shut"]
    L = math.hypot(sx - hx, sy - hy)
    n = max(2, int(L / (grid.res / 2)) + 1)
    k = int(math.ceil(STRIP_T / 2 / grid.res))
    for t in np.linspace(0.0, 1.0, n):
        r, c = grid.cell(hx + t * (sx - hx), hy + t * (sy - hy))
        occ[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1] = False
        free[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1] = True


def blocking_doors(grid, a, b, doors: dict, shut, clearance: float = 0.20) -> list:
    """grid: explore.Grid of the saved map; a, b: (x, y); doors: the places file's doors {name: {hinge, shut, ...}};
    shut: the names believed shut. The doors (sorted) whose opening alone would let a reach b, else every shut door
    when it takes more than one, [] when it isn't the doors."""
    from omni_console.explore import FREE_MAX, OCC_MIN
    from scipy import ndimage
    shut = [k for k in sorted(shut) if k in doors]
    if not shut:
        return []
    base = grid.data >= OCC_MIN
    free = (grid.data >= 0) & (grid.data <= FREE_MAX)

    def reach(open_names) -> bool:
        occ, fr = base.copy(), free.copy()
        for k in shut:
            if k in open_names:
                _clear(occ, fr, grid, doors[k])
            else:
                _burn(occ, grid, doors[k])
        ok = fr & ~occ & (ndimage.distance_transform_edt(~occ) * grid.res >= clearance)
        cells = []
        for x, y in (a, b):
            r, c = grid.cell(x, y)
            if not grid.inside(r, c):
                return False
            if not ok[r, c]:
                if not ok.any():
                    return False
                _, idx = ndimage.distance_transform_edt(~ok, return_indices=True)
                r, c = int(idx[0][r, c]), int(idx[1][r, c])
            cells.append((r, c))
        lab, _ = ndimage.label(ok, structure=np.ones((3, 3), bool))
        return bool(lab[cells[0]] and lab[cells[0]] == lab[cells[1]])

    if reach(()) or not reach(set(shut)):
        return []
    one = [k for k in shut if reach({k})]
    return one or shut
