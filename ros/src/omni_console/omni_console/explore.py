"""Frontier exploration for the console's Explore mode, ROS-free (numpy + scipy on slam_toolbox's occupancy grid).

A frontier is free space next to unknown space. Each pass: the free cells far enough from walls that the robot fits
(clearance), the part of them the robot can reach, the frontier cells grouped into clusters, and for every cluster big
enough and inside the allowed radius a goal on reachable space next to it. The cheapest goal wins: the walk there
over the reachable floor (Dijkstra, not the straight line through walls), plus DOOR_COST for each doorway or narrow
passage it passes back toward the start (DOOR_IN for one deeper in), less a small capped bonus for size. The aim is
no duplicated effort (Nov 27-28, Fernando: avoid revisiting rooms): the robot tends to finish the room it is in, then
the branch it went down, before it walks back out through a door. With the straight line and a full size bonus (1 m
per m of opening) a big opening across the house beat the room's own corners, and it came back for them later (home,
Fast Explore ex3: rooms revisited). A narrow passage is the floor near the ridge of wall clearance where that ridge is
under DOOR_HALF (a doorway, a 0.9 m hall): passing it costs once, its length nothing more. Spots that failed, and spots already reached
(their opening can't be cleared from there), are not goals again (blacklist), but the opening's other spots are: whole
openings were skipped once their middle's spot had been tried, and the kitchen, back hall, pantry and bathroom 3 stayed
unexplored behind 9 openings (Nov 25, world:=home, hm16). Nav2 drives there; when the cluster has been seen
(no unknown left around the goal) the mission picks the next one. The height map's drops and floor obstacles count as
walls (with_blocked): the lidar maps the floor past a drop as free.

Since Nov 28 the pick is depth-first by room (ROOM_COMMIT, frontier_goal's notes): the robot's room's openings first,
its last goal driven to the end, then the next room by the walk above; a room left is done.

A cluster's goal is reached from one of its own cells (the one nearest its middle), never its centroid, and lies at
least min_goal from the robot. A new map's first scan is a small starburst ringed by one frontier (slam_toolbox marks a
cell free only after two rays pass it, min_pass_through), and that ring's centroid is the robot itself: the goal fell
inside Nav2's goal tolerance, "succeeded" at once and was picked again, the robot never moved, slam_toolbox added no
scans (it needs minimum_travel_distance) and the map stayed at ~2 m² (Nov 24, arm step, A2M8).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

FREE_MAX = 25                       # occupancy <= this is free (slam_toolbox writes 0 / 100 / -1)
OCC_MIN = 65
SIZE_BONUS = 0.3                    # m of travel a metre of frontier is worth (1.0 before Nov 27: across the house)
SIZE_BONUS_MAX = 1.0                # m: at most
SPOT_R = 0.6                        # m: no goal this near a spot already reached
PASSED_R = 0.5                      # m round a spot handed off short (frontier_goal's passed): frontier dropped
DOOR_HALF = 0.45                    # m: a passage whose best wall clearance is under this is a door (0.9 m wide)
DOOR_COST = 10.0                    # m of walking each door or narrow passage taken back toward the start is worth
                                    # (5: the home's Explore still went back to finished rooms, 22 revisits a run)
DOOR_IN = 2.0                       # m: a door farther from the start (a room off this one): the room is finished first
TOUR = False                        # the next goal: the first stop of a short tour through every opening, ending at the
                                    # start (_tour_first); False: the cheapest by the door-cost walk. Off (Nov 28, home
                                    # Fast Explore, sim): 264 / 326 / 354 s and 9 / 20 / 22 goal revisits against 223 /
                                    # 339 s and 15 / 12 without it (a fourth run trapped in bathroom 2); re-planned every
                                    # second, its first stop flipped as openings appeared and the end bounced between
                                    # rooms. To try again with hysteresis (keep the tour's order while it holds)
TOUR_MAX = 25                       # openings in the tour at most (the cheapest by the walk)
ROOM_COMMIT = True                  # depth-first by room (frontier_goal's room_xy / done; Nov 28, Fernando: "a logical
                                    # and efficient explorer", forward until a dead end, then the next area, never back
                                    # into a room already explored)
DOOR_PEEK_M2 = 1.0                  # m^2: a door region this small touching the room is the room's (a goal there peeks
                                    # through it); larger door regions are corridors (the 0.9 m halls are all door)
TURN_COST = 4.0                     # m of walking a radian of turning away from the robot's way is worth: the opening
                                    # ahead before the one behind (Nov 28, Fernando: "explore closest frontier always
                                    # favoring the frontiers ahead of us in the direction of travel"); straight behind
                                    # costs ~12.6 m more. Offline (16 seeds) 0 / 1 / 2 / 4 / 6 / 10: 168 / 163 / 160 /
                                    # 158 / 155 / 157 s, U-turns 14.5 / 14.1 / 13.0 / 12.0 / 11.4 / 11.3. The turn is the walk's own first metre, not the straight line (a
                                    # goal reached by going on round a wall is ahead)
TURN_LOOK = 1.0                     # m along the walk where its direction is taken
MIN_ROOM_M2 = 2.0                   # m^2 of passable floor: a door separates rooms only between two pieces this big (the
                                    # dining chairs, beds and furniture cut a room into slivers at narrow gaps: as rooms,
                                    # the robot "left" one at nearly every goal)
DONE_KEEP = math.inf                # m: an opening at least this long inside a room already left is still explored. At
                                    # 2 m the strip behind the living room's sofa (6.8 m: the lidar's plane can't see past
                                    # its body, so it never clears) drew the robot back four times (Nov 28, rd1); a room's
                                    # real ways on (its doors) are its own openings, taken before it is left
DONE_RES = 0.1                      # m: the cells a room left is remembered in (world frame: the map grows)
DONE_REACH = 12                     # cells (5 cm) the room's floor is grown by, not through walls, to cover its edges
EIGHT = np.ones((3, 3), bool)


@dataclass
class Grid:
    """An occupancy grid (row 0 at the origin, rows going +y), origin yaw 0 as slam_toolbox publishes it."""
    data: np.ndarray                # (rows, cols) int8: -1 unknown, 0..100
    res: float
    ox: float
    oy: float

    @classmethod
    def from_msg(cls, m) -> "Grid":
        i = m.info
        d = np.asarray(m.data, dtype=np.int8).reshape(i.height, i.width)
        return cls(d, float(i.resolution), float(i.origin.position.x), float(i.origin.position.y))

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def xy(self, r: int, c: int) -> tuple[float, float]:
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def inside(self, r: int, c: int) -> bool:
        return 0 <= r < self.data.shape[0] and 0 <= c < self.data.shape[1]

    def known_area(self) -> float:
        return float(np.count_nonzero(self.data >= 0)) * self.res ** 2


@dataclass
class ExploreParams:
    radius: float = 15.0            # m from the start: frontiers farther out are left alone (console explore.radius)
    min_frontier: float = 0.5       # m: smaller openings are ignored
    clearance: float = 0.35         # m from walls for a goal: robot radius 0.24 + margin, toward Nav2's 0.40 inflation
    pass_clearance: float = 0.30    # m from walls on the way there: on 5 cm cells, openings from 0.55 m. At 0.35 every
                                    # doorway under 0.7 m, narrower still with the floor camera's marks on its jambs, read
                                    # as shut (hm16; 0.33 shuts the kitchen past the island's stools). Bathroom 3's 24 in
                                    # door (~0.57 m clear) still passes: the robot got in and MPPI dithered in it on the way
                                    # out until the jam check (Nov 26, hm32); 0.31 shut it but also bedroom 3 (past its
                                    # bed). Where Nav2 (0.24) takes the robot past this, frontier_goal also starts from the
                                    # start (hm31)
    blacklist_r: float = 1.5        # m around a failed goal: the opening put aside until the end's second pass (0.6
                                    # before Nov 27: the opening's other spots drew the robot back mid-run, kitchen /
                                    # pantry / hallway three times over in a home Explore, 30 room revisits)
    reached_r: float = 1.2          # m round a spot the robot reached: frontier cells there are what its lidar can't
                                    # clear (under a bed, behind furniture), not goals again (Nov 27: 0.6 round the goal
                                    # only, and the home's Explore came back for them: bedroom 2 entered 7 times)
    min_goal: float = 0.5           # m from the robot: nearer goals are inside Nav2's tolerance or move it too little
                                    # for slam_toolbox to add a scan (minimum_travel_distance 0.25)
    max_reach: float = 1.0          # m from a frontier cell to the reachable floor its goal stands on
    near: float = 1.0               # m over free floor from the robot: the passable areas it starts from (_near_labels)


def _near_labels(g: Grid, free, passable, lab, rr: int, rc: int, near: float) -> list:
    """The passable components (labels of lab) the robot reaches over free floor within near of its cell. Not only the
    one under it: in a 0.55 m passage beside the coat closet's open door the passable strip (0.28 m from walls) was a
    15-cell island, every frontier looked unreachable from it and Explore went home with bedroom 3 unseen (Nov 26,
    hm26); Nav2 (robot_radius 0.24) drives out of there."""
    k = int(math.ceil(near / g.res))
    r0, r1 = max(0, rr - k), min(g.data.shape[0], rr + k + 1)
    c0, c1 = max(0, rc - k), min(g.data.shape[1], rc + k + 1)
    yy, xx = np.mgrid[r0:r1, c0:c1]
    win = free[r0:r1, c0:c1] & ((yy - rr) ** 2 + (xx - rc) ** 2 <= k * k)
    if not win.any():
        return []
    wl, _ = ndimage.label(win, structure=EIGHT)
    lr, lc = rr - r0, rc - c0
    if not win[lr, lc]:                                   # the robot's own cell isn't free (a wall's noise): the nearest
        _, idx = ndimage.distance_transform_edt(~win, return_indices=True)
        lr, lc = int(idx[0][lr, lc]), int(idx[1][lr, lc])
    own = (wl == wl[lr, lc]) & passable[r0:r1, c0:c1]
    return [int(v) for v in np.unique(lab[r0:r1, c0:c1][own]) if v]


def door_cells(g: Grid, nodes: np.ndarray, wall_dist: np.ndarray) -> np.ndarray:
    """The doors and narrow passages of nodes' floor (walk_dist's notes)."""
    rows, cols = nodes.shape
    K = int(math.ceil(DOOR_HALF / g.res))
    L = int(math.ceil((DOOR_HALF + 0.15) / g.res))
    P = L + 2
    wd = np.where(nodes, wall_dist, 0.0)
    wall = np.pad(~nodes & (wall_dist < 0.5 * g.res + 1e-9), P, constant_values=True)   # the walls themselves
    opn = np.pad(nodes, P, constant_values=False)
    wdp = np.pad(wd, P)

    def sh(a, dr, dc):                                    # a shifted: out[r, c] = a[r + dr, c + dc]
        return a[P + dr:P + dr + rows, P + dc:P + dc + cols]

    neck = np.zeros(nodes.shape, bool)
    for ur, uc in ((1, 0), (0, 1), (1, 1), (1, -1)):
        a_, b_ = sh(wdp, ur, uc), sh(wdp, -ur, -uc)
        ridge = (wd >= a_) & (wd >= b_) & ((wd > a_) | (wd > b_))
        diag = 1.0 / math.sqrt(2.0) if ur and uc else 1.0
        k = max(1, int(round(K * diag)))
        plus = np.zeros(nodes.shape, bool)
        minus = np.zeros(nodes.shape, bool)
        for j in range(1, k + 1):
            plus |= sh(wall, j * ur, j * uc)
            minus |= sh(wall, -j * ur, -j * uc)
        vr, vc = -uc, ur                                  # along the passage
        ell = max(1, int(round(L * diag)))
        ends = sh(opn, ell * vr, ell * vc) & sh(opn, -ell * vr, -ell * vc)
        neck |= ridge & plus & minus & ends
    neck &= nodes & (wall_dist < DOOR_HALF)
    return nodes & (wall_dist < DOOR_HALF + 0.05) & ndimage.binary_dilation(neck, iterations=K)


def walk_dist(g: Grid, nodes: np.ndarray, wall_dist: np.ndarray, src: tuple, home: tuple | None = None,
              door: np.ndarray | None = None) -> np.ndarray:
    """m of walking from src (a cell of nodes) to every cell of nodes over 8-neighbours, DOOR_COST more for every
    door or narrow passage passed (module notes); inf where not reached. With home (a cell of nodes, the start), only
    a door passed toward home (the plain walk from home) costs DOOR_COST: going back out of a branch. A door deeper in
    (a room off the one it is in) costs DOOR_IN: a flat cost for every door
    skipped the back hall off the kitchen, nearer than the dining room, and the robot came back for it from the far
    side of the house later (Nov 28, home Fast Explore ex7: kitchen and back hall twice, 20 revisits, 353 s)."""
    from scipy.sparse.csgraph import dijkstra
    gm, idx = _door_graph(g, nodes, wall_dist, home, door)
    if gm is None:
        return np.full(nodes.shape, np.inf)
    d = dijkstra(gm, directed=True, indices=int(idx[src]))
    out = np.full(nodes.shape, np.inf)
    out[nodes] = d
    return out


def _door_graph(g: Grid, nodes: np.ndarray, wall_dist: np.ndarray, home: tuple | None, door: np.ndarray | None):
    """walk_dist's directed graph (csr, cell -> node index): the doors' costs judged against the walk from home."""
    from scipy.sparse.csgraph import dijkstra
    # doors: a passage's middle (the ridge of wall clearance across some direction u: not below either neighbour,
    # above one) with walls within DOOR_HALF on both sides along u and open floor at both ends along the passage
    # (perpendicular to u; a room's corner fails this toward the corner), widened over the narrow floor round it
    if door is None:
        door = door_cells(g, nodes, wall_dist)
    back = None
    if home is not None and nodes[home]:
        plain, idx = _graph(g, nodes, None, None)
        if plain is None:
            return None, idx
        back = np.full(nodes.shape, np.inf)
        back[nodes] = dijkstra(plain, directed=True, indices=int(idx[home]))
    return _graph(g, nodes, door, back)


def _graph(g: Grid, nodes: np.ndarray, door, back):
    """walk_dist's graph over nodes' cells (csr, and the cell -> node index). Door None: plain distances. Else a cost on
    each step out of a door region (one connected piece of door): DOOR_COST, or with back (the walk from home) DOOR_IN
    where the cell stepped onto lies farther from home than the door does (its mean walk from home): the room beyond
    is deeper in. By the door, not by the step: judged step by step the walk slipped into a door sideways, a step that
    moved it away from home, and walked back out of its branch for DOOR_IN."""
    from scipy.sparse import coo_matrix
    rows, cols = nodes.shape
    bd = None
    if door is not None and back is not None:
        dl, nd = ndimage.label(door, structure=EIGHT)
        fin = door & np.isfinite(back)
        mean = np.full(nd + 1, np.inf)
        if nd:
            cnt = ndimage.sum_labels(fin, dl, index=np.arange(1, nd + 1))
            tot = ndimage.sum_labels(np.where(fin, back, 0.0), dl, index=np.arange(1, nd + 1))
            mean[1:] = np.where(cnt > 0, tot / np.maximum(cnt, 1), np.inf)
        bd = np.where(door, mean[dl], np.inf)
    idx = -np.ones(nodes.shape, np.int64)
    n = int(nodes.sum())
    idx[nodes] = np.arange(n)
    ii, jj, ww = [], [], []
    nr, nc = np.nonzero(nodes)
    for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
        r1, c1 = nr + dr, nc + dc
        ok = (r1 < rows) & (c1 >= 0) & (c1 < cols)
        r0, c0, r1, c1 = nr[ok], nc[ok], r1[ok], c1[ok]
        ok = nodes[r1, c1]
        r0, c0, r1, c1 = r0[ok], c0[ok], r1[ok], c1[ok]
        u, v = idx[r0, c0], idx[r1, c1]
        base = g.res * math.hypot(dr, dc)
        ii += [u, v]
        jj += [v, u]
        if door is None:
            ww += [np.full(len(u), base), np.full(len(u), base)]
            continue
        du, dv = door[r0, c0], door[r1, c1]
        uv, vu = du & ~dv, dv & ~du                       # u -> v leaves the door, v -> u leaves it
        if bd is None:
            ww += [base + DOOR_COST * uv, base + DOOR_COST * vu]
            continue
        # onto the deep side: farther from home than the door (home's walk not reaching the door: toward home)
        deep_uv = back[r1, c1] >= bd[r0, c0]
        deep_vu = back[r0, c0] >= bd[r1, c1]
        ww += [base + uv * np.where(deep_uv, DOOR_IN, DOOR_COST), base + vu * np.where(deep_vu, DOOR_IN, DOOR_COST)]
    if n == 0:
        return None, idx
    return coo_matrix((np.concatenate(ww), (np.concatenate(ii), np.concatenate(jj))), shape=(n, n)).tocsr(), idx


def frontier_goal(g: Grid, robot: tuple, start: tuple, p: ExploreParams, blacklist=(), reached=(),
                  passed=(), room_xy=None, done=(), heading=None) -> tuple:
    """The next goal (x, y, yaw) or None, and a dict of counts for the operator. blacklist: (x, y) of goals that failed;
    no goal within blacklist_r of one (a cluster with no other usable spot is left alone). reached: (x, y) of spots the
    robot reached; no goal for a frontier cell within reached_r of one. passed: (x, y) of spots handed off short (the
    mission's EXPLORE_HANDOFF): never a goal again, but only frontier within PASSED_R of one is dropped. The robot never
    stood there: from 1 m short of a spot just inside a door it hadn't looked into the room, and with reached_r's mask
    the room's doorway frontier was gone; it turned back and came for the room later (Nov 28, fx2: 46 of 72 goals
    handed off, 10 of the 19 frontiers left behind in rooms it left masked only by hand-offs).

    Depth-first by room (ROOM_COMMIT): the floor is split into rooms at its doors (door_cells between two pieces of
    MIN_ROOM_M2); the robot's room is the one it stands in, or in a corridor or doorway room_xy's (the mission's: the
    last room it stood in, or the one it set off for), returned as info["room_xy"]. While that room has an
    opening, the goal is its cheapest one (an opening seen through one of its small doors counts: a peek); only when it
    has none is the goal the cheapest anywhere by the door-cost walk, so rooms off this one come before walking back out
    (depth first). info["leaving"] says the goal leaves the room, and info["room"] is then the room's cells (DONE_RES
    keys): the mission adds them to done, and an opening inside a room left is ignored unless it is DONE_KEEP long.
    Greedy alone came back for what the lidar saw late behind furniture: 9-22 goals a run into rooms already left
    (Nov 28).

    heading (rad, the robot's way of travel, None at rest): each opening costs TURN_COST per radian its walk turns
    away from it, so the robot goes on ahead and turns back only when nothing is left ahead."""
    d = g.data
    unknown = d < 0
    occ = d >= OCC_MIN
    free = (d >= 0) & (d <= FREE_MAX)
    info = dict(frontiers=0, known_m2=round(g.known_area(), 1))
    if not free.any():
        return None, info
    wall_dist = ndimage.distance_transform_edt(~occ) * g.res
    passable = free & (wall_dist >= min(p.pass_clearance, p.clearance))
    safe = free & (wall_dist >= p.clearance)
    rr, rc = g.cell(*robot[:2])
    if not g.inside(rr, rc) or not passable.any():
        return None, info
    lab, _ = ndimage.label(passable, structure=EIGHT)
    ids = _near_labels(g, free, passable, lab, rr, rc, p.near)
    if not ids:                                           # nothing near over free floor: the nearest passable cell's
        _, idx = ndimage.distance_transform_edt(~passable, return_indices=True)
        ids = [int(lab[idx[0][rr, rc], idx[1][rr, rc]])]
    sr, sc = g.cell(*start[:2])                           # and what the start reaches: the robot can always get back
    if g.inside(sr, sc):                                  # there (Nav2 drove it into bathroom 3 through a door Explore
        ids = ids + _near_labels(g, free, passable, lab, sr, sc, p.near)    # couldn't see a way out of, hm31)
    reach = np.isin(lab, ids) & safe                      # goals: the reachable spots clear of walls
    cross = ndimage.generate_binary_structure(2, 1)
    frontier = free & ndimage.binary_dilation(unknown, structure=cross)
    flab, n = ndimage.label(frontier, structure=EIGHT)
    if n == 0:
        return None, info
    reach_dist, ridx = ndimage.distance_transform_edt(~reach, return_indices=True)
    sizes = ndimage.sum_labels(frontier, flab, index=np.arange(1, n + 1)) * g.res
    cen = np.array(ndimage.center_of_mass(frontier, flab, index=np.arange(1, n + 1)), float).reshape(n, 2)
    # every frontier cell's goal: the nearest reachable cell; usable if near enough the cell and far enough from the robot
    fr, fc = np.nonzero(frontier)
    lab_f = flab[fr, fc] - 1
    gr_f, gc_f = ridx[0][fr, fc], ridx[1][fr, fc]
    gx_f, gy_f = g.ox + (gc_f + 0.5) * g.res, g.oy + (gr_f + 0.5) * g.res
    ok = ((reach_dist[fr, fc] * g.res <= p.max_reach)
          & (np.hypot(gx_f - robot[0], gy_f - robot[1]) >= p.min_goal))
    for b in blacklist:                                   # a spot that failed is not tried again; the
        ok &= np.hypot(gx_f - b[0], gy_f - b[1]) >= p.blacklist_r     # opening's other spots still are
    if len(reached) or len(passed):
        fx_f, fy_f = g.ox + (fc + 0.5) * g.res, g.oy + (fr + 0.5) * g.res
        for b in reached:                                 # what the lidar didn't clear from a spot the robot stood on,
            ok &= np.hypot(fx_f - b[0], fy_f - b[1]) >= p.reached_r      # and the spot itself
            ok &= np.hypot(gx_f - b[0], gy_f - b[1]) >= SPOT_R
        for b in passed:
            ok &= np.hypot(fx_f - b[0], fy_f - b[1]) >= PASSED_R
            ok &= np.hypot(gx_f - b[0], gy_f - b[1]) >= SPOT_R
    d_mid = (fr - cen[lab_f, 0]) ** 2 + (fc - cen[lab_f, 1]) ** 2
    d_mid[~ok] = np.inf
    order = np.lexsort((d_mid, lab_f))                     # by cluster, then nearest its middle first
    labs, first = np.unique(lab_f[order], return_index=True)
    pick = dict(zip(labs.tolist(), order[first].tolist()))
    # the walk from the robot over its reachable floor (doors cost more): the order of the goals
    nodes = passable & np.isin(lab, ids)
    if nodes[rr, rc]:
        src = (rr, rc)
    else:
        _, nidx = ndimage.distance_transform_edt(~nodes, return_indices=True)
        src = (int(nidx[0][rr, rc]), int(nidx[1][rr, rc]))
    home = None
    if g.inside(sr, sc) and nodes.any():
        if nodes[sr, sc]:
            home = (sr, sc)
        else:                                             # the start next to a wall: its nearest floor cell, if close
            hd, hidx = ndimage.distance_transform_edt(~nodes, return_indices=True)
            if hd[sr, sc] * g.res <= p.near:
                home = (int(hidx[0][sr, sc]), int(hidx[1][sr, sc]))
    door = door_cells(g, nodes, wall_dist) if nodes.any() else None
    gm, gidx = _door_graph(g, nodes, wall_dist, home, door) if nodes.any() else (None, None)
    own_seg = own = done_frac = None
    if ROOM_COMMIT and door is not None:
        a = room_xy if room_xy is not None else robot[:2]
        own_seg, own, here = _room_at(g, nodes, door, src, g.cell(a[0], a[1]))
        if not own_seg.any():                             # no room to be found (in a corridor, the last room far):
            own_seg = own = None                          # no room rule this plan (else every goal "left" a room of
            info["room_xy"] = None                        # 0 m², and the open-plan rooms were never done: rd4)
        else:                                             # the room's spot on the robot's floor cell (src), never a
            info["room_xy"] = g.xy(*src) if here else tuple(a[:2])    # spot off the floor that names no room
        if len(done):
            dm = _done_mask(g, done)
            done_frac = ndimage.sum_labels(frontier & dm, flab, index=np.arange(1, n + 1)) / np.maximum(
                ndimage.sum_labels(frontier, flab, index=np.arange(1, n + 1)), 1)
    walk = np.full(d.shape, np.inf)
    pred = None
    if gm is not None:
        from scipy.sparse.csgraph import dijkstra
        wd, pred = dijkstra(gm, directed=True, indices=int(gidx[src]), return_predecessors=True)
        walk[nodes] = wd
        node_rc = np.argwhere(nodes)                      # node index -> cell (np.nonzero's order, as gidx)
    best, best_cost, count = None, math.inf, 0
    best_own, own_cost = None, math.inf
    cands = []                                            # (cost, goal, goal cell) of every usable opening
    for k in range(n):
        size = float(sizes[k])
        if size < p.min_frontier:
            continue
        i = pick.get(k)
        if i is None or not math.isfinite(d_mid[i]):      # no usable goal: no floor near it, or only at the robot
            continue
        fx, fy = g.xy(int(fr[i]), int(fc[i]))
        if math.hypot(fx - start[0], fy - start[1]) > p.radius:
            continue
        if done_frac is not None and done_frac[k] >= 0.5 and size < DONE_KEEP:
            continue                                      # a pocket in a room already explored
        gx, gy = float(gx_f[i]), float(gy_f[i])
        count += 1
        w = float(walk[int(gr_f[i]), int(gc_f[i])])
        if not math.isfinite(w):                          # reached only from the start's side: the straight line, far
            w = math.hypot(gx - robot[0], gy - robot[1]) + 50.0
        cost = w - min(SIZE_BONUS * size, SIZE_BONUS_MAX)
        # ahead first only inside the robot's room; the next room is simply the nearest by the walk (Fernando: "once
        # we exhaust that room or reach a dead end go to the next closest frontier"; with the turn on the next room
        # too, hd2 picked rooms ahead across the house over the one behind: 315 s, 35 U-turns)
        in_own = own is not None and bool(own[int(gr_f[i]), int(gc_f[i])])
        turn = 0.0
        if (heading is not None and pred is not None and TURN_COST > 0 and math.isfinite(w)
                and (in_own or own is None)):
            turn = TURN_COST * _turn(g, robot, heading, pred, wd, node_rc, int(gidx[int(gr_f[i]), int(gc_f[i])]))
        yaw = math.atan2(fy - gy, fx - gx) if math.hypot(fx - gx, fy - gy) > 0.05 else robot[2]
        cands.append((cost + turn, (gx, gy, yaw), (int(gr_f[i]), int(gc_f[i]))))
        if cost + (turn if own is None else 0.0) < best_cost:
            best, best_cost = (gx, gy, yaw), cost + (turn if own is None else 0.0)
        if in_own and cost + turn < own_cost:
            best_own, own_cost = (gx, gy, yaw), cost + turn
    info["frontiers"] = count
    if own is not None:
        info["room_m2"] = round(float(own_seg.sum()) * g.res ** 2, 1)
        info["leaving"] = best_own is None and best is not None
        if best_own is not None:
            best = best_own
        elif info["leaving"]:
            info["room"] = _room_keys(g, own_seg, occ)
    if TOUR and len(cands) >= 2:
        best = _tour_first(g, gm, gidx, src, home, robot, sorted(cands, key=lambda c: c[0])[:TOUR_MAX])
    return best, info


def _turn(g: Grid, robot: tuple, heading: float, pred, wd, node_rc, k: int) -> float:
    """rad between heading and the walk to node k, its direction at TURN_LOOK along it (the goal itself if nearer)."""
    if k < 0:
        return 0.0
    while pred[k] >= 0 and wd[pred[k]] >= TURN_LOOK:     # back along the walk to its point TURN_LOOK from the robot
        k = pred[k]
    x, y = g.xy(int(node_rc[k][0]), int(node_rc[k][1]))
    if math.hypot(x - robot[0], y - robot[1]) < 0.2:
        return 0.0
    return abs(math.remainder(math.atan2(y - robot[1], x - robot[0]) - heading, 2 * math.pi))


def _room_at(g: Grid, nodes: np.ndarray, door: np.ndarray, robot_cell: tuple, anchor_cell: tuple):
    """The robot's room: nodes' floor split at the doors that join two pieces of at least MIN_ROOM_M2 (smaller pieces
    belong to the room they open off), the room under robot_cell or else the one at anchor_cell (or the nearest within
    1.5 m). Returns that room, the room with the small doors touching it (DOOR_PEEK_M2: a goal in one peeks through
    it), and whether the robot stands in it."""
    z = np.zeros(nodes.shape, bool)
    pieces, n = ndimage.label(nodes & ~door, structure=EIGHT)
    if n == 0:
        return z, z, False
    big = np.zeros(n + 1, bool)
    big[1:] = np.asarray(ndimage.sum_labels(nodes, pieces, index=np.arange(1, n + 1))) * g.res ** 2 >= MIN_ROOM_M2
    dl, nd = ndimage.label(door, structure=EIGHT)
    sep = np.zeros(nd + 1, bool)                          # door regions between two big pieces
    if nd:
        rows, cols = nodes.shape
        pairs = set()
        dr_, dc_ = np.nonzero(door)
        for a, b in ((0, 1), (1, 0), (0, -1), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            r1, c1 = dr_ + a, dc_ + b
            ok = (r1 >= 0) & (r1 < rows) & (c1 >= 0) & (c1 < cols)
            pl = pieces[r1[ok], c1[ok]]
            dd = dl[dr_[ok], dc_[ok]]
            m = (pl > 0) & big[pl]
            pairs.update(zip(dd[m].tolist(), pl[m].tolist()))
        cnt = np.zeros(nd + 1, int)
        for dlab, _ in pairs:
            cnt[dlab] += 1
        sep = cnt >= 2
    sep_m = sep[dl] & door
    rooms, _ = ndimage.label(nodes & ~sep_m, structure=EIGHT)
    lab = int(rooms[robot_cell]) if g.inside(*robot_cell) else 0
    here = lab > 0
    if not here:
        if g.inside(*anchor_cell) and rooms[anchor_cell]:
            lab = int(rooms[anchor_cell])
        else:
            dist, idx = ndimage.distance_transform_edt(rooms == 0, return_indices=True)
            for c in (anchor_cell, robot_cell):
                if g.inside(*c) and dist[c] * g.res <= 1.5:
                    lab = int(rooms[idx[0][c], idx[1][c]])
                    break
    if not lab:
        return z, z, False
    seg = rooms == lab
    sl, _ = ndimage.label(sep_m, structure=EIGHT)
    touch = np.unique(sl[ndimage.binary_dilation(seg, structure=EIGHT) & sep_m])
    touch = touch[touch > 0]
    if len(touch):
        area = np.asarray(ndimage.sum_labels(sep_m, sl, index=touch)) * g.res ** 2
        touch = touch[area <= DOOR_PEEK_M2]
    return seg, seg | np.isin(sl, touch), here


def _room_keys(g: Grid, seg: np.ndarray, occ: np.ndarray) -> set:
    """A room's cells as DONE_RES world keys: its floor grown DONE_REACH cells, not through walls, over its edges (the
    frontier behind its furniture lies near walls, off the robot's passable floor)."""
    if not seg.any():
        return set()
    grown = ndimage.binary_dilation(seg, structure=EIGHT, iterations=DONE_REACH, mask=~occ)
    r, c = np.nonzero(grown)
    kx = np.floor((g.ox + (c + 0.5) * g.res) / DONE_RES).astype(int)
    ky = np.floor((g.oy + (r + 0.5) * g.res) / DONE_RES).astype(int)
    return set(zip(kx.tolist(), ky.tolist()))


def _done_mask(g: Grid, done) -> np.ndarray:
    """The cells of g in the rooms left (DONE_RES world keys)."""
    k = np.array(list(done), int).reshape(-1, 2)
    rows, cols = g.data.shape
    kx = np.floor((g.ox + (np.arange(cols) + 0.5) * g.res) / DONE_RES).astype(int)
    ky = np.floor((g.oy + (np.arange(rows) + 0.5) * g.res) / DONE_RES).astype(int)
    x0, y0 = int(kx.min()), int(ky.min())
    box = np.zeros((int(ky.max()) - y0 + 1, int(kx.max()) - x0 + 1), bool)
    sel = k[(k[:, 0] >= x0) & (k[:, 0] - x0 < box.shape[1]) & (k[:, 1] >= y0) & (k[:, 1] - y0 < box.shape[0])]
    if not len(sel):
        return np.zeros((rows, cols), bool)
    box[sel[:, 1] - y0, sel[:, 0] - x0] = True
    return box[ky - y0][:, kx - x0]


def _tour_first(g: Grid, gm, idx, src: tuple, home, robot: tuple, cands: list) -> tuple:
    """The first goal of the shortest tour from the robot through every candidate (cost, goal, cell) and on to home
    (the drive home is part of the job; None: an open tour), over the walk's own graph gm (doors cost DOOR_COST back
    toward the start, DOOR_IN deeper in: rooms and branches are still finished first): nearest neighbour, then 2-opt. Greedy cheapest-next left openings behind across the house and came back for them (home Fast
    Explore, Nov 28: pa2's end bathroom 1 > living room > bedroom 1 > back hall > pantry > kitchen > living room >
    kitchen); the route order is frontier_exploration_ros2's (MRTSP) and FUEL's global tour idea."""
    from scipy.sparse.csgraph import dijkstra
    pts = [src] + [c[2] for c in cands] + ([home] if home is not None else [])
    srcs = [int(idx[p]) for p in pts]
    if gm is None or min(srcs) < 0:
        return cands[0][1]
    dist = dijkstra(gm, directed=True, indices=srcs)[:, srcs] * 1.0
    xy = [robot[:2]] + [c[1][:2] for c in cands] + ([g.xy(*home)] if home is not None else [])
    for a in range(len(pts)):                             # off the robot's floor: the straight line, far (as the walk)
        for b in range(len(pts)):
            if not math.isfinite(dist[a, b]):
                dist[a, b] = math.hypot(xy[a][0] - xy[b][0], xy[a][1] - xy[b][1]) + 50.0
    m = len(cands)
    end = m + 1 if home is not None else None
    left, seq = set(range(1, m + 1)), [0]
    while left:
        nxt = min(left, key=lambda j: dist[seq[-1], j])
        seq.append(nxt)
        left.discard(nxt)
    if end is not None:
        seq.append(end)

    def length(q):
        return sum(dist[q[k], q[k + 1]] for k in range(len(q) - 1))

    last = len(seq) - (1 if end is not None else 0)       # the robot (first) and home (last) stay put
    improved = True
    while improved:
        improved = False
        for a in range(1, last - 1):
            for b in range(a + 1, last):
                q = seq[:a] + seq[a:b + 1][::-1] + seq[b + 1:]
                if length(q) < length(seq) - 1e-6:
                    seq, improved = q, True
    return cands[seq[1] - 1][1]


def with_blocked(g: Grid, b: Grid | None) -> Grid:
    """g with b's occupied cells (both map frame, yaw 0; any resolutions) as walls: the height map's drops and floor
    obstacles (/floor_obstacles/grid). The lidar sees over a drop and maps the floor beyond it free: in the home world
    Explore sent the robot for the den's openings, 165 mm down, and the floor camera's drop held it at the doors until
    the jam check gave up (Nov 25, hm11). As walls, what lies past a drop is unreachable and its openings are skipped."""
    if b is None or not (b.data >= OCC_MIN).any():
        return g
    rows, cols = g.data.shape
    br = np.floor((g.oy + (np.arange(rows) + 0.5) * g.res - b.oy) / b.res).astype(int)
    bc = np.floor((g.ox + (np.arange(cols) + 0.5) * g.res - b.ox) / b.res).astype(int)
    ri, ci = (br >= 0) & (br < b.data.shape[0]), (bc >= 0) & (bc < b.data.shape[1])
    blocked = np.zeros(g.data.shape, bool)
    blocked[np.ix_(ri, ci)] = b.data[np.ix_(br[ri], bc[ci])] >= OCC_MIN
    if not blocked.any():
        return g
    d = g.data.copy()
    d[blocked] = 100
    return Grid(d, g.res, g.ox, g.oy)


def connected(g: Grid, a: tuple, b: tuple, discs=(), r: float = 0.0, clearance: float = 0.24) -> bool:
    """Can the robot get from a to b (x, y) on g's free space clear of walls, with discs (x, y) of radius r shut?
    (Explore's blocks must never cut the robot off from where it started.)"""
    occ = g.data >= OCC_MIN
    if discs:
        rows, cols = g.data.shape
        ys = g.oy + (np.arange(rows) + 0.5) * g.res
        xs = g.ox + (np.arange(cols) + 0.5) * g.res
        for dx, dy in discs:
            occ = occ | (((xs[None, :] - dx) ** 2 + (ys[:, None] - dy) ** 2) <= r * r)
    free = (g.data >= 0) & (g.data <= FREE_MAX) & ~occ
    ok = free & (ndimage.distance_transform_edt(~occ) * g.res >= clearance)
    cells = []
    for x, y in (a, b):
        rr, cc = g.cell(x, y)
        if not g.inside(rr, cc):
            return False
        if not ok[rr, cc]:                                # next to a wall: from the nearest clear cell
            if not ok.any():
                return False
            _, idx = ndimage.distance_transform_edt(~ok, return_indices=True)
            rr, cc = int(idx[0][rr, cc]), int(idx[1][rr, cc])
        cells.append((rr, cc))
    lab, _ = ndimage.label(ok, structure=EIGHT)
    return bool(lab[cells[0]] and lab[cells[0]] == lab[cells[1]])


def clearance_at(g: Grid, xy: tuple, reach: float = 1.0) -> float:
    """m from (x, y) to the nearest wall on g, looked for within reach (beyond: reach)."""
    r, c = g.cell(xy[0], xy[1])
    k = int(math.ceil(reach / g.res))
    r0, r1 = max(0, r - k), min(g.data.shape[0], r + k + 1)
    c0, c1 = max(0, c - k), min(g.data.shape[1], c + k + 1)
    if r0 >= r1 or c0 >= c1:
        return reach
    occ = np.argwhere(g.data[r0:r1, c0:c1] >= OCC_MIN)
    if occ.size == 0:
        return reach
    cy, cx = g.oy + (occ[:, 0] + r0 + 0.5) * g.res, g.ox + (occ[:, 1] + c0 + 0.5) * g.res
    # to the wall cell's near edge (the costmap's inflation counts from cells)
    return float(max(0.0, min(reach, np.min(np.hypot(cx - xy[0], cy - xy[1])) - 0.5 * g.res)))


def backout_path(g: Grid, trail: list, clear: float, max_len: float, min_len: float = 0.0) -> list:
    """The way back out of a tight spot: the robot's own trail (oldest first, its pose last), newest back, to the first
    point at least clear from walls and min_len of travel back, within max_len. The points to drive through, or []
    (none clear enough). The trail is where the robot's body has just been, so driving it backwards is free even past
    what the lidar can't see (a stool's legs: the floor camera marked them only once the robot stood beside them, Nov
    26, hm23), and with the pose off it still undoes the last motion (pinned on a ramp's jamb, hm30)."""
    path, run = [], 0.0
    for k in range(len(trail) - 2, -1, -1):
        run += math.hypot(trail[k][0] - trail[k + 1][0], trail[k][1] - trail[k + 1][1])
        if run > max_len:
            return []
        path.append(trail[k])
        if run >= min_len and clearance_at(g, trail[k]) >= clear:
            return path
    return []


def still_open(g: Grid, goal: tuple, radius: float = 0.8) -> bool:
    """Is there unknown space within radius of the goal (else it has been seen: pick the next frontier)?"""
    r, c = g.cell(goal[0], goal[1])
    k = int(math.ceil(radius / g.res))
    r0, r1 = max(0, r - k), min(g.data.shape[0], r + k + 1)
    c0, c1 = max(0, c - k), min(g.data.shape[1], c + k + 1)
    if r0 >= r1 or c0 >= c1:
        return False
    return bool((g.data[r0:r1, c0:c1] < 0).any())
