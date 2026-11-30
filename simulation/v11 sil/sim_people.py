"""People walking round the house and things dropped in the robot's way, for robustness tests of navigation and
mapping (Nov 28, Fernando: "people walking around, obstacles placed sporadically in the path"). No ROS.

  WalkGrid     where a person can walk: the house's static geoms at three heights (furniture legs, seats and beds,
               table tops), grown by a person's half width, the part joined to the robot's start (no den, no shut
               rooms); routes on a 0.1 m grid, shortened by line of sight.
  Person       one of the model's mocap people (robot_model._person: legs the lidar and the D435 see, no contacts).
               Wanders from room to room at a walking pace with pauses, or plays a scripted encounter: walks head-on
               down the robot's route, crosses it, or walks onto it and stands. Like a person, it stops for the robot
               when the robot is close ahead, and after a while steps round it.
  People       the people of a run and the truth about the robot near them and near the dropped things: the closest
               approach, contacts (the robot's body within a person's legs' reach, or touching a dropped thing) and
               whether the robot was driving into it then.

sim_world.World owns one (World.people) and steps it from its tick (every 5 ms of sim time); the bridge's control
port drives it (bridge_node.on_control: people, person_event, drop, undrop, stats).
"""

from __future__ import annotations

import heapq
import math

import numpy as np

R_ROBOT = 0.225          # m: the arm robot's outermost body (the bumper ring's outside, robot_export bumper 0.211 + 0.014)
R_PERSON = 0.16          # m: a person's legs' reach from their centre (legs 0.1 m either side, 6 cm round)
HALF_WIDTH = 0.22        # m: a person keeps this far from walls and furniture
STOP_AHEAD = 0.75        # m: a person stops when the robot's body is this close ahead of their own
SIDESTEP_AFTER = 2.5     # s stopped for the robot before stepping round it
FAULT_V = 0.15           # m/s: a contact with the robot driving at least this fast into the person / thing is its fault
COARSE = 0.10            # m: the route grid


class WalkGrid:
    def __init__(self, m, d, start_xy, area=(21.4, 21.4), res=0.05, keep_out=()):
        """keep_out: rectangles (x0, y0, x1, y1) nobody walks into (the den)."""
        from home import occupancy
        from scipy import ndimage as ndi
        occ = None
        for z in (0.15, 0.50, 0.73):                     # legs and walls; seats and beds; table tops
            g, x0, y0 = occupancy(m, d, res, z, area)
            occ = g if occ is None else occ | g
        self.x0, self.y0, self.res = x0, y0, res
        X = x0 + (np.arange(occ.shape[1]) + 0.5) * res
        Y = y0 + (np.arange(occ.shape[0]) + 0.5) * res
        for a, b, c, e in keep_out:
            occ[np.ix_((Y >= b) & (Y <= e), (X >= a) & (X <= c))] = True
        free = ndi.distance_transform_edt(~occ) * res > HALF_WIDTH
        self.free = free
        lab, _ = ndi.label(free)
        i, j = self.cell(start_xy)
        here = lab[i, j]
        if here == 0:                                    # the start inside a grown wall: the nearest free piece
            ii, jj = np.nonzero(lab)
            k = int(np.argmin((ii - i) ** 2 + (jj - j) ** 2))
            here = lab[ii[k], jj[k]]
        self.free = lab == here                          # fine grid: line of sight
        # the route grid: a coarse cell is walkable when all its fine cells are
        f = int(round(COARSE / res))
        h, w = (self.free.shape[0] // f) * f, (self.free.shape[1] // f) * f
        self.f = f
        self.cfree = self.free[:h, :w].reshape(h // f, f, w // f, f).all(axis=(1, 3))
        self.cells = np.argwhere(self.cfree)             # for random destinations

    def cell(self, xy):
        return (int(np.clip((xy[1] - self.y0) / self.res, 0, self.free.shape[0] - 1)),
                int(np.clip((xy[0] - self.x0) / self.res, 0, self.free.shape[1] - 1)))

    def walkable(self, xy) -> bool:
        return bool(self.free[self.cell(xy)])

    def nearest(self, xy, max_m: float = 1.5):
        """The walkable point nearest xy (within max_m), or None."""
        if self.walkable(xy):
            return (float(xy[0]), float(xy[1]))
        i, j = self.cell(xy)
        r = int(max_m / self.res)
        sub = self.free[max(0, i - r):i + r + 1, max(0, j - r):j + r + 1]
        ii, jj = np.nonzero(sub)
        if not len(ii):
            return None
        k = int(np.argmin((ii + max(0, i - r) - i) ** 2 + (jj + max(0, j - r) - j) ** 2))
        ci, cj = ii[k] + max(0, i - r), jj[k] + max(0, j - r)
        return (self.x0 + (cj + 0.5) * self.res, self.y0 + (ci + 0.5) * self.res)

    def random_point(self, rng):
        i, j = self.cells[int(rng.integers(len(self.cells)))]
        return (self.x0 + (j + 0.5) * COARSE, self.y0 + (i + 0.5) * COARSE)

    def line_free(self, a, b, blocked=None) -> bool:
        n = max(2, int(math.dist(a, b) / (self.res * 0.7)))
        for t in np.linspace(0.0, 1.0, n):
            p = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
            if not self.free[self.cell(p)] or (blocked is not None and blocked(p)):
                return False
        return True

    def route(self, a, b, blocked=None):
        """[(x, y), ...] from a to b (both snapped to walkable ground), or None. blocked(p): extra cells to avoid (the
        robot, when stepping round it)."""
        a, b = self.nearest(a), self.nearest(b)
        if a is None or b is None:
            return None
        if self.line_free(a, b, blocked):
            return [a, b]
        cf = self.cfree
        H, W = cf.shape

        def cc(p):
            return (int(np.clip((p[1] - self.y0) / COARSE, 0, H - 1)), int(np.clip((p[0] - self.x0) / COARSE, 0, W - 1)))

        def ctr(c):
            return (self.x0 + (c[1] + 0.5) * COARSE, self.y0 + (c[0] + 0.5) * COARSE)

        s, g = cc(a), cc(b)
        dist = {s: 0.0}
        prev = {}
        pq = [(math.dist(ctr(s), ctr(g)), 0.0, s)]
        steps = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        found = False
        while pq:
            _, dcur, c = heapq.heappop(pq)
            if c == g:
                found = True
                break
            if dcur > dist.get(c, math.inf):
                continue
            for di, dj, w in steps:
                n = (c[0] + di, c[1] + dj)
                if not (0 <= n[0] < H and 0 <= n[1] < W) or not (cf[n] or n == g):
                    continue
                if blocked is not None and blocked(ctr(n)):
                    continue
                nd = dcur + w * COARSE
                if nd < dist.get(n, math.inf):
                    dist[n], prev[n] = nd, c
                    heapq.heappush(pq, (nd + math.dist(ctr(n), ctr(g)), nd, n))
        if not found:
            return None
        cells = [g]
        while cells[-1] != s:
            cells.append(prev[cells[-1]])
        pts = [a] + [ctr(c) for c in reversed(cells[1:-1])] + [b]
        out = [pts[0]]                                   # shortened by line of sight
        k = 0
        while k < len(pts) - 1:
            j = len(pts) - 1
            while j > k + 1 and not self.line_free(pts[k], pts[j], blocked):
                j -= 1
            out.append(pts[j])
            k = j
        return out


class Person:
    def __init__(self, idx: int, mocap: int, grid: WalkGrid, rng, where=None):
        self.idx, self.mocap, self.g, self.rng = idx, mocap, grid, rng
        self.pos = np.array(where if where is not None else grid.random_point(rng), float)
        self.yaw = float(rng.uniform(-math.pi, math.pi))
        self.speed = float(rng.uniform(0.9, 1.3))
        self.path: list = []
        self.wait_until = 0.0
        self.stand_until = None        # a scripted stand at the path's end
        self.kind = "wander"
        self.stand = 0.0
        self.blocked_t = 0.0           # s stopped for the robot
        self.ignore_until = 0.0        # just stepped round the robot: walk on a moment before stopping again
        self.prev = None               # the position at the last tick (the truth's walking speed)

    def walk(self, path, speed=None, kind="wander", stand: float = 0.0):
        self.path = [np.array(p, float) for p in path[1:]] if path else []
        if speed is not None:
            self.speed = float(speed)
        self.kind, self.stand = kind, float(stand)
        self.blocked_t = 0.0

    def place(self, xy):
        self.pos = np.array(xy, float)

    def step(self, t: float, dt: float, robot_xy, robot_r: float = R_ROBOT):
        if not self.path:
            if t < self.wait_until:
                return
            if self.kind != "wander":                    # a scripted walk's end: stand there, then wander on
                self.wait_until = t + self.stand
                self.kind = "wander"
                return
            for _ in range(10):                          # wander: the next room
                r = self.g.route(self.pos, self.g.random_point(self.rng))
                if r and sum(math.dist(p, q) for p, q in zip(r, r[1:])) > 2.0:
                    self.walk(r, float(self.rng.uniform(0.9, 1.3)))
                    return
            self.wait_until = t + 2.0
            return
        to = self.path[0] - self.pos
        dist = float(np.linalg.norm(to))
        u = to / dist if dist > 1e-6 else np.array([math.cos(self.yaw), math.sin(self.yaw)])
        # the robot close ahead: stop; after a while step round it (or turn back where there's no way round)
        rel = np.asarray(robot_xy, float) - self.pos
        rd = float(np.linalg.norm(rel))
        clear = rd - robot_r - R_PERSON
        ahead = rel @ u > 0.0                            # anywhere in front of them: a person doesn't walk into it
        if ahead and (clear < 0.25 or (t >= self.ignore_until and clear < STOP_AHEAD)):
            self.blocked_t += dt
            if self.blocked_t > SIDESTEP_AFTER:
                goal = tuple(self.path[-1])
                rx, ry = float(robot_xy[0]), float(robot_xy[1])
                r = self.g.route(self.pos, goal, blocked=lambda p: math.hypot(p[0] - rx, p[1] - ry) < robot_r + 0.45)
                if r is None or len(r) < 2:              # no way round: somewhere else
                    r = self.g.route(self.pos, self.g.random_point(self.rng))
                    self.kind = "wander"
                if r:
                    self.path = [np.array(p, float) for p in r[1:]]
                self.blocked_t = 0.0
                self.ignore_until = t + 1.5
            return
        self.blocked_t = 0.0
        s = self.speed * dt
        if s >= dist:
            self.pos = self.path.pop(0)
            if not self.path and self.kind == "wander":  # arrived: a pause before the next room
                self.wait_until = t + float(self.rng.uniform(2.0, 8.0))
        else:
            self.pos = self.pos + u * s
        self.yaw = math.atan2(u[1], u[0])


class People:
    def __init__(self, m, d, mocaps, base_body: int, start_xy, keep_out=(), seed: int = 0):
        self.m, self.d = m, d
        self.mocaps = list(mocaps)
        self.base = base_body
        self.rng = np.random.default_rng(seed + 7100)
        self.grid = WalkGrid(m, d, start_xy, keep_out=keep_out)
        self.persons: list[Person] = []
        root = m.body_rootid[base_body]
        self.robot_geom = m.body_rootid[m.geom_bodyid] == root
        self.drops: dict = {}          # obstacle index -> dict(xy, t)
        self.obj_geom: dict = {}       # geom id -> obstacle index (set by World)
        self.prev_xy = None
        self.t_prev = None
        self.reset_stats()

    # -- who is in the house ---------------------------------------------------------------------------------------------
    def set_count(self, n: int, robot_xy):
        n = max(0, min(int(n), len(self.mocaps)))
        while len(self.persons) > n:
            p = self.persons.pop()
            self.d.mocap_pos[p.mocap] = (50.0 + 3 * p.idx, 50.0, 0.0)
        while len(self.persons) < n:
            k = len(self.persons)
            for _ in range(200):                         # start away from the robot
                xy = self.grid.random_point(self.rng)
                if math.dist(xy, robot_xy) > 3.0:
                    break
            self.persons.append(Person(k, self.mocaps[k], self.grid, self.rng, xy))
        self._pose_all()

    def event(self, kind: str, plan, robot_xy, idx: int | None = None, stand: float = 8.0, speed: float = 1.1) -> dict:
        """A scripted encounter on the robot's route (plan: world points from the robot onward):
          headon  a person appears on the route 4-6 m ahead and walks down it toward the robot and on past it
          cross   walks across the route 2.2 m ahead, from 1.6 m one side to 1.6 m the other
          stand   walks onto the route 2 m ahead (from 3 m to the side) and stands there `stand` s
        The person is the one given, or the one farthest from the robot."""
        if not self.persons:
            return dict(ok=False, message="no people in the house (people: n first)")
        pts = _resample(plan, 0.1)
        if len(pts) < 5:
            return dict(ok=False, message="route too short")
        arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
        p = self.persons[idx] if idx is not None else max(self.persons, key=lambda q: math.dist(q.pos, robot_xy))
        g = self.grid

        def at(s):
            k = int(np.clip(np.searchsorted(arc, s), 0, len(pts) - 1))
            return pts[k], pts[min(k + 1, len(pts) - 1)] - pts[max(k - 1, 0)]

        if kind == "headon":
            s0 = min(arc[-1], float(self.rng.uniform(4.0, 6.0)))
            if s0 < 2.5:
                return dict(ok=False, message=f"route only {arc[-1]:.1f} m")
            k0 = int(np.searchsorted(arc, s0))
            k1 = int(np.searchsorted(arc, 1.3))                 # down the route toward the robot, to 1.3 m from it
            back = [tuple(q) for q in pts[k0:k1:-5] if g.walkable(q)]
            if not back:
                return dict(ok=False, message="no walkable route for a head-on walk")
            u0 = pts[min(5, len(pts) - 1)] - pts[0]
            u0 = u0 / max(1e-6, float(np.linalg.norm(u0)))
            rx, ry = float(robot_xy[0]), float(robot_xy[1])
            tail = None
            for dist_b in (2.5, 1.8, 1.2):                      # then past the robot (round it) to behind it
                behind = g.nearest(tuple(np.asarray(robot_xy) - u0 * dist_b), 0.6)
                if behind is not None:
                    tail = g.route(back[-1], behind, blocked=lambda q: math.hypot(q[0] - rx, q[1] - ry) < R_ROBOT + 0.4)
                    if tail:
                        break
            path = back + list((tail or [])[1:])
            if len(path) < 2:
                return dict(ok=False, message="no walkable route for a head-on walk")
            p.place(path[0])
            p.walk(path, speed, kind="headon", stand=0.0)
        elif kind in ("cross", "stand"):
            s0 = min(arc[-1] * 0.8, 2.2 if kind == "cross" else 2.0)
            c, tang = at(s0)
            n = np.array([-tang[1], tang[0]]) / max(1e-6, float(np.linalg.norm(tang)))
            side = 1.0 if self.rng.random() < 0.5 else -1.0
            half = 1.6 if kind == "cross" else 3.0
            a, b = None, None
            for sgn in (side, -side):                            # a walkable start on one side
                for f in np.linspace(1.0, 0.4, 7):
                    q = c + sgn * half * f * n
                    if g.walkable(q) and g.line_free(tuple(q), tuple(c)):
                        a = tuple(q)
                        break
                if a is not None:
                    side = sgn
                    break
            cw = g.nearest(tuple(c), 0.4)
            if kind == "stand" and a is None and cw is not None and arc[-1] > 3.5:
                # no room beside it (a corridor): come down the route from farther on and stop on it
                k0, k1 = int(np.searchsorted(arc, min(arc[-1], 5.0))), int(np.searchsorted(arc, s0))
                back = [tuple(q) for q in pts[k0:k1:-5] if g.walkable(q)] + [cw]
                if len(back) >= 2:
                    p.place(back[0])
                    p.walk(back, speed, kind="stand", stand=stand)
                    a = "route"
            if a is None or cw is None:
                return dict(ok=False, message="no room beside the route there")
            if a == "route":
                pass
            elif kind == "cross":
                for f in np.linspace(1.0, 0.3, 8):
                    q = c - side * half * f * n
                    if g.walkable(q) and g.line_free(cw, tuple(q)):
                        b = tuple(q)
                        break
                path = [a, cw] + ([b] if b is not None else [])
                p.place(a)
                p.walk(path, speed, kind="cross", stand=1.0)
            else:
                p.place(a)
                p.walk([a, cw], speed, kind="stand", stand=stand)
        else:
            return dict(ok=False, message=f"no event {kind!r} (headon, cross, stand)")
        rec = dict(kind=kind, person=p.idx, t=round(float(self.d.time), 2), at=[round(float(v), 2) for v in p.pos])
        self.stats["events"].append(rec)
        self._pose_all()
        return dict(ok=True, **rec)

    # -- each tick -------------------------------------------------------------------------------------------------------
    def tick(self, robot_xy, dt: float):
        t = float(self.d.time)
        for p in self.persons:
            p.step(t, dt, robot_xy)
        self._pose_all()
        self._account(np.asarray(robot_xy, float), t, dt)

    def _pose_all(self):
        for p in self.persons:
            self.d.mocap_pos[p.mocap] = (float(p.pos[0]), float(p.pos[1]), 0.0)
            self.d.mocap_quat[p.mocap] = (math.cos(p.yaw / 2), 0.0, 0.0, math.sin(p.yaw / 2))

    # -- the truth --------------------------------------------------------------------------------------------------------
    def reset_stats(self):
        self.stats = dict(min_person_clear=None, person_contacts=[], person_near=0, obstacle_contacts=[],
                          events=[], drops=[], person_s_close=0.0, near=[])
        self._in_contact = set()
        self._near = {}
        self._obj_touch = {}                 # obstacle index -> the last time the robot touched it

    def _account(self, rxy, t, dt):
        v = np.zeros(2)
        if self.prev_xy is not None and dt > 0 and np.linalg.norm(rxy - self.prev_xy) < 0.1:   # not a teleport
            v = (rxy - self.prev_xy) / dt
        self.prev_xy = rxy.copy()
        s = self.stats
        for p in self.persons:
            rel = p.pos - rxy
            dist = float(np.linalg.norm(rel))
            clear = dist - R_ROBOT - R_PERSON
            if s["min_person_clear"] is None or clear < s["min_person_clear"]:
                s["min_person_clear"] = round(clear, 3)
            if clear < 0.3:
                s["person_s_close"] += dt
            into = float(v @ rel / dist) if dist > 1e-6 else 0.0
            if clear < 0.0 and p.idx not in self._in_contact:
                self._in_contact.add(p.idx)
                s["person_contacts"].append(dict(t=round(t, 2), person=p.idx, kind=p.kind,
                                                 robot_v=round(float(np.linalg.norm(v)), 2), into=round(into, 2),
                                                 robot_fault=into > FAULT_V, at=[round(float(x), 2) for x in rxy]))
            elif clear > 0.05:
                self._in_contact.discard(p.idx)
            pv = (p.pos - p.prev) / dt if dt > 0 and p.prev is not None else np.zeros(2)
            p.prev = p.pos.copy()
            if clear < 0.10 and p.idx not in self._near:
                self._near[p.idx] = rec = dict(t=round(t, 2), person=p.idx, kind=p.kind, min_clear=round(clear, 3),
                                               robot_v=round(float(np.linalg.norm(v)), 2), robot_into=round(into, 2),
                                               person_v=round(float(np.linalg.norm(pv)), 2),
                                               person_into=round(float(-pv @ rel / dist) if dist > 1e-6 else 0.0, 2))
                s["person_near"] += 1
                s["near"].append(rec)
            elif p.idx in self._near:
                rec = self._near[p.idx]
                if clear < rec["min_clear"]:             # the episode's closest moment and who was moving then
                    rec.update(min_clear=round(clear, 3), robot_v=round(float(np.linalg.norm(v)), 2),
                               robot_into=round(into, 2), person_v=round(float(np.linalg.norm(pv)), 2),
                               person_into=round(float(-pv @ rel / dist) if dist > 1e-6 else 0.0, 2))
                if clear > 0.25:
                    del self._near[p.idx]
        # the robot touching a dropped (or placed) thing
        d = self.d
        touching = set()
        for a, b in zip(d.contact.geom1[:d.ncon], d.contact.geom2[:d.ncon]):
            if self.robot_geom[a] and b in self.obj_geom:
                touching.add(self.obj_geom[b])
            elif self.robot_geom[b] and a in self.obj_geom:
                touching.add(self.obj_geom[a])
        for k in touching:                               # an episode: touches less than 0.5 s apart
            if t - self._obj_touch.get(k, -math.inf) > 0.5:
                s["obstacle_contacts"].append(dict(t=round(t, 2), obj=int(k),
                                                   robot_v=round(float(np.linalg.norm(v)), 2),
                                                   robot_fault=float(np.linalg.norm(v)) > FAULT_V,
                                                   at=[round(float(x), 2) for x in rxy]))
            self._obj_touch[k] = t

    def summary(self) -> dict:
        s = self.stats
        return dict(people=len(self.persons), min_person_clear=s["min_person_clear"],
                    person_contacts=s["person_contacts"], person_near=s["person_near"],
                    person_s_close=round(s["person_s_close"], 1), near=s["near"],
                    obstacle_contacts=s["obstacle_contacts"],
                    events=s["events"], drops=s["drops"],
                    persons=[dict(i=p.idx, xy=[round(float(v), 2) for v in p.pos], kind=p.kind) for p in self.persons])


def _resample(plan, step):
    pts = np.asarray(plan, float).reshape(-1, 2)
    if len(pts) < 2:
        return pts
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        L = float(np.linalg.norm(b - a))
        n = int(L / step)
        for k in range(1, n + 1):
            out.append(a + (b - a) * (k * step / L))
    return np.array(out)


def along(plan, s_from: float, lateral: float = 0.0):
    """The point s_from m along plan (world points), lateral m to its left, and the route's direction there."""
    pts = _resample(plan, 0.05)
    if len(pts) < 2:
        return None, None
    arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
    if arc[-1] < s_from:
        return None, None
    k = int(np.searchsorted(arc, s_from))
    k = min(max(k, 1), len(pts) - 2)
    tang = pts[k + 1] - pts[k - 1]
    tang = tang / max(1e-9, float(np.linalg.norm(tang)))
    n = np.array([-tang[1], tang[0]])
    return pts[k] + lateral * n, tang
