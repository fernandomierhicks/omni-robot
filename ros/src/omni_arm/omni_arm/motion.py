"""Joint-space motions for the arm (design.md 11): a list of waypoints played as smooth segments, each timed by its
slowest joint at a fraction of the STS3215's speed, sampled every cycle into goals for the servos. Straight lines of
the tool (down to a grasp, up from it) are waypoints from the IK every few mm.

Every segment is checked against the robot's keep-out volumes (kinematics.clear) before it plays; plan() goes through
a "high" waypoint when the straight segment isn't clear. That is all the planning this arm needs: its work happens in
front of the robot, on the floor or over the bin, and the robot's outline doesn't move. No unchecked motion plays:
plan_checked() refuses (with why), except one step out of a pose that already touches something; check_trajectory()
refuses an external trajectory whole rather than clipping it.
"""

from __future__ import annotations

import math

import numpy as np

from omni_arm.kinematics import ArmKinematics

SPEED_FRAC = 0.25              # of the servos' no-load speed (4.7 rad/s): the motions' joint speed cap, tasks' and
                               # manual moves' alike (Dec 8: the tidy's 0.5 swung up to the high pose too fast)
MIN_SEGMENT = 0.25             # s
JOG_MAX = math.radians(30.0)   # the largest jog of one joint at a time (the console's "by hand")


def smooth(s: float) -> float:
    """Quintic 0..1 with zero speed and acceleration at both ends."""
    s = min(1.0, max(0.0, s))
    return s * s * s * (10 + s * (-15 + 6 * s))


class Motion:
    """Waypoints q_0 (where the arm is) .. q_n, each segment timed so no joint passes speed * 1.875 (the quintic's
    peak over the mean)."""

    def __init__(self, waypoints, speed: np.ndarray, t0: float, min_segment: float = MIN_SEGMENT):
        self.q = [np.asarray(w, float) for w in waypoints]
        self.t = [t0]
        for a, b in zip(self.q[:-1], self.q[1:]):
            dur = max(min_segment, float(np.max(np.abs(b - a) / speed)) * 1.875)
            self.t.append(self.t[-1] + dur)

    @classmethod
    def timed(cls, times, waypoints) -> "Motion":
        """A motion whose times are already set (a planned preview, played as it was shown)."""
        m = cls.__new__(cls)
        m.q = [np.asarray(w, float) for w in waypoints]
        m.t = [float(x) for x in times]
        return m

    @property
    def t_end(self) -> float:
        return self.t[-1]

    def sample(self, t: float) -> np.ndarray:
        if t >= self.t[-1]:
            return self.q[-1].copy()
        k = max(0, int(np.searchsorted(self.t, t, side="right")) - 1)
        s = smooth((t - self.t[k]) / (self.t[k + 1] - self.t[k]))
        return self.q[k] + s * (self.q[k + 1] - self.q[k])

    def done(self, t: float) -> bool:
        return t >= self.t[-1]


class Linear:
    """Straight lines between waypoints at given times (t[0] is the start), held at the last: a FollowJointTrajectory
    goal's points. omni_cpp's arm_driver plays the same."""

    def __init__(self, times, waypoints):
        self.t = [float(x) for x in times]
        self.q = [np.asarray(w, float) for w in waypoints]

    @property
    def t_end(self) -> float:
        return self.t[-1]

    def done(self, t: float) -> bool:
        return t >= self.t[-1]

    def sample(self, t: float) -> np.ndarray:
        if t >= self.t[-1]:
            return self.q[-1].copy()
        k = max(i for i in range(len(self.t)) if self.t[i] <= t) if t >= self.t[0] else 0
        a, b = (self.t[k], self.q[k]), (self.t[min(k + 1, len(self.t) - 1)], self.q[min(k + 1, len(self.t) - 1)])
        f = max(0.0, (t - a[0]) / max(1e-6, b[0] - a[0]))
        return a[1] + f * (b[1] - a[1])


def speeds(kin: ArmKinematics, frac: float = SPEED_FRAC) -> np.ndarray:
    return np.full(6, kin.cfg.servos["speed"] * frac)


def cap_speed(m, vmax: float | None) -> float:
    """Slow a motion (Motion or Linear) in place so no joint passes vmax (rad/s), and return how much longer it got
    (1.0: unchanged). Dec 14 (Fernando: "tie arm speeds to speed limits", crawl = 20%): the speed mode's arm speed caps
    every motion the brain sends, the task's own copy changed with it (as MotionSync's shift) so the task and the driver
    keep one timeline. A quintic segment peaks at 1.875 x its mean: each too-fast one is stretched alone. A straight
    line's points are spaced evenly in time: it is stretched whole, keeping its pace even."""
    t, q = m.t, m.q
    if vmax is None or vmax <= 0.0 or len(t) < 2:
        return 1.0
    peak = 1.0 if isinstance(m, Linear) else 1.875
    need = [float(np.max(np.abs(np.asarray(b) - np.asarray(a)))) * peak / vmax for a, b in zip(q[:-1], q[1:])]
    dts = [b - a for a, b in zip(t[:-1], t[1:])]
    if all(n <= dt + 1e-9 for n, dt in zip(need, dts)):
        return 1.0
    total = t[-1] - t[0]
    if peak == 1.0:
        k = max(n / dt for n, dt in zip(need, dts) if dt > 0) if any(dt > 0 for dt in dts) else 1.0
        m.t = [t[0] + k * (x - t[0]) for x in t]
    else:
        new = [t[0]]
        for n, dt in zip(need, dts):
            new.append(new[-1] + max(dt, n))
        m.t = new
    return (m.t[-1] - m.t[0]) / total if total > 0 else 1.0


def line(kin: ArmKinematics, q0, p1, approach, yaw=None, step: float = 0.005):
    """Waypoints moving the tool in a straight line from where q0 has it to p1 (the fingers along approach), or None
    if some point has no IK solution. The gripper keeps q0's."""
    p0 = kin.tool(q0)[:3, 3]
    n = max(1, int(math.ceil(np.linalg.norm(np.asarray(p1) - p0) / step)))
    out, q = [], np.asarray(q0, float).copy()
    for s in np.linspace(0, 1, n + 1)[1:]:
        qq = kin.ik(p0 + s * (np.asarray(p1) - p0), approach, yaw, seed=q)
        if qq is None:
            return None
        qq[5] = q0[5]
        out.append(qq)
        q = qq
    return out


def plan(kin: ArmKinematics, q0, q1, via=None, **clear_kw):
    """[q0, (waypoints,) q1] with every segment clear, or None. Tries the straight segment, then through one of via
    (a pose, or a list of them: "ready", "high"), then through two of them in either order."""
    from itertools import permutations
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    vias = [] if via is None else ([via] if np.ndim(via) == 1 else list(via))
    vias = [np.asarray(v, float).copy() for v in vias]
    for v in vias:
        v[5] = q0[5]
    for path in [[]] + [[v] for v in vias] + [list(p) for p in permutations(vias, 2)]:
        pts = [q0] + path + [q1]
        if all(kin.path_clear(a, b, **clear_kw)[0] for a, b in zip(pts[:-1], pts[1:])):
            return pts
    return None


def plan_checked(kin: ArmKinematics, q0, q1, via=None, **clear_kw):
    """(path, why): plan()'s, or None and why there's no checked way. The one exception is a start that touches
    something (dropped limp, pushed), as jog's: its first step goes out to a via that is clear, the rest is checked."""
    path = plan(kin, q0, q1, via, **clear_kw)
    if path is not None:
        return path, ""
    ok, why = kin.clear(q0, **clear_kw)
    if ok:
        return None, "no clear path from here"
    q0 = np.asarray(q0, float)
    for v in ([] if via is None else ([via] if np.ndim(via) == 1 else list(via))):
        v = np.asarray(v, float).copy()
        v[5] = q0[5]
        if kin.clear(v, **clear_kw)[0]:
            rest = plan(kin, v, q1, via, **clear_kw)
            if rest is not None:
                return [q0] + rest, f"recovering: it touches the {why}"
    return None, f"it touches the {why} and no clear way out"


def plan_free(kin: ArmKinematics, q0, q1, seed: int = 0, time_limit: float = 3.0, step: float = 0.2,
              shortcuts: int = 120, **clear_kw):
    """A clear joint-space path q0 -> q1 anywhere in the joints' ranges (RRT-Connect on the five arm joints, the
    gripper held at q0's until the last segment), shortened by straight shortcuts; None if none in time_limit s.
    Seeded: the same request from the same pose gives the same path (a preview is what plays)."""
    import time
    rng = np.random.default_rng(seed)
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    goal = q1.copy()
    goal[5] = q0[5]
    if not kin.clear(q0, **clear_kw)[0] or not kin.clear(goal, **clear_kw)[0]:
        return None
    lo, hi = kin.lo.copy(), kin.hi.copy()

    def edge(a, b):
        return kin.path_clear(a, b, **clear_kw)[0]

    trees = [([q0], [-1]), ([goal], [-1])]
    t_end = time.monotonic() + time_limit

    def nearest(tree, q):
        Q = np.array(tree[0])
        return int(np.argmin(np.sum(np.abs(Q[:, :5] - q[:5]), axis=1)))

    def extend(tree, q, greedy: bool):
        """Step tree toward q (one step, or until blocked); the index of the last node added, or None."""
        k = nearest(tree, q)
        last = None
        while True:
            a = tree[0][k]
            d = q - a
            d[5] = 0.0
            n = float(np.max(np.abs(d[:5])))
            if n < 1e-6:
                return k                                 # reached q
            b = a + d * min(1.0, step / n)
            if not edge(a, b):
                return last
            tree[0].append(b)
            tree[1].append(k)
            k = last = len(tree[0]) - 1
            if not greedy:
                return last

    def trace(tree, k):
        out = []
        while k != -1:
            out.append(tree[0][k])
            k = tree[1][k]
        return out

    a, b = trees
    path = None
    while time.monotonic() < t_end:
        q = rng.uniform(lo, hi)
        q[5] = q0[5]
        ka = extend(a, q, greedy=False)
        if ka is None:
            a, b = b, a
            continue
        kb = extend(b, a[0][ka], greedy=True)
        if kb is not None and np.max(np.abs(b[0][kb][:5] - a[0][ka][:5])) < 1e-6:
            pa, pb = trace(a, ka), trace(b, kb)
            path = (pa[::-1] + pb[1:]) if a is trees[0] else (pb[::-1] + pa[1:])
            break
        a, b = b, a
    if path is None:
        return None
    path = shortcut(kin, path, rng, shortcuts, **clear_kw)
    if not np.allclose(path[-1], q1):
        if not kin.path_clear(path[-1], q1, **clear_kw)[0]:
            return None
        path.append(q1.copy())
    return path


def shortcut(kin: ArmKinematics, path, rng=None, iters: int = 120, **clear_kw):
    """path with stretches replaced by straight segments where those are clear, then waypoints dropped that a straight
    segment past them makes unneeded."""
    rng = rng or np.random.default_rng(0)
    path = [np.asarray(q, float) for q in path]
    for _ in range(iters):
        if len(path) < 3:
            break
        i, j = sorted(rng.choice(len(path), 2, replace=False))
        if j - i < 2:
            continue
        if kin.path_clear(path[i], path[j], **clear_kw)[0]:
            path = path[:i + 1] + path[j:]
    k = 1
    while k < len(path) - 1:
        if kin.path_clear(path[k - 1], path[k + 1], **clear_kw)[0]:
            del path[k]
        else:
            k += 1
    return path


def plan_any(kin: ArmKinematics, q0, q1, via=None, seed: int = 0, time_limit: float = 3.0, **clear_kw):
    """(path, how, why): the straight segment or through the named vias (plan_checked, the planner every task uses),
    else a free search (plan_free); the start-touching recovery as plan_checked. how: "direct" | "via" | "search" |
    "recovering"; path None and why when there is no clear way."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    ok, why = kin.clear(q1, **clear_kw)
    if not ok:
        return None, "", f"the goal hits the {why}"
    path, why = plan_checked(kin, q0, q1, via, **clear_kw)
    if path is not None:
        return path, ("recovering" if why else "direct" if len(path) == 2 else "via"), why
    if kin.clear(q0, **clear_kw)[0]:
        path = plan_free(kin, q0, q1, seed=seed, time_limit=time_limit, **clear_kw)
        if path is not None:
            return path, "search", ""
        return None, "", "no clear path found (the search gave up)"
    return None, "", why


def pose_line(kin: ArmKinematics, q0, p1, pitch1: float, roll1: float, step: float = 0.004,
              ang_step: float = math.radians(2.0), max_jump: float = 0.25, **clear_kw):
    """Waypoints moving the tool in a straight line from where q0 has it to p1, its pitch and roll turning evenly on
    the way (pose / ik_pose terms), every step checked clear; (waypoints, "") or (None, why). The gripper keeps
    q0's. Refused rather than bent: a point out of reach, a joint that would jump (a posture flip near a
    singularity), or a step into the robot, the floor or the arm itself."""
    q0 = np.asarray(q0, float)
    p0, pi0, ro0 = kin.pose(q0)
    p1 = np.asarray(p1, float)
    dro = math.remainder(roll1 - ro0, 2 * math.pi)
    n = max(1, int(math.ceil(max(np.linalg.norm(p1 - p0) / step, abs(pitch1 - pi0) / ang_step, abs(dro) / ang_step))))
    out, q = [], q0.copy()
    for s in np.linspace(0.0, 1.0, n + 1)[1:]:
        qq = kin.ik_pose(p0 + s * (p1 - p0), pi0 + s * (pitch1 - pi0), ro0 + s * dro, seed=q)
        if qq is None:
            return None, f"out of reach {round(100 * s)}% of the way"
        if np.max(np.abs(qq[:5] - q[:5])) > max_jump:
            return None, f"a joint would jump {round(100 * s)}% of the way (a posture flip)"
        qq[5] = q0[5]
        ok, why = kin.path_clear(q, qq, **clear_kw)
        if not ok:
            return None, f"it would hit the {why} {round(100 * s)}% of the way"
        out.append(qq)
        q = qq
    return out, ""


def timed_line(kin: ArmKinematics, q0, waypoints, t0: float, lin_speed: float, frac: float = SPEED_FRAC):
    """Times for a straight-line motion [q0] + waypoints (evenly spaced along the tool's line) played as straight
    joint segments (the driver's LINEAR): the whole line on one quintic, so it starts and stops smoothly and doesn't
    pause at each waypoint; lasts the longer of the tool's length at lin_speed (m/s) and the slowest joint at frac of
    the servos' speed. (times, waypoints)."""
    pts = [np.asarray(q0, float)] + [np.asarray(w, float) for w in waypoints]
    P = np.array([kin.tool(q)[:3, 3] for q in pts])
    length = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))
    travel = np.sum(np.abs(np.diff(np.array(pts), axis=0)), axis=0)
    dur = max(MIN_SEGMENT, 1.875 * length / max(1e-3, lin_speed),
              1.875 * float(np.max(travel / (kin.cfg.servos["speed"] * frac))))
    n = len(pts) - 1
    times = [t0]
    for k in range(1, n + 1):
        lo, hi = 0.0, 1.0                                # the time at which the quintic reaches k / n
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if smooth(mid) < k / n else (lo, mid)
        times.append(t0 + dur * 0.5 * (lo + hi))
    return times, pts


def check_trajectory(kin: ArmKinematics, q0, joint_names, points, max_speed: float | None = None):
    """A FollowJointTrajectory goal checked before it plays, from q0 (where the arm is commanded): (times, waypoints)
    starting (0, q0), or (None, why). points: (t from start, positions in joint_names' order). Nothing is clipped: a
    goal outside a range, faster than the servos (max_speed rad/s, default their no-load speed) or into the robot's
    keep-outs is refused whole."""
    names = list(joint_names)
    if not names or len(set(names)) != len(names) or not set(names) <= set(kin.cfg.joints):
        return None, f"joint names {names}"
    idx = [kin.cfg.joints.index(n) for n in names]
    vmax = kin.cfg.servos["speed"] if max_speed is None else max_speed
    q0 = np.asarray(q0, float)
    times, wps = [0.0], [q0.copy()]
    for k, (t, pos) in enumerate(points):
        if len(pos) != len(names) or not all(math.isfinite(float(x)) for x in (t, *pos)):
            return None, f"point {k}: {len(pos)} positions for {len(names)} joints, or not finite"
        q = wps[-1].copy()
        q[idx] = np.asarray(pos, float)
        if np.any(q < kin.lo - 1e-6) or np.any(q > kin.hi + 1e-6):
            return None, f"point {k}: outside a joint's range"
        dt, dq = float(t) - times[-1], float(np.max(np.abs(q - wps[-1])))
        if dt <= 0.0:
            if dt == 0.0 and dq < 1e-3:                    # a repeated point (MoveIt's start state): nothing to play
                continue
            return None, f"point {k}: time {float(t):.3f} s doesn't follow {times[-1]:.3f} s"
        if dq / dt > vmax:
            return None, f"point {k}: {dq / dt:.2f} rad/s, over {vmax:.2f}"
        times.append(float(t))
        wps.append(q)
    kw = dict(allow_bin=not kin.clear(q0)[0] and kin.clear(q0, allow_bin=True)[0])     # from the bin: as jog
    for k, (a, b) in enumerate(zip(wps[:-1], wps[1:])):
        ok, why = kin.path_clear(a, b, **kw)
        if not ok:
            return None, f"segment {k}: it would hit the {why}"
    return times, wps


def jog(kin: ArmKinematics, q_start, joint: int, delta: float, base=None):
    """One joint moved by delta (at most JOG_MAX, kept in its range) from base (default q_start, where the arm is
    sent now; a jog still playing passes its end so clicks add up): (target, "") with the move q_start -> target
    clear, else (None, why). An arm that starts in the bin's box (at the drop) may move in it; one that starts
    touching something (dropped limp, pushed) may step to any clear pose, to get out."""
    q0 = np.asarray(q_start, float)
    q1 = np.asarray(q0 if base is None else base, float).copy()
    d = max(-JOG_MAX, min(JOG_MAX, float(delta)))
    q1[joint] = float(np.clip(q1[joint] + d, kin.lo[joint], kin.hi[joint]))
    if np.allclose(q1, q0, atol=1e-6):
        return None, "at the end of its range"
    kw = dict(allow_bin=not kin.clear(q0)[0] and kin.clear(q0, allow_bin=True)[0])
    ok, why = kin.path_clear(q0, q1, **kw) if kin.clear(q0, **kw)[0] else kin.clear(q1, **kw)
    return (q1, "") if ok else (None, f"it would hit the {why}")
