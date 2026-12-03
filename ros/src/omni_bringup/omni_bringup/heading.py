"""Which way the robot faces while Nav2 drives it (the console's "Driving" choice). No ROS here; heading_node runs it.

Nav2's controller (MPPI, Omni model) moves the base along the path with whatever heading suits it, and its footprint
is a circle, so the heading never matters for collisions. This changes only the turn rate:
  agnostic   Nav2's own turn rate (passed straight through: Nav2 as before)
  forward    the face turns toward the direction of travel
  axis       the body axis nearest the direction of travel turns onto it (front, back or a side: at most 45 deg),
             held while the course stays within 45 deg + axis_hold (Nov 27, Fast mode on a full map: the X4 is
             fastest along a body axis, 3.68 m/s against 2.6 at 45 deg, and turning at speed takes wheel speed; the
             face turned 540-600 deg for an 89 deg change of course from the family room to the kitchen). Else as
             forward: square crossings, the goal's heading over the last `settle`
  spinning   it spins at spin_rate while it travels
Near the goal (path distance under `handback`) it hands the turn back to Nav2, which settles the goal's heading;
forward also hands it back while the robot is slow (its direction of travel means nothing then). When the plan gives
the goal's heading (on_plan's goal_yaw: NavFn's last pose carries the goal's orientation), forward instead turns the
face from the course to the goal's heading over the last `settle` of the path and keeps the turn to the end: Nav2
(MPPI, its TwirlingCritic) turned the robot in place at ~0.5 rad/s after it arrived, 3-5 s a goal with the face half a
turn off (world:=course Go To tours, Nov 27).

The firmware turns each CMD's body-frame velocity into a world-frame target with its yaw at every 1 kHz tick
(firmware.cpp DRIVE_VEL_BODY), so a body-frame command held while the robot turns sweeps the target round with it
(at 2 rad/s, 0.1 rad in one of Nav2's 50 ms periods). The shaper keeps Nav2's velocity in the odom frame and turns it
back into the body frame at its own rate (50 Hz) with the yaw predicted for the middle of the time the firmware will
hold it (`lead`, the path's latency to the firmware, plus half a period), so the robot keeps its course while it turns:
in the test's loop, spinning at 120 deg/s over 4 m, 41 cm off the line with Nav2's command as it is, 1 cm shaped.

Square crossings (Nov 27, Fernando: ridges and steps met by the big wheels, not a small roller head on): an X4 wheel
whose axle points at an edge meets it on its small rollers and can't climb (studies/step_climb.py: above 15 mm the
diagonals fail, square to the edge it climbs 50-60 mm). With the floor's edges given (set_edges, the odom frame: the
map's edges and the ridges the height map sees on the path, heading_node), an edge at least cross_height high within
cross_reach of the robot, or ahead along its course within cross_time (at least cross_min), turns the body so the
edge's normal lies on a body axis, the one nearest the mode's own wish (forward: facing it): every wheel then meets it
at 45 deg, half rolling. It comes before every other wish (forward, spinning, the goal's heading); agnostic passes
Nav2 through untouched. The sim's Python base controller does the same with mapped edges (robot.py _terrain).

The course is the path's, not the command's (Dec 2): with the path being driven given (set_path, the odom frame:
heading_node gives the follower's racing line for the current goal, else NavFn's plan) and the robot within
`path_reach` of it, forward and axis face the path's chord from the nearest point `course_look` m on; without one,
Nav2's velocity low-passed in the odom frame (`course_tau`). The follower's velocity carries its correction back onto
the line, and the pose it corrects from steps with every slam_toolbox match (map -> odom: median 1.6 cm, p95 8 cm,
every ~0.16 s in the home at 0.8 m/s), so its direction swung 10-40 deg within a second and the face chased it at
1-2 rad/s: the wiggle on the way to a goal, worst slow (the same sideways correction is a bigger angle). A chord
0.6 m long moves ~1 deg for a 1 cm step. The translation still follows each command.

Braking for the goal (Nov 27, every mode, agnostic too): the translation is capped at the speed that stops at the
goal, sqrt(2 goal_brake (d - goal_margin)) with d the path left, never under goal_v_min. Arriving at 2 m/s down the
course's 16 m hall in Fast mode the robot stopped 0.10 m past its own pose (Nav2's goal checker had passed).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

MODES = ("agnostic", "forward", "axis", "spinning")


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _seg_dist(px: float, py: float, e) -> float:
    dx, dy = e[2] - e[0], e[3] - e[1]
    l2 = dx * dx + dy * dy
    u = min(1.0, max(0.0, ((px - e[0]) * dx + (py - e[1]) * dy) / l2)) if l2 > 1e-12 else 0.0
    return math.hypot(px - e[0] - u * dx, py - e[1] - u * dy)


def ramp(x: float, lo: float, hi: float) -> float:
    """0 at or below lo, 1 at or above hi, linear between."""
    return min(1.0, max(0.0, (x - lo) / (hi - lo)))


@dataclass
class HeadingConfig:
    mode: str = "agnostic"
    spin_rate: float = math.radians(120.0)   # rad/s, spinning (negative: clockwise)
    turn_max: float = math.radians(90.0)     # rad/s, forward's top turn rate (the console's Go To turn rate)
    yaw_accel: float = 3.2                   # rad/s^2, as the velocity smoother's
    gain: float = 3.0                        # 1/s, forward: turn rate per rad of heading error
    lead: float = 0.03                       # s from here to the firmware acting on it (est: mode manager + link)
    period: float = 0.02                     # s between our commands: each is aimed at the middle of its hold
    handback: tuple = (0.4, 0.9)             # m of path left: Nav2's turn rate at the first, ours from the second
    slow: tuple = (0.08, 0.2)                # m/s, forward: Nav2's turn rate at the first, ours from the second
    stale: float = 0.3                       # s without Nav2's command: stop publishing (the mode manager stops)
    plan_stale: float = 3.0                  # s without a plan (Nav2 replans at 1 Hz): the goal distance is unknown
    settle: tuple = (0.5, 2.5)               # m of path left, forward with the goal's heading known: the face on the
                                             # goal's heading at the first, on the course from the second
    cross: bool = True                       # square crossings (module notes)
    cross_height: float = 0.008              # m: edges at least this high
    cross_reach: float = 0.25                # m from the robot's centre (the wheels' outline, 0.146 + 0.07 + 0.03)
    cross_time: float = 0.8                  # s of its course ahead
    cross_min: float = 0.6                   # m: at least this far ahead
    goal_brake: float = 1.5                  # m/s^2: braking for the goal (module notes); 0 = off
    goal_margin: float = 0.05                # m short of the goal it plans to stop
    goal_v_min: float = 0.15                 # m/s: the cap never goes below (Nav2 settles the last bit)
    axis_hold: float = math.radians(10.0)    # rad: axis keeps its body axis while the course is within 45 deg + this
    course_tau: float = 0.5                  # s: without a path, Nav2's velocity low-passed in the odom frame (0: raw)
    course_look: float = 0.6                 # m: with a path, the course is its chord this far on from the nearest
    course_look_time: float = 0.6            # point (or this many s of the speed, if longer) ...
    path_reach: float = 0.75                 # m: ... while the robot is within this of the path


class HeadingShaper:
    def __init__(self, cfg: HeadingConfig | None = None):
        self.cfg = cfg or HeadingConfig()
        self.v_odom = None              # Nav2's velocity in the odom frame (x, y), its turn rate, when it came
        self.v_course = None            # v_odom low-passed (course_tau): the course forward and axis face
        self.w_nav = 0.0
        self.t_cmd = None
        self.odom = None                # (t, yaw, wz) of the latest odometry
        self.travelled = 0.0            # odometry path length, for the goal distance between plans
        self._xy = None
        self.plan = None                # (t, path length, travelled at that time)
        self.goal_yaw = None            # the goal's heading (odom frame), when the plan gave it
        self.edges = []                 # [(ax, ay, bx, by, height)] in the odom frame (square crossings)
        self.path = []                  # [(x, y)] the path being driven, odom frame (the course; empty: none)
        self.w_out = 0.0                # the turn rate last sent, and when
        self.axis_q = None              # axis: which quarter turn off the course the body holds (None: none yet)
        self.t_out = None

    # -- inputs ---------------------------------------------------------------------------------------------------
    def on_odom(self, t: float, x: float, y: float, yaw: float, wz: float):
        if self._xy is not None:
            self.travelled += math.hypot(x - self._xy[0], y - self._xy[1])
        self._xy = (x, y)
        self.odom = (t, yaw, wz)

    def on_plan(self, t: float, length: float, goal_yaw: float | None = None):
        self.plan = (t, length, self.travelled)
        self.goal_yaw = goal_yaw

    def set_edges(self, edges):
        self.edges = [tuple(float(v) for v in e) for e in edges]

    def set_path(self, pts):
        """The path being driven (odom frame): forward and axis face its way ahead."""
        self.path = [(float(x), float(y)) for x, y in pts]

    def path_course(self) -> float | None:
        """The path's way ahead (odom, rad): the chord from the robot's nearest point on it to course_look m (or
        course_look_time s of the speed) on; None without a path, off it (path_reach) or at its end."""
        P, cfg = self.path, self.cfg
        if len(P) < 2 or self._xy is None:
            return None
        x, y = self._xy
        best, seg, fu = 1e18, 0, 0.0
        for j in range(len(P) - 1):
            ax, ay = P[j]
            ex, ey = P[j + 1][0] - ax, P[j + 1][1] - ay
            l2 = ex * ex + ey * ey
            u = min(1.0, max(0.0, ((x - ax) * ex + (y - ay) * ey) / l2)) if l2 > 1e-12 else 0.0
            d = math.hypot(ax + u * ex - x, ay + u * ey - y)
            if d < best:
                best, seg, fu = d, j, u
        if best > cfg.path_reach:
            return None
        fx = P[seg][0] + fu * (P[seg + 1][0] - P[seg][0])
        fy = P[seg][1] + fu * (P[seg + 1][1] - P[seg][1])
        vx, vy = self.v_odom if self.v_odom is not None else (0.0, 0.0)
        left = max(cfg.course_look, math.hypot(vx, vy) * cfg.course_look_time)
        px, py = fx, fy
        j = seg + 1
        while j < len(P) and left > 0.0:
            dx, dy = P[j][0] - px, P[j][1] - py
            ln = math.hypot(dx, dy)
            if ln >= left:
                px, py, left = px + dx * left / ln, py + dy * left / ln, 0.0
            else:
                px, py, left = P[j][0], P[j][1], left - ln
            j += 1
        if math.hypot(px - fx, py - fy) < 0.15:
            return None
        return math.atan2(py - fy, px - fx)

    def on_cmd(self, t: float, vx: float, vy: float, wz: float):
        """Nav2's command (body frame). Returns what to publish now: the command itself when agnostic (or before any
        odometry), else the shaped one."""
        if self.cfg.mode == "agnostic" or self.odom is None:
            self.t_cmd = None
            k = self.goal_scale(t, math.hypot(vx, vy))
            return vx * k, vy * k, wz
        fresh = not self.active(t)
        if fresh:                                   # a new drive: take over from Nav2's rate, then ramp
            self.w_out, self.t_out = wz, t
            self.axis_q = None
        yaw = self.yaw_at(t)
        c, s = math.cos(yaw), math.sin(yaw)
        self.v_odom = (c * vx - s * vy, s * vx + c * vy)
        if fresh or self.v_course is None or self.cfg.course_tau <= 0.0:
            self.v_course = self.v_odom
        else:
            a = min(1.0, max(0.0, t - self.t_cmd) / self.cfg.course_tau)
            self.v_course = (self.v_course[0] + a * (self.v_odom[0] - self.v_course[0]),
                             self.v_course[1] + a * (self.v_odom[1] - self.v_course[1]))
        self.w_nav = wz
        self.t_cmd = t
        return self.step(t)

    # -- state ----------------------------------------------------------------------------------------------------
    def yaw_at(self, t: float) -> float:
        t0, yaw, wz = self.odom
        return yaw + wz * (t - t0)

    def goal_distance(self, t: float) -> float | None:
        if self.plan is None or t - self.plan[0] > self.cfg.plan_stale:
            return None
        return max(0.0, self.plan[1] - (self.travelled - self.plan[2]))

    def goal_scale(self, t: float, v: float) -> float:
        """The factor that keeps a translation of v m/s under the goal's braking cap (module notes)."""
        cfg, d = self.cfg, self.goal_distance(t)
        if cfg.goal_brake <= 0.0 or d is None or v <= 1e-9:
            return 1.0
        cap = max(cfg.goal_v_min, math.sqrt(2.0 * cfg.goal_brake * max(0.0, d - cfg.goal_margin)))
        return min(1.0, cap / v)

    def active(self, t: float) -> bool:
        return self.cfg.mode != "agnostic" and self.t_cmd is not None and t - self.t_cmd <= self.cfg.stale

    def crossing_yaw(self, t: float, ref: float) -> float | None:
        """The square heading (odom frame, nearest ref) to cross the nearest edge on the way; None if none is near."""
        cfg = self.cfg
        if not cfg.cross or not self.edges or self._xy is None:
            return None
        x, y = self._xy
        vx, vy = self.v_odom
        v = math.hypot(vx, vy)
        look = max(cfg.cross_min, v * cfg.cross_time) if v > 0.05 else 0.0
        n = int(math.ceil(look / 0.05))
        best, want = 1e18, None
        for e in self.edges:
            if e[4] < cfg.cross_height:
                continue
            near = _seg_dist(x, y, e) < cfg.cross_reach
            i = 1
            while not near and i <= n:
                s = look * i / n
                near = _seg_dist(x + vx / v * s, y + vy / v * s, e) < cfg.cross_reach
                i += 1
            d = _seg_dist(x, y, e)
            if not near or d >= best:
                continue
            best = d
            n_ang = math.atan2(e[3] - e[1], e[2] - e[0]) + math.pi / 2.0
            q = math.floor(wrap(ref - n_ang) / (math.pi / 2.0) + 0.5)
            want = wrap(n_ang + q * math.pi / 2.0)
        return want

    def crossing_target(self, t: float) -> float | None:
        """The square heading the shaper turns to now (ref: forward's course, else the present yaw)."""
        if self.cfg.mode == "agnostic" or self.odom is None:
            return None
        vx, vy = self.v_odom if self.v_odom is not None else (0.0, 0.0)
        fwd = self.cfg.mode in ("forward", "axis") and math.hypot(vx, vy) > self.cfg.slow[0]
        return self.crossing_yaw(t, self.course(t) if fwd else self.yaw_at(t))

    def course(self, t: float) -> float:
        """forward: the direction of travel (smoothed, course_tau); axis: the body axis nearest it (held within 45 deg
        + axis_hold)."""
        c = self.path_course()
        if c is None:
            vx, vy = self.v_course if self.v_course is not None else (0.0, 0.0)
            c = math.atan2(vy, vx)
        if self.cfg.mode != "axis":
            return c
        yaw = self.yaw_at(t)
        held = (self.axis_q is not None and
                abs(wrap(yaw - (c + self.axis_q * math.pi / 2.0))) <= math.pi / 4.0 + self.cfg.axis_hold)
        if not held:
            self.axis_q = math.floor(wrap(yaw - c) / (math.pi / 2.0) + 0.5)
        return wrap(c + self.axis_q * math.pi / 2.0)

    # -- output ---------------------------------------------------------------------------------------------------
    def target_rate(self, t: float) -> float:
        """The turn rate the mode asks for, blended back to Nav2's near the goal (and, forward, when slow); a square
        crossing first."""
        cfg = self.cfg
        d = self.goal_distance(t)
        vx, vy = self.v_odom
        if cfg.mode != "agnostic":                     # a square crossing comes before every other wish
            yaw = self.yaw_at(t)
            cy = self.crossing_target(t)
            if cy is not None:
                e = wrap(cy - yaw)
                w = min(cfg.turn_max, cfg.gain * abs(e), math.sqrt(2.0 * cfg.yaw_accel * abs(e)))
                return math.copysign(w, e)
        fwd = cfg.mode in ("forward", "axis")
        if fwd and d is not None and self.goal_yaw is not None:
            kg = 1.0 - ramp(d, *cfg.settle)             # the goal's heading's weight
            kv = ramp(math.hypot(vx, vy), *cfg.slow)    # the course's meaning
            if kv <= 0.0 and kg <= 0.0:
                return self.w_nav
            yaw = self.yaw_at(t)
            e_goal = wrap(self.goal_yaw - yaw)
            e = wrap(self.course(t) - yaw) if kv > 0.0 else e_goal
            e = wrap(e + kg * wrap(e_goal - e))
            w = min(cfg.turn_max, cfg.gain * abs(e), math.sqrt(2.0 * cfg.yaw_accel * abs(e)))
            return self.w_nav + max(kv, kg) * (math.copysign(w, e) - self.w_nav)
        k = 0.0 if d is None else ramp(d, *cfg.handback)
        if fwd:
            v = math.hypot(vx, vy)
            k *= ramp(v, *cfg.slow)
            if k <= 0.0:
                return self.w_nav
            e = wrap(self.course(t) - self.yaw_at(t))
            # proportional, and never faster than it can stop at the heading with yaw_accel
            w = min(cfg.turn_max, cfg.gain * abs(e), math.sqrt(2.0 * cfg.yaw_accel * abs(e)))
            mine = math.copysign(w, e)
        else:
            mine = cfg.spin_rate
        return self.w_nav + k * (mine - self.w_nav)

    def step(self, t: float):
        """The shaped command (body frame) at time t; None once Nav2's command is stale."""
        if not self.active(t):
            return None
        cfg = self.cfg
        w_t = self.target_rate(t)
        a = cfg.yaw_accel * min(0.1, max(0.0, t - self.t_out))
        self.w_out += min(a, max(-a, w_t - self.w_out))
        self.t_out = t
        yaw = self.yaw_at(t) + self.w_out * (cfg.lead + 0.5 * cfg.period)
        c, s = math.cos(yaw), math.sin(yaw)
        vx, vy = self.v_odom
        k = self.goal_scale(t, math.hypot(vx, vy))
        return k * (c * vx + s * vy), k * (-s * vx + c * vy), self.w_out
