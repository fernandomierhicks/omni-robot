"""How fast the robot may drive itself, by how late and how large its SLAM corrections are (Dec 7, Fernando: "slow
the robot down based on localization certainty or latency"). ROS-free; loc_monitor_node.py runs it, mode_manager
applies its cap to self-driving (Nav2's /cmd_vel) and the racing line plans under it.

Between two SLAM corrections the robot's pose on the map is odometry's. The racing line keeps 5 cm for the map's error
(nav2.yaml: guard_buffer 0.15 = mode_manager's 0.10 + 5 cm), and the wheels' odometry drifts ~5-8% of the way driven
(slip, uncalibrated scale: est), so the robot may drive about odom_only_m (0.6 m) on odometry alone before the error
eats that margin. A correction describes the world as it was at its scan's stamp, so the robot drives on odometry for
the whole lateness L (arrival - stamp): v = odom_only_m / L. Two signals:

  lateness    each SLAM pose's age when it arrives (now - its scan's stamp: the robot's own clock on both sides; the
              scan's stamp is its turn's first sample, so even a perfect matcher is ~0.13 s late). The worst of the last
              latency_window_s counts. When corrections stop while the robot drives on (stale_m driven since the last
              one's scan: SLAM stalled, a Wi-Fi gap with SLAM on the PC), L is the time since that scan.
              Dec 5 (characterization/wifi): the PC's 0.15 s -> no cap; the Pi's 0.26 s at 0.5 m/s -> 2.3 m/s, its
              0.94 s p95 at 1.9 m/s -> 0.64 m/s.
  correction  how far each correction moved the robot on the map (the pose SLAM gives against the last correction
              carried forward by odometry). The largest of the last jump_window_s, through jump_caps: 5 cm -> 1.4 m/s,
              15 cm -> 0.6, 30 cm -> 0.3 (est). Each source (pc, robot) is tracked alone, so the arbiter switching
              SLAMs is not a correction; a relocalization (loc_monitor's own) quiets it for a moment.

VIO (Dec 10, design.md 4.15, proposal): while omni_vio's velocity is fused into the EKF (its /vio/status says fused, fresh
within vio_fresh_s), odometry between corrections is VIO-grade, and the budget is vio_odom_m (est 1.5 m: VIO's ~1% drift
in the sim against the wheels' 5-8%) instead of odom_only_m. Unfused, stale or absent: odom_only_m, as before.

The cap is the lower of the two, never below v_min (the lidar guard keeps the robot off things whatever the map says;
LOST stops the robot through the console). It falls at once and rises only after hold_s with nothing lower, at rise
m/s per s. None (math.inf) while nothing limits it. Parked, slam_toolbox sends nothing (its travel gates): the window
empties and nothing limits.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

from omni_slam.arbiter import compose, map_odom


@dataclass
class LocSpeedConfig:
    odom_only_m: float = 0.6                # m driven on odometry alone that keeps the map error within ~5 cm (est)
    latency_window_s: float = 2.0           # s: the worst lateness over this counts
    stale_m: float = 1.2                    # m driven past the last correction's scan with no newer one: stalled
                                            # (slam_toolbox corrects every 0.1 m localizing, 0.25 m mapping)
    jump_caps: tuple = ((0.05, 1.4), (0.15, 0.6), (0.30, 0.3))   # (correction m, cap m/s), rising
    jump_window_s: float = 5.0              # s: the largest correction over this counts
    v_min: float = 0.3                      # m/s: the cap's floor
    v_free: float = 3.0                     # m/s: a cap at or above this is none
    hold_s: float = 2.0                     # s with nothing lower before the cap rises
    rise: float = 1.0                       # m/s per s: the cap's rise (0.6 -> 2.0 in 1.4 s after the hold)
    vio_odom_m: float = 1.5                 # m on odometry alone while VIO is fused into the EKF (est, design.md 4.15)
    vio_fresh_s: float = 1.0                # s: VIO's "fused" counts this long after its last status


@dataclass
class _Stream:
    """One SLAM's corrections: lateness and size."""
    ages: deque = field(default_factory=deque)      # (t arrival, age s)
    jumps: deque = field(default_factory=deque)     # (t arrival, m)
    m2o: tuple | None = None                        # its last map -> odom
    t_stamp: float | None = None                    # its last correction's scan


class LocSpeed:
    def __init__(self, c: LocSpeedConfig | None = None):
        self.c = c or LocSpeedConfig()
        self.streams: dict[str, _Stream] = {}
        self.source = "robot"
        self.odom = deque()                         # (t, path m): the path length odom -> base_link has driven
        self.xy = None
        self.out = math.inf
        self.t_low = -math.inf
        self.t_last = None
        self.quiet_until = -math.inf
        self.why = ""
        self.latency = None
        self.jump = None
        self.t_vio = None                           # the last time VIO said it is fused into the EKF

    # -- inputs ---------------------------------------------------------------------------------------------------
    def odometry(self, t: float, x: float, y: float):
        """odom -> base_link now (~10 Hz)."""
        s = 0.0
        if self.odom:
            s = self.odom[-1][1] + math.hypot(x - self.xy[0], y - self.xy[1])
        self.xy = (x, y)
        self.odom.append((t, s))
        while len(self.odom) > 2 and t - self.odom[1][0] > 120.0:
            self.odom.popleft()

    def driven_since(self, t: float) -> float | None:
        """m driven since time t (None: no odometry then)."""
        if not self.odom or t < self.odom[0][0]:
            return None
        then = self.odom[0][1]
        for tk, sk in reversed(self.odom):
            if tk <= t:
                then = sk
                break
        return self.odom[-1][1] - then

    def vio(self, t: float, fused: bool):
        """omni_vio's status: its velocity fused into the EKF now (or not)."""
        self.t_vio = t if fused else None

    def vio_fused(self, t: float) -> bool:
        return self.t_vio is not None and t - self.t_vio <= self.c.vio_fresh_s

    def odom_m(self, t: float) -> float:
        """The metres odometry may drive alone now: VIO's budget while it is fused, else the wheels'."""
        return self.c.vio_odom_m if self.vio_fused(t) else self.c.odom_only_m

    def set_source(self, src: str):
        """The SLAM giving map -> odom now: "robot" or "pc" (slam_arbiter's state; robot without it)."""
        self.source = src if src in ("robot", "pc") else "robot"

    def quiet(self, until: float):
        """A relocalization moves the corrections on purpose: forget them, until `until`."""
        self.quiet_until = until
        for s in self.streams.values():
            s.jumps.clear()
            s.m2o = None

    def pose(self, src: str, t_arrival: float, t_stamp: float, map_base, odom_base):
        """A SLAM pose from `src`: base_link in map at its scan's stamp, and odom -> base_link at that stamp (None if
        odometry doesn't reach back that far: the lateness still counts)."""
        s = self.streams.setdefault(src, _Stream())
        s.ages.append((t_arrival, max(0.0, t_arrival - t_stamp)))
        s.t_stamp = t_stamp if s.t_stamp is None else max(s.t_stamp, t_stamp)
        if odom_base is not None:
            if t_arrival < self.quiet_until:
                s.m2o = None
            else:
                if s.m2o is not None:
                    carried = compose(s.m2o, odom_base)      # where the last correction had the robot at this stamp
                    s.jumps.append((t_arrival, math.hypot(map_base[0] - carried[0], map_base[1] - carried[1])))
                s.m2o = map_odom(map_base, odom_base)
        self._trim(s, t_arrival)

    def _trim(self, s: _Stream, t: float):
        while s.ages and t - s.ages[0][0] > self.c.latency_window_s:
            s.ages.popleft()
        while s.jumps and t - s.jumps[0][0] > self.c.jump_window_s:
            s.jumps.popleft()

    # -- output ---------------------------------------------------------------------------------------------------
    def limit(self, t: float) -> tuple[float, str]:
        """The cap the signals ask for now, before the hold and rise: (m/s or math.inf, why)."""
        c = self.c
        s = self.streams.get(self.source)
        self.latency = self.jump = None
        if s is None or s.t_stamp is None:
            return math.inf, ""
        self._trim(s, t)
        raw, why = math.inf, ""
        lat = max((a for _, a in s.ages), default=0.0)
        why_lat = f"SLAM {lat:.2f} s late"
        driven = self.driven_since(s.t_stamp)
        if driven is not None and driven > c.stale_m and t - s.t_stamp > lat:
            lat, why_lat = t - s.t_stamp, f"no SLAM correction for {driven:.1f} m"
        self.latency = lat
        budget = self.odom_m(t)
        if lat > 1e-3 and budget / lat < raw:
            raw, why = budget / lat, why_lat + (" (VIO odometry)" if self.vio_fused(t) else "")
        big = max((j for _, j in s.jumps), default=0.0)
        self.jump = big
        for size, v in c.jump_caps:
            if big >= size and v < raw:
                raw, why = v, f"SLAM corrected {100 * big:.0f} cm"
        if raw >= c.v_free:
            return math.inf, ""
        return max(raw, c.v_min), why

    def cap(self, t: float) -> float:
        """The speed cap now (m/s; math.inf: none): falls at once, rises after hold_s at rise m/s per s. Call at a
        steady rate."""
        raw, why = self.limit(t)
        dt = 0.0 if self.t_last is None else max(0.0, t - self.t_last)
        self.t_last = t
        if raw < self.out:
            self.out, self.why, self.t_low = raw, why, t
        elif raw == self.out:
            self.why = why or self.why
        elif t - self.t_low >= self.c.hold_s:                # (holding: the reason that set the cap stays)
            self.out = min(raw, self.out + self.c.rise * dt)
        if self.out >= self.c.v_free:
            self.out, self.why = math.inf, ""
        return self.out

    def state(self) -> dict:
        """For /localization/speed: the cap (null: none), why, the source, its lateness and largest correction."""
        def r(v, n=3):
            return None if v is None or not math.isfinite(v) else round(v, n)
        return dict(cap=r(self.out, 2), why=self.why or None, source=self.source, latency_s=r(self.latency),
                    correction_m=r(self.jump), vio=self.t_vio is not None,
                    odom_m=r(self.c.vio_odom_m if self.t_vio is not None else self.c.odom_only_m, 2))
