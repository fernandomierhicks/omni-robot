"""The localization's health from the lidar alone, and the relocalization's rules (Nov 28; ROS-free).

The robot knows it is lost when the saved map stops explaining its scans at the pose it believes (scanmatch.explain:
the share of points within 0.10 m of a mapped wall). A changed house lowers that share a little (a moved chair, an
opened door: their points are new, not wrong; doors' swings are left out), a robot off its map lowers it a lot and
for as long as it stays off. So:

  ScanHealth.update(t, explained, moving)   the median share over the last window_s; OK above ok, LOST below lost
                                            for lost_after_s (DEGRADED between, and for a while after the
                                            localizer's correction jumped: ScanHealth.correction), speed scale 1 /
                                            0.6 / 0; /
                                            localization/health's JSON (the console's schema: omni_slam.health)
  Reloc                                     the relocalization's acceptance: a fix (scanmatch.relocalize) counts
                                            when the map explains the scan there (fix_explained), it beats the
                                            best pose elsewhere by margin, and fixes_needed in a row agree within
                                            agree_m / agree_deg (the robot standing still)

Thresholds are est, tuned on the sim's runs (the study: simulation/v11 sil/studies/localization).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

LEVELS = ("OK", "DEGRADED", "POOR", "LOST")
SPEED = {"OK": 1.0, "DEGRADED": 0.6, "POOR": 0.3, "LOST": 0.0}


@dataclass
class ScanHealthConfig:
    # sim, Nov 28 (home_loc, single runs): a well localized robot's single scans >= 0.45 with every inner door flipped,
    # the furniture rearranged and toys and obstacles out (p5 0.65); kidnapped <= 0.27
    ok: float = 0.50            # median explained share at or above: OK
    lost: float = 0.33          # below, for lost_after_s: LOST
    window_s: float = 2.0
    lost_after_s: float = 1.5
    min_points: int = 40        # a scan with fewer counted points (an open room's far returns) is no evidence
    # the localizer's correction (map -> odom) moving this far within jump_window_s is a jump: DEGRADED for jump_hold_s.
    # Sim Nov 28: AMCL slid 2.3 m along the west hall while the robot turned in place, the scan still ~80% explained
    # there (a corridor looks the same along itself), so the share alone called it OK. At 0.5 m it also flagged
    # slam_toolbox's right corrections after the wheels slipped on the family room's ramps (pose error <= 0.07 m)
    jump_m: float = 1.0
    jump_window_s: float = 5.0
    jump_hold_s: float = 10.0


@dataclass
class ScanHealth:
    c: ScanHealthConfig = field(default_factory=ScanHealthConfig)
    hist: deque = field(default_factory=deque)
    t_low: float | None = None
    level: str = "OK"
    explained: float = float("nan")
    corr: deque = field(default_factory=deque)    # (t, x, y) of map -> odom
    t_jump: float | None = None
    jump: float = 0.0
    quiet_until: float = -math.inf                # its own relocalization moves the correction on purpose

    def reset(self):
        self.hist.clear()
        self.corr.clear()
        self.t_low = self.t_jump = None
        self.level = "OK"
        self.explained = float("nan")

    def correction(self, t: float, x: float, y: float):
        """The localizer's map -> odom translation now; a jump of jump_m within jump_window_s is noted."""
        if t < self.quiet_until:
            self.corr.clear()
            return
        self.corr.append((t, x, y))
        while self.corr and t - self.corr[0][0] > self.c.jump_window_s:
            self.corr.popleft()
        d = max(math.hypot(x - a, y - b) for _, a, b in self.corr)
        if d > self.c.jump_m:
            self.t_jump, self.jump = t, d
            self.corr.clear()
            self.corr.append((t, x, y))

    def jumped(self, t: float) -> bool:
        return self.t_jump is not None and t - self.t_jump < self.c.jump_hold_s

    def update(self, t: float, explained: float, n: int) -> str:
        if n >= self.c.min_points and math.isfinite(explained):
            self.hist.append((t, explained))
        while self.hist and t - self.hist[0][0] > self.c.window_s:
            self.hist.popleft()
        if not self.hist:
            return self.level
        xs = sorted(e for _, e in self.hist)
        self.explained = xs[len(xs) // 2]
        if self.explained < self.c.lost:
            self.t_low = t if self.t_low is None else self.t_low
            self.level = "LOST" if t - self.t_low >= self.c.lost_after_s else "POOR"
        else:
            self.t_low = None
            self.level = "OK" if self.explained >= self.c.ok and not self.jumped(t) else "DEGRADED"
        self.t_now = t
        return self.level

    def as_dict(self, reasons=(), relocalize=None) -> dict:
        r = list(reasons)
        if self.level != "OK" and math.isfinite(self.explained):
            r.insert(0, f"the map explains {100 * self.explained:.0f}% of the scan")
        if self.jumped(getattr(self, "t_now", 0.0)):
            r.append(f"the localizer's pose jumped {self.jump:.1f} m")
        return dict(level=self.level, speed_scale=SPEED[self.level], sigma_xy=None, reasons=r,
                    relocalize=relocalize, catch_ok=self.level == "OK", explained=round(self.explained, 3)
                    if math.isfinite(self.explained) else None, source="scan")


@dataclass
class RelocConfig:
    fix_explained: float = 0.50
    margin: float = 0.08        # the fix's score over the best pose elsewhere (a look-alike room); sim Nov 28: at 0.06
                                # a kidnap beside a bed passed once 2.6 m off (margins there 0.02-0.07)
    min_points: int = 150       # fewer points (the scan hidden by something close: the kidnap set down 0.1 m from a
                                # bed gave 90) is too little to tell rooms apart; good scans had >= 105-179, p1 ~200
    fixes_needed: int = 2
    agree_m: float = 0.15
    agree_deg: float = 5.0


@dataclass
class Reloc:
    c: RelocConfig = field(default_factory=RelocConfig)
    fixes: list = field(default_factory=list)

    def reset(self):
        self.fixes.clear()

    def offer(self, fix) -> tuple | None:
        """A relocalization's result (scanmatch.Fix or None); returns the pose to take once accepted."""
        if (fix is None or fix.explained < self.c.fix_explained or fix.score - fix.runner_score < self.c.margin
                or getattr(fix, "n", self.c.min_points) < self.c.min_points):
            self.fixes.clear()
            return None
        if self.fixes:
            p = self.fixes[-1].pose
            if (math.hypot(p[0] - fix.pose[0], p[1] - fix.pose[1]) > self.c.agree_m or
                    abs(math.degrees(math.remainder(p[2] - fix.pose[2], 2 * math.pi))) > self.c.agree_deg):
                self.fixes.clear()
        self.fixes.append(fix)
        if len(self.fixes) >= self.c.fixes_needed:
            pose = self.fixes[-1].pose
            self.fixes.clear()
            return pose
        return None

    def why_not(self, fix) -> str:
        if fix is None or getattr(fix, "n", self.c.min_points) < self.c.min_points:
            return "too little of the room in view"
        if fix.explained < self.c.fix_explained:
            return f"the best fit explains only {100 * fix.explained:.0f}% of the scan"
        if fix.score - fix.runner_score < self.c.margin:
            return "two places fit equally well"
        return "waiting for a second look that agrees"
