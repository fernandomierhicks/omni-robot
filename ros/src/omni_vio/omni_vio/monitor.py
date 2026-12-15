"""What the robot knows about its VIO (design.md 4.15, proposal; ROS-free: vio_node.py runs it).

OpenVINS is a black box: this core watches its output against everything else the robot measures and decides whether the
system EKF may use it.

  health    OFF (not running) | INIT (running, no estimate yet: the static initializer wants the robot still) | OK |
            DEGRADED | LOST, from: updates arriving (a gap), features used per update, VIO's own velocity sigma, a
            speed no robot drives (diverged), and a sustained disagreement with the wheels that slip can't explain
            (the wheels say parked, VIO says moving). OK needs ok_hold_s of good signals (hysteresis).
  gate      twist(): base_link's (vx, vy, wz) with VIO's covariance for the EKF (/vio/twist), only while OK, enabled
            (the console's "VIO odometry" switch) and settled after an initialization; at twist_hz.
  drift     relative pose error against a reference over each window_m of path: how far VIO's and the wheels' motion
            disagree with SLAM's (or the sim's truth) per metre driven, translation % and yaw deg/m. Shown side by
            side, it says what VIO buys over the wheels.
  map trail VIO's path in the map frame, anchored once to SLAM's pose when VIO starts (and at a reset): its divergence
            from SLAM's pose grows with VIO's drift.
  slip      the wheels' speed against VIO's: |v_wheels - v_vio| / max(|v_vio|, slip_floor).
  factors   the wheels' scale against VIO's (kx, ky: VIO / wheels by least squares over moving, unslipping samples):
            the odometry factors design.md 7 lists as unmeasured (sideways) or unapplied.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from omni_vio.frames import base_twist, se2_between, se2_compose, se2_inv, wrap


@dataclass
class MonitorConfig:
    # features (OpenVINS's points_msckf + points_slam), the most in the last feat_window_s: below min_features
    # DEGRADED, below lost_features LOST. Dec 10 sim (the textured home, 59 m): 0-21 an update while moving, median 5,
    # with VIO at 2.4% of distance against the truth: a weak signal, so low thresholds (est)
    min_features: int = 5
    lost_features: int = 1
    feat_window_s: float = 2.0
    gap_degraded_s: float = 0.3      # s with no update: DEGRADED
    gap_lost_s: float = 1.0          # s with no update: LOST
    max_vel_sigma: float = 0.10      # m/s: VIO's own velocity sigma above this: DEGRADED
    max_speed: float = 4.5           # m/s: faster than the robot can go (3.68 cap): diverged, LOST
    disagree_mps: float = 0.4        # m/s: VIO moving this much while the wheels say parked ...
    disagree_s: float = 1.5          # ... for this long: DEGRADED
    ok_hold_s: float = 1.0           # s of good signals before OK
    settle_s: float = 2.0            # s after an initialization before the gate opens
    twist_hz: float = 50.0           # the gate's rate (OpenVINS gives an odometry per IMU sample)
    twist_sigma_floor: float = 0.02  # m/s added to VIO's own sigma (est: what its covariance leaves out)
    wz_sigma: float = 0.02           # rad/s: the turn rate's sigma (the gyro's, bias estimated)
    window_m: float = 2.0            # m of path per drift sample
    slip_floor: float = 0.1          # m/s: slip's denominator floor; both speeds under it: no slip
    still_speed: float = 0.03        # m/s, and still_turn rad/s: the wheels this slow count as parked (features)
    still_turn: float = 0.05
    factor_min_speed: float = 0.15   # m/s: samples for the odometry factors
    factor_max_slip: float = 0.25
    trail_step_m: float = 0.05
    trail_max: int = 3000
    ema: float = 0.1                 # the drift averages' weight per window


@dataclass
class _Ema:
    v: float | None = None
    n: int = 0

    def add(self, x: float, a: float):
        self.v = x if self.v is None else (1 - a) * self.v + a * x
        self.n += 1


@dataclass
class _Ref:
    """One source's drift against a reference."""
    pct: _Ema = field(default_factory=_Ema)
    yaw: _Ema = field(default_factory=_Ema)


class Monitor:
    def __init__(self, c: MonitorConfig | None = None, T_base_imu: np.ndarray | None = None):
        self.c = c or MonitorConfig()
        self.T_base_imu = np.eye(4) if T_base_imu is None else T_base_imu
        self.reset_all()
        self.running = False
        self.restarts = 0
        self.enabled = True

    def reset_all(self):
        """A new OpenVINS (start, reset): everything about the last one forgotten but the counters."""
        self.t_init = None               # the first estimate's arrival
        self.t_update = None             # the last update's arrival
        self.updates = deque()           # (arrival, latency s)
        self.odoms = deque()             # arrivals
        self.feat = None                 # (t, msckf, slam)
        self.feats = deque()             # (t, msckf + slam): the window's
        self.timing = deque(maxlen=50)   # (total s, tracking s)
        self.v_base = None               # (t, vx, vy, wz) VIO at base_link
        self.vel_sigma = None
        self.wheels = None               # (t, vx, vy, wz)
        self.slam_v = None
        self.last = None                 # (t, path m, vio se2, {ref: se2}): the last pose pair
        self.win = None                  # the drift window's start (the same)
        self.path = 0.0
        self.anchor = None               # map <- VIO's global (se2)
        self.trail = deque(maxlen=self.c.trail_max)
        self.drift = {}                  # "vio:slam" -> _Ref
        self.divergence = None
        self.truth_err = None
        self.t_disagree = None
        self.t_good = None
        self.state, self.why = "OFF", "not running"
        self.t_twist = -math.inf
        self.fx = np.zeros(2)            # sum wheel*vio x, y
        self.fxx = np.zeros(2)           # sum wheel^2
        self.fn = np.zeros(2, int)
        self.slip = None

    # -- inputs -------------------------------------------------------------------------------------------------
    def process(self, running: bool):
        if running and not self.running:
            self.reset_all()
        self.running = running

    def odom(self, t: float, v_imu, w_imu, vel_cov=None):
        """OpenVINS's fast odometry (per IMU sample): the IMU's velocity and rate in its own frame."""
        if self.t_init is None:
            self.t_init = t
        self.odoms.append(t)
        vx, vy, wz = base_twist(self.T_base_imu, v_imu, w_imu)
        self.v_base = (t, vx, vy, wz)
        if vel_cov is not None:
            R = self.T_base_imu[:3, :3]
            S = R @ np.asarray(vel_cov, float).reshape(3, 3) @ R.T
            self.vel_sigma = float(math.sqrt(max(S[0, 0], S[1, 1], 0.0)))
        self._slip(t)
        self._factors()

    def update(self, t: float, stamp: float):
        """A filter update (a camera frame processed): its arrival and its frame's stamp."""
        self.t_update = t
        self.updates.append((t, max(0.0, t - stamp)))

    def features(self, t: float, n_msckf: int, n_slam: int):
        self.feat = (t, int(n_msckf), int(n_slam))
        self.feats.append((t, int(n_msckf) + int(n_slam)))
        while self.feats and t - self.feats[0][0] > self.c.feat_window_s:
            self.feats.popleft()

    def timings(self, total_s: float, track_s: float):
        self.timing.append((float(total_s), float(track_s)))

    def wheel(self, t: float, vx: float, vy: float, wz: float):
        self.wheels = (t, vx, vy, wz)

    def pose(self, t: float, vio, refs: dict):
        """base_link's planar pose in VIO's global frame at time t, and the references' at the same t (None: not
        known), e.g. {"slam": (x, y, yaw) in map, "wheels": in odom, "truth": in the world}."""
        c = self.c
        if self.last is not None:
            self.path += math.hypot(vio[0] - self.last[2][0], vio[1] - self.last[2][1])
        new = (t, self.path, vio, dict(refs))
        self.last = new
        slam = refs.get("slam")
        if self.anchor is None and slam is not None:
            self.anchor = se2_compose(slam, se2_inv(vio))
        if self.anchor is not None:
            m = se2_compose(self.anchor, vio)
            if not self.trail or math.hypot(m[0] - self.trail[-1][0], m[1] - self.trail[-1][1]) >= c.trail_step_m:
                self.trail.append((round(m[0], 3), round(m[1], 3)))
            if slam is not None:
                self.divergence = math.hypot(m[0] - slam[0], m[1] - slam[1])
        if self.win is None:
            self.win = new
        elif self.path - self.win[1] >= c.window_m:          # one drift sample per window_m of path
            self._drift(self.win, new, self.path - self.win[1])
            self.win = new

    def _drift(self, old, new, dist):
        c = self.c
        srcs = {"vio": (old[2], new[2])}
        for k in ("wheels", "ekf"):                     # ekf: the system's odometry (wheels + IMU + VIO when fused)
            if old[3].get(k) is not None and new[3].get(k) is not None:
                srcs[k] = (old[3][k], new[3][k])
        for ref in ("truth", "slam"):
            a, b = old[3].get(ref), new[3].get(ref)
            if a is None or b is None:
                continue
            rr = se2_between(a, b)
            for k, (sa, sb) in srcs.items():
                rs = se2_between(sa, sb)
                e = math.hypot(rs[0] - rr[0], rs[1] - rr[1])
                d = self.drift.setdefault(f"{k}:{ref}", _Ref())
                d.pct.add(100.0 * e / dist, c.ema)
                d.yaw.add(math.degrees(abs(wrap(rs[2] - rr[2]))) / dist, c.ema)
            if ref == "truth" and "slam" in old[3] and old[3]["slam"] is not None and new[3].get("slam") is not None:
                rs = se2_between(old[3]["slam"], new[3]["slam"])
                d = self.drift.setdefault("slam:truth", _Ref())
                d.pct.add(100.0 * math.hypot(rs[0] - rr[0], rs[1] - rr[1]) / dist, c.ema)
                d.yaw.add(math.degrees(abs(wrap(rs[2] - rr[2]))) / dist, c.ema)

    def _slip(self, t):
        w, v = self.wheels, self.v_base
        if w is None or v is None or abs(t - w[0]) > 0.2:
            self.slip = None
            return
        if max(math.hypot(v[1], v[2]), math.hypot(w[1], w[2])) < self.c.slip_floor:
            self.slip = None                            # both still: no slip to speak of (noise over the floor)
            return
        dv = math.hypot(w[1] - v[1], w[2] - v[2])
        self.slip = dv / max(math.hypot(v[1], v[2]), self.c.slip_floor)

    def _factors(self):
        c, w, v = self.c, self.wheels, self.v_base
        if w is None or v is None or self.state != "OK" or (self.slip is not None and self.slip > c.factor_max_slip):
            return
        for k in (0, 1):
            if abs(w[1 + k]) >= c.factor_min_speed:
                self.fx[k] += w[1 + k] * v[1 + k]
                self.fxx[k] += w[1 + k] ** 2
                self.fn[k] += 1

    def factors(self) -> tuple:
        """(kx, ky): VIO's speed over the wheels' (None until there are samples)."""
        return tuple(float(self.fx[k] / self.fxx[k]) if self.fn[k] >= 50 else None for k in (0, 1))

    # -- the verdict --------------------------------------------------------------------------------------------
    def _rate(self, q, t, span=2.0):
        while q and t - (q[0] if not isinstance(q[0], tuple) else q[0][0]) > span:
            q.popleft()
        return len(q) / span

    def verdict(self, t: float) -> tuple[str, str]:
        """The health now (state, why); call at a steady rate."""
        c = self.c
        bad, worse = [], []
        if not self.running:
            self.t_good = None
            return self._set("OFF", "not running")
        if self.t_update is None or self.v_base is None:
            self.t_good = None
            return self._set("INIT", "initializing: keep the robot still")
        gap = t - self.t_update
        if gap > c.gap_lost_s:
            worse.append(f"no update for {gap:.1f} s")
        elif gap > c.gap_degraded_s:
            bad.append(f"updates {gap:.2f} s apart")
        speed = math.hypot(self.v_base[1], self.v_base[2])
        if speed > c.max_speed:
            worse.append(f"diverged ({speed:.1f} m/s)")
        w = self.wheels
        moving = w is not None and (math.hypot(w[1], w[2]) > c.still_speed or abs(w[3]) > c.still_turn)
        # parked, OpenVINS holds on zero-velocity updates and makes no MSCKF features (they come from tracks that end):
        # the count means something only while the robot moves (Dec 10 sim: 0 + 18 parked)
        if moving and self.feats and t - self.feats[-1][0] < self.c.feat_window_s:
            n = max(k for _, k in self.feats)
            if n < c.lost_features:
                worse.append(f"{n} features")
            elif n < c.min_features:
                bad.append(f"few features ({n})")
        if self.vel_sigma is not None and self.vel_sigma > c.max_vel_sigma:
            bad.append(f"velocity sigma {self.vel_sigma:.2f} m/s")
        w = self.wheels
        if w is not None and t - w[0] < 0.5 and math.hypot(w[1], w[2]) < 0.02 and speed > c.disagree_mps:
            self.t_disagree = self.t_disagree or t
            if t - self.t_disagree > c.disagree_s:
                bad.append(f"moving {speed:.1f} m/s, the wheels parked")
        else:
            self.t_disagree = None
        if worse:
            self.t_good = None
            return self._set("LOST", "; ".join(worse + bad))
        if bad:
            self.t_good = None
            return self._set("DEGRADED", "; ".join(bad))
        self.t_good = self.t_good or t
        if t - self.t_good < c.ok_hold_s and self.state != "OK":
            return self._set(self.state if self.state in ("DEGRADED", "LOST") else "INIT", "settling")
        return self._set("OK", "")

    def _set(self, state, why):
        self.state, self.why = state, why
        return state, why

    def twist(self, t: float):
        """(vx, vy, wz, var_v, var_wz) for the EKF, or None (gate closed or not due)."""
        c = self.c
        if (not self.enabled or self.state != "OK" or self.v_base is None or self.t_init is None
                or t - self.t_init < c.settle_s or t - self.t_twist < 1.0 / c.twist_hz):
            return None
        self.t_twist = t
        s = (self.vel_sigma or 0.0) + c.twist_sigma_floor
        _, vx, vy, wz = self.v_base
        return vx, vy, wz, s * s, c.wz_sigma ** 2

    def gate_open(self, t: float) -> bool:
        return (self.enabled and self.state == "OK" and self.t_init is not None
                and t - self.t_init >= self.c.settle_s)

    def status(self, t: float) -> dict:
        """For /vio/status (the console's VIO page and band)."""
        def r(v, n=3):
            return None if v is None or not math.isfinite(v) else round(float(v), n)
        lat = sorted(a for _, a in self.updates) if self.updates else []
        upd_hz = self._rate(self.updates, t)
        odo_hz = self._rate(self.odoms, t)
        tm = list(self.timing)
        drift = {k: dict(pct=r(d.pct.v, 2), yaw_deg_m=r(d.yaw.v, 2), n=d.pct.n) for k, d in self.drift.items()}
        kx, ky = self.factors()
        w, v = self.wheels, self.v_base
        return dict(
            state=self.state, why=self.why or None, running=self.running, enabled=self.enabled,
            fused=self.gate_open(t), restarts=self.restarts,
            since_init_s=r(t - self.t_init, 1) if self.t_init is not None else None,
            update_hz=r(upd_hz, 1), odom_hz=r(odo_hz, 0),
            latency_ms=r(1000 * lat[len(lat) // 2], 1) if lat else None,
            latency_p95_ms=r(1000 * lat[min(len(lat) - 1, int(0.95 * len(lat)))], 1) if lat else None,
            proc_ms=r(1000 * sum(a for a, _ in tm) / len(tm), 1) if tm else None,
            track_ms=r(1000 * sum(b for _, b in tm) / len(tm), 1) if tm else None,
            features=None if self.feat is None else dict(msckf=self.feat[1], slam=self.feat[2]),
            vel_sigma=r(self.vel_sigma),
            v_vio=None if v is None else [r(v[1]), r(v[2]), r(v[3])],
            v_wheels=None if w is None else [r(w[1]), r(w[2]), r(w[3])],
            slip_pct=r(100 * self.slip, 1) if self.slip is not None else None,
            path_m=r(self.path, 2), divergence_m=r(self.divergence), drift=drift,
            factors=dict(kx=r(kx, 3), ky=r(ky, 3), n=[int(x) for x in self.fn]),
        )
