"""Sensors and odometry (the console's Calibrate tab, its first card; Dec 1-2): where the lidar and the IMU really sit
on base_link and how the odometry scales, measured by driving, ROS-free. The robot runs it by itself in about four
minutes, so it can be rerun whenever a mount is touched; the solvers are omni_calib.mounts (generic: the drawn poses
come from the tab as priors). The order is the dependency: the lidar's mount first (the reference), then the IMU, then
the odometry against the lidar.

The run, all on the spot it starts on (1.2 m clear all round; the lidar guard stops it as in any mode):
  stations   still 2 s each (a scan, the accelerometer's mean, the odometry's heading): one to start, then a turn
             in 30 deg steps each way round (13 + 12 stations): the lidar's spin centre, the IMU's up and the floor
  legs       1 m out and back each way (forward, left, back, right) at up to 0.6 m/s, a still station before and after
             each: the lidar's yaw (its travel against the command), the IMU's (its velocity change: Dec 2, 0.5 m at
             0.25 m/s left the IMU's heading ~7 deg uncertain in the sim) and the odometry's x / y scale and crab
  spins      continuous in-place spins, each way, at two rates: the IMU's lever arm (centripetal and tangential
             acceleration), the gyro's scale against the lidar's turn
Then the solve (a thread: ICP on ~45 scans takes a few seconds on a small computer). The scan plane's height and tilt
need a board leant on a wall (BoardRun, separate: the tab's second card), else they stay the drawing's.

The D435 rides along (Dec 2): when its depth is on, each still station keeps the depth frame taken in its window, and
the solve places d435_link too (mounts.solve_camera: the floor for its height and tilt, its points at the scan plane's
height against the lidar's scan for x, y and yaw). Without depth the lidar, IMU and odometry are solved as before and
the camera is reported as not measured.

Clocks: everything here is the console's monotonic clock (`now`). IMU samples come stamped by the robot and are
received in 10 Hz batches; their stamps are moved onto `now` by the smallest receive-minus-stamp offset seen.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from pathlib import Path

import numpy as np

STEP_DEG = 30.0
TURN_RATE = math.radians(40)              # rad/s: the station turns
LEG_M, LEG_SPEED = 1.0, 0.6               # m, m/s (Dec 2; 0.5, 0.25 before)
SPIN_RATES = (1.0, 2.0)                   # rad/s: the continuous spins (the faster sees the lever arm best)
SPIN_RAMP_S, SPIN_HOLD_S = 1.5, 3.0
SETTLE_S, STILL_S = 0.6, 1.6              # s after the robot is still, then the window a station averages over
STILL_V, STILL_W = 0.01, 0.01             # m/s, rad/s: "still" from the MCU's speeds
STEP_TIMEOUT = 20.0                       # s: any one step longer than this ends the run
BOARD_HEADINGS = (0.0, 90.0, 180.0, 270.0)
BOARD_WINDOW_DEG = 22.0

DEFAULT_PRIORS = {
    # Dec 3: the temporary mount (cad/v16/lidar_d435_mount): the A2M8 in its ring at the CAD place, square to the robot;
    # the BNO085 on two 10 mm standoffs on its pad behind the lidar, left (board centre (69, 28) mm, top z 120). The IMU's
    # rotation isn't in the CAD: yaw 180 from the Dec 1 recordings, pitch 0 on the flat pad (VERIFY: the run measures it)
    "laser": dict(xyz=[0.120, 0.0, 0.163], rpy_deg=[0.0, 0.0, 0.0]),
    # rest readings: Dec 3 pitch -16.1, Dec 4 -14.3 (the runs put the tilt at -11.4 plus accelerometer bias; the EKF needs
    # the whole reading: sensor_mounts.json's note)
    "imu_link": dict(xyz=[0.069, 0.028, 0.120], rpy_deg=[0.25, -14.3, 180.0]),
    # Dec 2: the D435 under the lidar on the temporary mount (cad/v16/lidar_d435_mount, the 15 deg base; 10 and 20 are
    # the other prints: set the pitch to the one fitted). d435_link is its depth origin, the left imager: the camera's
    # centre (204, 0, 133) mm, 8.3 mm along the view and 17.5 mm left (as the sim's model places it)
    "d435_link": dict(xyz=[0.212, 0.0175, 0.131], rpy_deg=[0.0, 15.0, 0.0]),
}
CAMERA = "d435_link"


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def clock_map(stamps, recv, bin_n: int = 100) -> np.ndarray:
    """The robot's sample stamps on the console's clock. Samples arrive in batches, so recv - stamp is the path's delay
    plus up to a batch: its lower envelope is the clock relation. First a line (offset and rate) through each bin's
    earliest arrival, refitted on the residual's minima; then, with enough bins, piecewise through those minima: the
    sim stamps in sim time, whose rate against the wall wanders (0.35-0.51 in one Dec 2 run: a single line was up to
    4.6 s off and the IMU's solve failed), while a robot's stamps are real time (rate 1, the line alone would do)."""
    ts, tr = np.asarray(stamps, float), np.asarray(recv, float)
    n = len(ts)
    a, b = 1.0, float(np.percentile(tr - ts, 2))
    for _ in range(3):
        res = tr - (a * ts + b)
        xs, ys = [], []
        for i in range(0, n - bin_n + 1, bin_n) if n >= 2 * bin_n else [0]:
            j = i + bin_n if n >= 2 * bin_n else n
            k = i + int(np.argmin(res[i:j]))
            xs.append(ts[k])
            ys.append(tr[k])
        if len(xs) >= 3 and np.ptp(xs) > 1.0:
            a, b = np.polyfit(xs, ys, 1)
        else:
            a, b = 1.0, float(np.min(np.asarray(ys) - np.asarray(xs)))
    if len(xs) < 3:
        return a * ts + b
    xs, ys = np.asarray(xs), np.asarray(ys)
    order = np.argsort(xs)
    xs, ys = xs[order], ys[order]
    out = np.interp(ts, xs, ys)
    lo, hi = ts < xs[0], ts > xs[-1]                      # past the first / last bin: the line's rate from there
    out[lo] = ys[0] + a * (ts[lo] - xs[0])
    out[hi] = ys[-1] + a * (ts[hi] - xs[-1])
    return out


def plan() -> list:
    """The run's steps: (kind, arg, tag)."""
    s = [("still", None, "spin_a")]
    for _ in range(12):
        s += [("turn", math.radians(STEP_DEG), None), ("still", None, "spin_a")]
    for _ in range(12):
        s += [("turn", -math.radians(STEP_DEG), None), ("still", None, "spin_b")]
    for beta in (0.0, 90.0, 180.0, 270.0):
        b = math.radians(beta)
        s += [("leg", b, None), ("still", None, "leg"), ("leg", wrap(b + math.pi), None), ("still", None, "leg")]
    for rate in SPIN_RATES:
        for sign in (1, -1):
            s += [("spin", sign * rate, None), ("still", None, "after_spin")]
    return s


class MountRun:
    """tick(now, pose, mcu) -> twist (the CALIBRATE mission drives it); feed_scan / feed_imu from the node."""

    proc = "mounts"

    def __init__(self, priors: dict | None = None, steps: list | None = None):
        self.priors = priors or DEFAULT_PRIORS
        self.steps = steps if steps is not None else plan()
        self.i = -1
        self.phase = "start"                  # start | run | solving | done | failed
        self.sub = ""                          # within a step: move | settle | hold
        self.t_step = self.t_sub = 0.0
        self.stations: list = []              # dict(kind, tag, t0, t1, yaw, pose, scan, n_imu)
        self.legs: list = []                  # dict(dir, t_start, t_stop, before, after): station indices
        self.spins: list = []                 # dict(rate, t0, t1, before, after)
        self.scan = None                       # (t_recv, angle_min, inc, ranges, angles or None)
        self.depth = None                      # (t_recv, depth (H, W) uint16 mm, K (fx, fy, cx, cy))
        self.n_depth = 0
        self.imu_t, self.imu_recv, self.imu_g, self.imu_a = [], [], [], []
        self.ref = None                        # the step's start: pose, yaw unwrapped
        self.yaw_un = None
        self.last_yaw = None
        self.result = None
        self.error = ""
        self.odom = None                       # (DriveCal's field: nothing to measure by hand here)
        self._thread = None

    # -- inputs ------------------------------------------------------------------------------------------------------
    def feed_scan(self, now: float, angle_min: float, inc: float, ranges, angles=None):
        self.scan = (now, float(angle_min), float(inc), np.asarray(ranges, float), angles)

    def feed_depth(self, now: float, depth, K):
        """The D435's depth (16UC1, mm, its optical frame) and its stream's (fx, fy, cx, cy): the newest is kept and a
        still station takes it if it came in its window."""
        if self.phase != "run":
            return
        self.depth = (now, np.asarray(depth), tuple(float(k) for k in K))
        self.n_depth += 1

    def feed_imu(self, now: float, t_stamp: float, gyro, acc):
        if self.phase != "run":
            return
        self.imu_recv.append(now)
        self.imu_t.append(t_stamp)
        self.imu_g.append(tuple(gyro))
        self.imu_a.append(tuple(acc))

    # -- what the page shows -----------------------------------------------------------------------------------------
    def progress(self) -> float:
        if self.phase in ("done", "solving"):
            return 1.0
        return max(0.0, self.i) / max(1, len(self.steps))

    def text(self) -> str:
        if self.phase == "start":
            return "Starting"
        if self.phase == "solving":
            return "Working it out (a few seconds)"
        if self.phase == "done":
            return "Done"
        if self.phase == "failed":
            return f"Stopped: {self.error}"
        if not 0 <= self.i < len(self.steps):
            return "Working"
        kind, arg, tag = self.steps[self.i]
        if kind == "still":
            return f"Measuring still ({len(self.stations)} stations)"
        if kind == "turn":
            return f"Turning {math.degrees(arg):+.0f} deg"
        if kind == "leg":
            return f"Driving {LEG_M:g} m {('forward', 'left', 'back', 'right')[int(round(math.degrees(arg) % 360 / 90)) % 4]}"
        return f"Spinning at {arg:+.1f} rad/s"

    # -- the drive ---------------------------------------------------------------------------------------------------
    def _fail(self, why: str):
        self.phase, self.error = "failed", why
        return (0.0, 0.0, 0.0)

    def _next(self, now, pose):
        self.i += 1
        self.t_step, self.sub, self.t_sub = now, "move", now
        self.ref = (pose, self.yaw_un)
        if self.i >= len(self.steps):
            self.phase = "solving"
            return

    def tick(self, now: float, pose, mcu):
        if self.phase not in ("start", "run"):
            return (0.0, 0.0, 0.0)
        if pose is None:
            return (0.0, 0.0, 0.0)
        yaw = pose[2]
        self.yaw_un = yaw if self.yaw_un is None else self.yaw_un + wrap(yaw - self.last_yaw)
        self.last_yaw = yaw
        if self.phase == "start":
            self.phase = "run"
            self._next(now, pose)
        if self.phase != "run":
            return (0.0, 0.0, 0.0)
        if now - self.t_step > STEP_TIMEOUT + (2 * SPIN_RAMP_S + SPIN_HOLD_S):
            return self._fail(f"step {self.i + 1} ({self.steps[self.i][0]}) took too long: blocked or slipping?")
        kind, arg, tag = self.steps[self.i]
        still = (mcu is not None and math.hypot(mcu.get("vx", 0.0), mcu.get("vy", 0.0)) < STILL_V
                 and abs(mcu.get("wz", 0.0)) < STILL_W)
        p0, y0 = self.ref
        if kind == "still":
            if self.sub == "move":                              # wait for still, then settle
                if still or now - self.t_sub > 3.0:
                    self.sub, self.t_sub = "settle", now
            elif self.sub == "settle" and now - self.t_sub > SETTLE_S:
                self.sub, self.t_sub = "hold", now
            elif self.sub == "hold" and now - self.t_sub > STILL_S:
                sc = self.scan
                if sc is None or sc[0] < self.t_sub - 0.05:
                    if now - self.t_sub > STILL_S + 2.0:
                        return self._fail("no lidar scan at a still station")
                    return (0.0, 0.0, 0.0)
                dp = self.depth                                 # the camera's frame, if one came while still
                dp = dp if dp is not None and dp[0] >= self.t_sub - 0.05 else None
                self.stations.append(dict(tag=tag, t0=self.t_sub, t1=now, yaw=self.yaw_un, pose=tuple(pose),
                                          scan=sc, depth=dp))
                self._next(now, pose)
            return (0.0, 0.0, 0.0)
        if kind == "turn":
            left = arg - (self.yaw_un - y0)
            if abs(left) < math.radians(0.5):
                self._next(now, pose)
                return (0.0, 0.0, 0.0)
            return (0.0, 0.0, math.copysign(min(TURN_RATE, 2.0 * abs(left) + 0.05), left))
        if kind == "leg":
            if self.sub == "move":
                self.legs.append(dict(dir=arg, t_start=now, t_stop=None, before=len(self.stations) - 1,
                                      after=len(self.stations)))
                self.sub = "drive"
            c, s = math.cos(p0[2]), math.sin(p0[2])
            dx, dy = pose[0] - p0[0], pose[1] - p0[1]
            fx, fy = c * dx + s * dy, -s * dx + c * dy                  # in the start's frame
            done = fx * math.cos(arg) + fy * math.sin(arg)
            left = LEG_M - done
            if left < 0.003:
                self.legs[-1]["t_stop"] = now
                self._next(now, pose)
                return (0.0, 0.0, 0.0)
            v = min(LEG_SPEED, 1.5 * left + 0.03)
            # the command in the base's frame now: the leg's direction in the start frame, turned by the heading drift
            dpsi = wrap(yaw - p0[2])
            a = arg - dpsi
            return (v * math.cos(a), v * math.sin(a), 2.0 * wrap(p0[2] - yaw))
        if kind == "spin":
            if self.sub == "move":
                self.spins.append(dict(rate=arg, t0=now, t1=None, before=len(self.stations) - 1,
                                       after=len(self.stations)))
                self.sub = "spin"
            t = now - self.t_step
            T = 2 * SPIN_RAMP_S + SPIN_HOLD_S
            if t >= T:
                self.spins[-1]["t1"] = now
                self._next(now, pose)
                return (0.0, 0.0, 0.0)
            k = min(1.0, t / SPIN_RAMP_S, (T - t) / SPIN_RAMP_S)
            return (0.0, 0.0, arg * max(0.0, k))
        return self._fail(f"unknown step {kind}")

    # -- the solve ---------------------------------------------------------------------------------------------------
    def start_solve(self, on_done=None):
        def run():
            try:
                self.result = self.solve()
                self.phase = "done"
            except Exception as e:                              # noqa: BLE001  (the page says what went wrong)
                self.phase, self.error = "failed", f"the solve failed: {e}"
            if on_done:
                on_done(self)
        self._thread = threading.Thread(target=run, daemon=True)
        self._thread.start()

    def imu_arrays(self):
        """IMU samples: (t on the console's clock, gyro (N,3), acc (N,3), t_stamp): windows are found on t, rates and
        integrals taken over the sensor's own stamps."""
        if not self.imu_t:
            raise ValueError("no IMU samples (is /imu publishing?)")
        ts, tr = np.array(self.imu_t), np.array(self.imu_recv)
        return clock_map(ts, tr), np.array(self.imu_g), np.array(self.imu_a), ts

    def solve(self) -> dict:
        from omni_calib import mounts as M
        laser_p, imu_p = M.Prior.of(self.priors["laser"]), M.Prior.of(self.priors["imu_link"])
        pts = [M.scan_points(s["scan"][3], s["scan"][1], s["scan"][2], angles=s["scan"][4]) for s in self.stations]

        def lidar_pose(st):                       # the lidar's pose from odometry and the prior (an ICP start)
            return M.compose(st["pose"], (laser_p.xyz[0], laser_p.xyz[1], math.radians(laser_p.rpy_deg[2])))

        def match(i, j):
            init = M.between(lidar_pose(self.stations[i]), lidar_pose(self.stations[j]))
            init = (init[0], init[1], wrap(self.stations[j]["yaw"] - self.stations[i]["yaw"]))
            return M.icp(pts[i], pts[j], init=init)

        spins = []
        for tag in ("spin_a", "spin_b"):
            idx = [k for k, s in enumerate(self.stations) if s["tag"] == tag]
            if tag == "spin_b" and spins:
                idx = [spins[0]["idx"][-1]] + idx                 # spin b turns back from spin a's last station
            poses, rms = [(0.0, 0.0, 0.0)], []
            for k in idx[1:]:
                m = match(idx[0], k)
                poses.append(m.pose)
                rms.append(m.rms)
            spins.append(dict(idx=idx, poses=poses, icp_rms=rms))
        moves, dirs, icp_leg = [], [], []
        for lg in self.legs:
            m = match(lg["before"], lg["after"])
            moves.append(m.pose)
            dirs.append(lg["dir"])
            icp_leg.append(m.rms)
        laser = M.solve_laser([s["poses"] for s in spins], moves, dirs, self.board_plane, laser_p)
        laser["measured"]["icp_rms_mm"] = round(1000 * float(np.median([r for s in spins for r in s["icp_rms"]]
                                                                      + icp_leg)), 2)
        # the IMU
        t, g, a, ts = self.imu_arrays()

        def mean_acc(st):
            m = (t >= st["t0"]) & (t <= st["t1"])
            if m.sum() < 5:
                raise ValueError("too few IMU samples at a still station")
            return a[m].mean(axis=0)

        sa = spins[0]
        # headings from the lidar (better than the odometry's): station k's lidar yaw is the base's plus a constant
        rests = [(mean_acc(self.stations[k]), p[2]) for k, p in zip(sa["idx"], sa["poses"])]
        # each leg's direction as the lidar saw the base really go (a crabbing base moves a little off its command):
        # the IMU's yaw then agrees with the lidar's, which is what fusing them needs
        lyaw = math.radians(laser["rpy_deg"][2])
        legs = []
        for lg, (dx, dy, da) in zip(self.legs, moves):
            b = self.stations[lg["before"]]
            t_to = 0.5 * (lg["t_start"] + lg["t_stop"])
            seen = wrap(math.atan2(dy, dx) - da / 2 + lyaw)
            legs.append(dict(dv=M.leg_dv(t, a, (b["t0"], b["t1"]), lg["t_start"] - 0.3, t_to, ts), dir=seen,
                             speed=LEG_SPEED))
        t0 = min(s["t0"] for s in self.spins) - 0.5
        t1 = max(s["t1"] for s in self.spins) + 1.0
        m = (t >= t0) & (t <= t1)
        spin = dict(t=t[m], t_int=ts[m], gyro=g[m], acc=a[m])
        turns = []
        for s in self.spins:                                     # the lidar's turn over each spin, whole turns from odom
            i, j = s["before"], s["after"]
            mm = match(i, j)
            odo = self.stations[j]["yaw"] - self.stations[i]["yaw"]
            turn = mm.pose[2] + 2 * math.pi * round((odo - mm.pose[2]) / (2 * math.pi))
            turns.append((self.stations[i]["t1"], self.stations[j]["t0"], turn))
        imu = M.solve_imu(rests, legs, spin, imu_p, laser_yaw_turns=turns)
        odom = self.odometry(M, laser, moves, spins, turns)
        out = dict(laser=laser, imu_link=imu, odometry=odom, t=time.time(), stations=len(self.stations),
                   imu_samples=len(self.imu_t), imu_hz=round(len(self.imu_t) / max(1e-6, t[-1] - t[0]), 1))
        out[CAMERA], out["camera_note"] = self.solve_camera(M, laser, pts)
        return out

    def solve_camera(self, M, laser, pts) -> tuple:
        """The D435 from the stations' depth frames, against the lidar just solved: (frame or None, why not). Never
        fails the run: the lidar, IMU and odometry stand without it."""
        if CAMERA not in self.priors:
            return None, "no drawn pose for the D435"
        have = [k for k, s in enumerate(self.stations) if s.get("depth") is not None]
        if not have:
            return None, ("no D435 depth during the run (turn on Robot > System > D435 depth)" if not self.n_depth
                          else "no D435 depth frame came while the robot stood still")
        lxy = np.array(laser["xyz"][:2])
        Rl = M.rot2(math.radians(laser["rpy_deg"][2]))
        views = []
        for k in have:
            s = self.stations[k]
            _, depth, K = s["depth"]
            views.append(dict(pts=M.depth_points(depth, K), heading=s["yaw"],
                              # the floor's slope is fitted over the stations on the spot (a leg's far end is 1 m off)
                              floor=s["tag"] != "leg", scan=pts[k] @ Rl.T + lxy))
        if sum(v["floor"] for v in views) < 4:
            for v in views:
                v["floor"] = True
        try:
            fr = M.solve_camera(views, M.Prior.of(self.priors[CAMERA]), laser["xyz"][2], ref_sigma=laser["sigma"])
        except ValueError as e:
            return None, f"the D435 wasn't solved: {e}"
        return fr, f"{len(have)} of {len(self.stations)} stations had a depth frame"

    def odometry(self, M, laser, moves, spins, turns) -> dict:
        """The odometry (the console's odom -> base_link: the EKF's, wheels and gyro) against the lidar, now that the
        lidar's mount is known: each leg's base move from the lidar's, each turn from the lidar's yaw."""
        mount = (laser["xyz"][0], laser["xyz"][1], math.radians(laser["rpy_deg"][2]))
        legs = []
        for lg, lm in zip(self.legs, moves):
            a, b = self.stations[lg["before"]], self.stations[lg["after"]]
            legs.append((M.between(a["pose"], b["pose"]), M.base_move(lm, mount)))
        tr = []
        for sp in spins:                                         # 30 deg station to station (the lidar's yaw differences)
            for k in range(1, len(sp["idx"])):
                o = self.stations[sp["idx"][k]]["yaw"] - self.stations[sp["idx"][k - 1]]["yaw"]
                tr.append((o, float(wrap(sp["poses"][k][2] - sp["poses"][k - 1][2]))))
        for s, (_, _, turn) in zip(self.spins, turns):           # the continuous spins: whole turns
            tr.append((self.stations[s["after"]]["yaw"] - self.stations[s["before"]]["yaw"], turn))
        f = M.odometry_fit(legs, tr)
        out = {k: (round(v, 5) if isinstance(v, float) and math.isfinite(v) else v) for k, v in f.items()}
        parts = []
        for k, what in (("k_x", "forward"), ("k_y", "sideways"), ("k_turn", "turning")):
            v = f[k]
            if math.isfinite(v):
                parts.append(f"{what} x{v:.4f} ({100 * (v - 1):+.1f}%)")
        out["summary"] = ("The robot really moves " + ", ".join(parts) + " of what its odometry says"
                          + (f"; shear {1000 * f['shear']:+.0f} mm per metre (sideways slip going forward plus "
                             f"forward slip going sideways)" if math.isfinite(f.get("shear", float("nan"))) else ""))
        return out

    board_plane = None                                           # set from the last passed BoardRun

    def save_raw(self, folder: str | Path) -> str:
        """Everything the solve used, for a second look on the PC (np.load(..., allow_pickle=True))."""
        folder = Path(os.path.expanduser(str(folder)))
        folder.mkdir(parents=True, exist_ok=True)
        f = folder / time.strftime("mounts_%Y%m%d_%H%M%S.npz")
        st = [dict({k: v for k, v in s.items() if k not in ("scan", "depth")}, scan_t=s["scan"][0], a0=s["scan"][1],
                   inc=s["scan"][2], depth_t=s["depth"][0] if s.get("depth") else None,
                   depth_K=list(s["depth"][2]) if s.get("depth") else None) for s in self.stations]
        depth = np.empty(len(self.stations), dtype=object)            # each station's D435 frame (mm) or None
        for k, s in enumerate(self.stations):
            depth[k] = s["depth"][1] if s.get("depth") else None
        np.savez_compressed(f, depth=depth, ranges=np.array([s["scan"][3] for s in self.stations], dtype=object),
                            imu_t=np.array(self.imu_t), imu_recv=np.array(self.imu_recv), imu_g=np.array(self.imu_g),
                            imu_a=np.array(self.imu_a),
                            meta=json.dumps(dict(stations=st, legs=self.legs, spins=self.spins, priors=self.priors)))
        return str(f)


class BoardRun:
    """The scan plane: a board leant on a wall ahead of the robot (its face's foot `foot` m out, touching the wall `top`
    m up). Still scans with the board at four bearings (the robot turns in place 90 deg at a time and back); run it
    at two distances (about 0.8 m and 2.5 m to the board). laser_yaw: the lidar's yaw on base_link (the last mounts
    run, else the drawing's), to find the board in the scan."""

    proc = "board"

    def __init__(self, foot: float, top: float, laser_yaw: float):
        if not (0.1 < foot < 2.0 and 0.2 < top < 2.0):
            raise ValueError("the board's foot (m out from the wall) and top (m up the wall), please")
        self.foot, self.top, self.laser_yaw = foot, top, laser_yaw
        self.steps = []
        prev = 0.0
        for h in BOARD_HEADINGS:
            if h != prev:
                self.steps.append(("turn", math.radians(h - prev), None))
            self.steps.append(("still", math.radians(h), "board"))
            prev = h
        self.steps.append(("turn", math.radians(360 - prev), None))
        self.inner = MountRun(steps=self.steps)
        self.phase = "start"
        self.result = None
        self.error = ""
        self.odom = None

    def tick(self, now, pose, mcu):
        tw = self.inner.tick(now, pose, mcu)
        self.phase = self.inner.phase if self.inner.phase not in ("solving",) else "solving"
        if self.inner.phase == "failed":
            self.error = self.inner.error
        if self.inner.phase == "solving":
            try:
                self.result = self.solve()
                self.phase = "done"
            except Exception as e:                              # noqa: BLE001
                self.phase, self.error = "failed", str(e)
            self.inner.phase = self.phase
        return tw

    def feed_scan(self, *a, **k):
        self.inner.feed_scan(*a, **k)

    def feed_imu(self, *a, **k):
        pass

    def text(self) -> str:
        return self.inner.text() if self.phase not in ("done", "failed") else (
            "Done" if self.phase == "done" else f"Stopped: {self.error}")

    def progress(self) -> float:
        return self.inner.progress()

    def solve(self) -> dict:
        from omni_calib import mounts as M
        out = []
        st = self.inner.stations
        y0 = st[0]["yaw"]
        w = math.radians(BOARD_WINDOW_DEG)
        for s in st:
            p = M.scan_points(s["scan"][3], s["scan"][1], s["scan"][2], angles=s["scan"][4])
            # the board stood dead ahead at the start; after turning psi it is at -psi on the base, minus the lidar's yaw
            b = wrap(-(s["yaw"] - y0) - self.laser_yaw)
            out.append(M.board_heights(p, self.foot, self.top, (b - w, b + w)))
        return dict(obs=out, foot=self.foot, top=self.top, gap_m=[round(o["gap_m"], 4) for o in out],
                    wall_m=[round(o["wall_m"], 3) for o in out], t=time.time())
