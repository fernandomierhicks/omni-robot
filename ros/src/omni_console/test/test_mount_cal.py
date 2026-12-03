"""The Sensor mounts run (mount_cal.py) end to end on a small kinematic robot: the console's ticks drive it, a room is
ray-cast from a lidar planted off its drawing, an IMU with a lever arm and a turned, tilted board feels the motion on
a sloping floor; the solve must find what was planted. Then the console verbs round it."""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "omni_calib"))

from omni_calib import mounts as M                         # noqa: E402
from omni_console import mount_cal as MC                   # noqa: E402

ROOM = [((-2.0, -1.5), (3.0, -1.5)), ((3.0, -1.5), (3.0, 2.5)), ((3.0, 2.5), (-2.0, 2.5)), ((-2.0, 2.5), (-2.0, -1.5)),
        ((1.0, 0.8), (1.6, 0.8)), ((1.6, 0.8), (1.6, 1.3)), ((1.6, 1.3), (1.0, 1.3)), ((1.0, 1.3), (1.0, 0.8)),
        ((-1.2, -0.6), (-0.7, -1.1)), ((2.2, -1.5), (3.0, -0.9))]


HEIGHTS = [2.4] * 4 + [0.45] * 4 + [2.4, 2.4]              # m: the walls, a low box (a seat), two wall corners
D435_K = (223.4, 223.4, 212.0, 120.0)                       # 424 x 240 at 87 deg across (the realsense node's default)


def render_depth(pose, cam_xyz, R_cb, rng, w=424, h=240, K=D435_K):
    """The D435's depth (uint16 mm, optical frame) from a base at pose: the floor is the base's z = 0 (it stands on
    it), the ROOM's segments stand up to HEIGHTS. Noise grows with the square of the range (est for a D435)."""
    fx, fy, cx, cy = K
    v, u = np.mgrid[0:h, 0:w]
    d_opt = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, float)], axis=-1).reshape(-1, 3)
    d_b = d_opt @ (R_cb @ M.BODY_TO_OPTICAL).T                # the rays in base axes; t is the optical depth
    c = np.asarray(cam_xyz, float)
    t = np.full(len(d_b), np.inf)
    down = d_b[:, 2] < -1e-9
    t[down] = -c[2] / d_b[down, 2]
    x, y, a = pose
    Rw = M.rot2(a)
    o = np.array([x, y]) + Rw @ c[:2]
    dw = d_b[:, :2] @ Rw.T
    for ((x1, y1), (x2, y2)), top in zip(ROOM, HEIGHTS):
        e = np.array([x2 - x1, y2 - y1])
        wv = np.array([x1 - o[0], y1 - o[1]])
        den = dw[:, 0] * (-e[1]) - dw[:, 1] * (-e[0])
        with np.errstate(divide="ignore", invalid="ignore"):
            tt = (wv[0] * (-e[1]) - wv[1] * (-e[0])) / den
            uu = (dw[:, 0] * wv[1] - dw[:, 1] * wv[0]) / den
        z = c[2] + tt * d_b[:, 2]
        ok = (np.abs(den) > 1e-12) & (tt > 0) & (uu >= 0) & (uu <= 1) & (z >= 0) & (z <= top)
        t[ok] = np.minimum(t[ok], tt[ok])
    t = t + rng.normal(0, 1, len(t)) * (0.001 + 0.003 * np.minimum(t, 10) ** 2)
    mm = np.where(np.isfinite(t) & (t < 8.0) & (t > 0.1), np.round(1000 * t), 0)
    return mm.reshape(h, w).astype(np.uint16)


def raycast(pose, n=720, noise=0.003, rng=None):
    x, y, a = pose
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    d = np.column_stack([np.cos(ang + a), np.sin(ang + a)])
    r = np.full(n, np.inf)
    for (x1, y1), (x2, y2) in ROOM:
        e = np.array([x2 - x1, y2 - y1])
        w = np.array([x1 - x, y1 - y])
        den = d[:, 0] * (-e[1]) - d[:, 1] * (-e[0])
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (w[0] * (-e[1]) - w[1] * (-e[0])) / den
            u = (d[:, 0] * w[1] - d[:, 1] * w[0]) / den
        ok = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        r[ok] = np.minimum(r[ok], t[ok])
    if rng is not None:
        r = r + rng.normal(0, noise, n)
    return ang, r


class Robot:
    """A base with a first-order velocity lag, a crabbing bias and a wandering spin centre (wheel imbalance)."""

    cam = None                                             # (xyz, R camera -> base): a D435 when set

    def __init__(self, laser_xy, laser_yaw, imu_xy, R_bi, slope, rng, odo_k=(1.0, 1.0, 1.0), crab=0.004):
        self.p = np.array([0.4, 0.3, 0.2])
        self.odo = self.p.copy()                           # what the robot's odometry says: true / odo_k per axis
        self.odo_k = np.asarray(odo_k, float)
        self.crab = crab
        self.v = np.zeros(3)                               # body vx, vy, wz
        self.laser_xy, self.laser_yaw, self.imu_xy, self.R_bi = laser_xy, laser_yaw, np.array(imu_xy), R_bi
        self.slope, self.rng = np.asarray(slope), rng
        self.imu_hist = []

    def imu_world(self):
        c, s = math.cos(self.p[2]), math.sin(self.p[2])
        return self.p[:2] + np.array([c * self.imu_xy[0] - s * self.imu_xy[1], s * self.imu_xy[0] + c * self.imu_xy[1]])

    def step(self, cmd, dt):
        self.v += (np.asarray(cmd) * np.array([1.0, 1.0, 1.0]) - self.v) * min(1.0, dt / 0.12)
        crab = np.array([0.0, self.crab * self.v[0], 0.0])  # drifts sideways going forward (slip the wheels don't see)
        c, s = math.cos(self.p[2]), math.sin(self.p[2])
        vb = self.v + crab
        self.p += dt * np.array([c * vb[0] - s * vb[1], s * vb[0] + c * vb[1], vb[2]])
        vo = self.v / self.odo_k                           # the wheels' view: scaled, blind to the crab (slip)
        co, so = math.cos(self.odo[2]), math.sin(self.odo[2])
        self.odo += dt * np.array([co * vo[0] - so * vo[1], so * vo[0] + co * vo[1], vo[2]])
        self.imu_hist.append(self.imu_world())

    def imu_sample(self, dt):
        h = self.imu_hist
        a_w = (h[-1] - 2 * h[-2] + h[-3]) / dt ** 2
        c, s = math.cos(self.p[2]), math.sin(self.p[2])
        a_b = np.array([c * a_w[0] + s * a_w[1], -s * a_w[0] + c * a_w[1], 0.0])
        sl = M.rot2(-self.p[2]) @ self.slope
        up = np.array([sl[0], sl[1], 1.0])
        a_b = a_b + M.G * up / np.linalg.norm(up)
        Ri = self.R_bi.T
        acc = Ri @ a_b + np.array([0.02, -0.03, 0.0]) + self.rng.normal(0, 0.02, 3)
        gyro = Ri @ np.array([0.0, 0.0, self.v[2]]) + self.rng.normal(0, 0.002, 3)
        return gyro, acc

    def laser_pose(self):
        c, s = math.cos(self.p[2]), math.sin(self.p[2])
        return (self.p[0] + c * self.laser_xy[0] - s * self.laser_xy[1],
                self.p[1] + s * self.laser_xy[0] + c * self.laser_xy[1], self.p[2] + self.laser_yaw)


def drive(run, robot, rng, t_max=600.0, rtf=1.0):
    """rtf: physics seconds per console (wall) second; the IMU's stamps are physics time, as in the sim."""
    dt, t, cmd = 0.005, 0.0, (0.0, 0.0, 0.0)
    for _ in range(3):
        robot.imu_hist.append(robot.imu_world())
    k = 0
    while t < t_max and run.phase in ("start", "run"):
        robot.step(cmd, dt)
        t += dt
        k += 1
        if k % 2 == 0:                                       # IMU 100 Hz, stamped on another clock, received late
            g, a = robot.imu_sample(dt)
            run.feed_imu((t + 0.03 + 0.1 * rng.random()) / rtf, t - 1000.0, g, a)
        if k % 16 == 0:                                      # scans 12.5 Hz
            ang, r = raycast(robot.laser_pose(), rng=rng)
            run.feed_scan(t / rtf, 0.0, 0.0, r, ang)
        # the D435 (6 Hz on the robot): rendered once a second, and only standing still, to keep the test quick
        if robot.cam is not None and k % 200 == 0 and np.abs(robot.v).max() < 1e-3:
            run.feed_depth(t / rtf, render_depth(tuple(robot.p), robot.cam[0], robot.cam[1], rng), D435_K)
        if k % 10 == 0:                                      # the console's 20 Hz
            odo = tuple(robot.odo)
            mcu = dict(vx=robot.v[0], vy=robot.v[1], wz=robot.v[2])
            cmd = run.tick(t / rtf, odo, mcu)
            run.text(), run.progress()                       # the console reads both on every tick
    return t


def test_mount_run_finds_the_planted_mounts():
    rng = np.random.default_rng(5)
    laser_xy, laser_yaw = (0.117, 0.004), math.radians(-1.4)
    imu_xy, R_bi = (0.088, 0.023), M.rpy_to_R(math.radians(0.9), math.radians(-0.6), math.radians(91.0))
    robot = Robot(laser_xy, laser_yaw, imu_xy, R_bi, (math.radians(0.3), math.radians(-0.2)), rng)
    run = MC.MountRun()
    t = drive(run, robot, rng)
    assert run.phase == "solving", run.error
    assert t < 360, f"the run took {t:.0f} s"
    res = run.solve()
    L, I = res["laser"], res["imu_link"]
    assert L["xyz"][0] == pytest.approx(laser_xy[0], abs=3e-3)
    assert L["xyz"][1] == pytest.approx(laser_xy[1], abs=3e-3)
    assert L["rpy_deg"][2] == pytest.approx(math.degrees(laser_yaw), abs=0.5)
    R = M.rpy_to_R(*[math.radians(v) for v in I["rpy_deg"]])
    assert math.degrees(M.angle_between(R, R_bi)) < 1.5
    assert I["xyz"][0] == pytest.approx(imu_xy[0], abs=8e-3)
    assert I["xyz"][1] == pytest.approx(imu_xy[1], abs=8e-3)
    assert I["measured"]["gyro_scale"] == pytest.approx(1.0, abs=0.01)


def test_mount_run_places_the_d435_from_floor_and_walls():
    """A D435 planted 3-6 mm and about 1.5 deg off its drawn pose (the 15 deg mount): the floor gives its height and
    tilt, the walls the lidar sees its place and heading, from the same run."""
    rng = np.random.default_rng(21)
    R_bi = M.rpy_to_R(0.0, math.radians(-9.5), math.pi)
    robot = Robot((0.117, 0.004), math.radians(-1.4), (0.091, 0.014), R_bi, (math.radians(0.3), 0.0), rng)
    cam_xyz = np.array([0.208, 0.013, 0.127])
    cam_rpy = (math.radians(0.8), math.radians(16.3), math.radians(-1.2))
    robot.cam = (cam_xyz, M.rpy_to_R(*cam_rpy))
    run = MC.MountRun()
    drive(run, robot, rng)
    assert run.phase == "solving", run.error
    assert sum(s["depth"] is not None for s in run.stations) == len(run.stations)
    res = run.solve()
    C = res[MC.CAMERA]
    assert C is not None, res["camera_note"]
    m = C["measured"]
    assert m["floor_views"] >= 25 and m["wall_views"] >= 25
    assert C["xyz"][2] == pytest.approx(cam_xyz[2], abs=2e-3)
    assert C["xyz"][0] == pytest.approx(cam_xyz[0], abs=4e-3)
    assert C["xyz"][1] == pytest.approx(cam_xyz[1], abs=4e-3)
    R = M.rpy_to_R(*[math.radians(v) for v in C["rpy_deg"]])
    assert math.degrees(M.angle_between(R, robot.cam[1])) < 0.3
    assert C["rpy_deg"][2] == pytest.approx(math.degrees(cam_rpy[2]), abs=0.3)
    from omni_calib.results import passes
    ok, fails = passes("d435_link_mount", dict(floor_rms_mm=m["floor_rms_mm"], tilt_rms_deg=m["tilt_rms_deg"],
                                               height_spread_mm=m["height_spread_mm"], wall_rms_mm=m["wall_rms_mm"],
                                               halves_apart_mm=max(m["halves_apart_mm"]),
                                               halves_apart_deg=m["halves_apart_deg"]))
    assert ok, fails


def test_mount_run_without_depth_leaves_the_d435_out():
    rng = np.random.default_rng(5)
    robot = Robot((0.117, 0.004), math.radians(-1.4), (0.088, 0.023), M.rpy_to_R(0.0, 0.0, math.radians(91.0)),
                  (0.0, 0.0), rng)
    run = MC.MountRun()
    drive(run, robot, rng)
    res = run.solve()
    assert res[MC.CAMERA] is None and "depth" in res["camera_note"]
    assert res["laser"]["xyz"][0] == pytest.approx(0.117, abs=3e-3)


def test_clock_map_follows_a_slow_stamp_clock_and_batches():
    """Stamps from a clock at half the wall's rate (the sim at rtf 0.5), received in 10 Hz batches."""
    rng = np.random.default_rng(0)
    wall = np.arange(0, 200, 0.01)
    stamps = 4.0 + 0.5 * wall
    recv = np.ceil(wall / 0.1) * 0.1 + 0.02 + rng.random(len(wall)) * 0.002     # delivered at the batch's end
    got = MC.clock_map(stamps, recv)
    assert np.percentile(np.abs(got - wall), 95) < 0.12            # within a batch the whole way
    assert np.abs(got - wall).max() < 0.15
    real = MC.clock_map(wall + 1000.0, recv)                        # a real-time clock: rate 1
    assert np.percentile(np.abs(real - wall), 95) < 0.12


def test_mount_run_at_half_real_time_integrates_in_the_sensors_own_seconds():
    rng = np.random.default_rng(8)
    R_bi = M.rpy_to_R(math.radians(0.9), math.radians(-0.6), math.radians(91.0))
    robot = Robot((0.117, 0.004), math.radians(-1.4), (0.088, 0.023), R_bi, (math.radians(0.3), math.radians(-0.2)), rng)
    run = MC.MountRun()
    drive(run, robot, rng, rtf=0.5)
    assert run.phase == "solving", run.error
    res = run.solve()
    I = res["imu_link"]
    assert I["measured"]["gyro_scale"] == pytest.approx(1.0, abs=0.02)
    assert I["xyz"][0] == pytest.approx(0.088, abs=8e-3) and I["xyz"][1] == pytest.approx(0.023, abs=8e-3)
    R = M.rpy_to_R(*[math.radians(v) for v in I["rpy_deg"]])
    assert math.degrees(M.angle_between(R, R_bi)) < 1.5


def test_odometry_scale_and_crab_against_the_lidar():
    """Odometry that reads 3% short forward, 5% long sideways and 2% long turning, and doesn't see a 4 mm/m crab."""
    rng = np.random.default_rng(11)
    R_bi = M.rpy_to_R(0.0, math.radians(-9.5), math.pi)
    robot = Robot((0.12, 0.0), math.radians(-6.0), (0.091, 0.014), R_bi, (0.0, 0.0), rng, odo_k=(1.03, 0.95, 0.98),
                  crab=0.03)
    run = MC.MountRun()
    drive(run, robot, rng)
    assert run.phase == "solving", run.error
    res = run.solve()
    od = res["odometry"]
    assert od["k_x"] == pytest.approx(1.03, abs=0.01)
    assert od["k_y"] == pytest.approx(0.95, abs=0.01)
    assert od["k_turn"] == pytest.approx(0.98, abs=0.005)
    # a crab only forward (30 mm per metre of true travel): the shear sees all of it, each crab half (the other half
    # looks like the lidar's yaw: mounts.odometry_fit)
    assert od["shear"] == pytest.approx(0.03 * 1.03, abs=0.004)
    assert od["crab_x"] == pytest.approx(0.03 * 1.03 / 2, abs=0.004)
    yaws = res["laser"]["measured"]["legs_yaw_deg"]                 # forward / back legs against sideways ones
    assert np.mean([yaws[i] for i in (0, 1, 4, 5)]) - np.mean([yaws[i] for i in (2, 3, 6, 7)]) == pytest.approx(
        -math.degrees(0.03), abs=0.3)
    assert "forward x1.03" in od["summary"]


def test_clock_map_follows_a_wandering_sim_rate():
    """The sim's real-time factor wandering between 0.35 and 0.51 (as on Dec 2): within a batch everywhere."""
    rng = np.random.default_rng(1)
    wall = np.arange(0, 250, 0.01)
    rate = 0.43 + 0.08 * np.sin(wall / 17.0) + 0.02 * np.sin(wall / 3.1)
    stamps = 5.0 + np.concatenate([[0.0], np.cumsum(rate[1:] * np.diff(wall))])
    recv = np.ceil(wall / 0.1) * 0.1 + 0.02 + rng.random(len(wall)) * 0.002
    got = MC.clock_map(stamps, recv)
    assert np.percentile(np.abs(got - wall), 99) < 0.2


def test_plan_turns_back_to_where_it_started():
    steps = MC.plan()
    turned = sum(a for k, a, _ in steps if k == "turn")
    assert abs(turned) < 1e-9
    assert sum(1 for k, *_ in steps if k == "still") == 1 + 12 + 12 + 8 + 4
    assert sum(1 for k, *_ in steps if k == "leg") == 8


def test_a_run_without_scans_stops_with_a_reason():
    run = MC.MountRun()
    t = 0.0
    while t < 30 and run.phase in ("start", "run"):
        run.tick(t, (0.0, 0.0, 0.0), dict(vx=0.0, vy=0.0, wz=0.0))
        t += 0.05
    assert run.phase == "failed" and "scan" in run.error


def test_console_verbs(tmp_path):
    from omni_console.missions import Console
    c = Console()
    c.mounts_dir = str(tmp_path)
    r = c.command("calib_mounts", {})
    assert r.ok and r.data["priors"]["laser"]["xyz"][0] == pytest.approx(0.12)
    r = c.command("calib_priors", {"laser": dict(xyz=[0.121, 0.0, 0.16], rpy_deg=[0, 0, 90])})
    assert r.ok and c.mounts_priors()["laser"]["rpy_deg"][2] == 90
    assert not c.command("calib_priors", {"laser": dict(xyz=[5, 0, 0], rpy_deg=[0, 0, 0])}).ok
    r = c.command("calib_priors", {"d435_link": dict(xyz=[0.212, 0.0175, 0.131], rpy_deg=[0, 20, 0])})
    assert r.ok and c.mounts_priors()["d435_link"]["rpy_deg"][1] == 20
    assert "d435_link" in r.data["runs"]
    assert not c.command("calib_mounts_use", {}).ok          # nothing passed yet
    assert not c.command("calib_board", {"foot": 0.5, "top": 0.4}).ok or c.odom_pose is not None
