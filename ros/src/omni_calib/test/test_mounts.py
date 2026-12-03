"""omni_calib.mounts on synthetic data: a room ray-cast from a lidar placed off its drawing, an IMU with a lever arm,
a tilt and a yaw, a sloping floor; the solvers must find what was planted."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from omni_calib import mounts as M  # noqa: E402

ROOM = [((-2.0, -1.5), (3.0, -1.5)), ((3.0, -1.5), (3.0, 2.5)), ((3.0, 2.5), (-2.0, 2.5)), ((-2.0, 2.5), (-2.0, -1.5)),
        ((1.0, 0.8), (1.6, 0.8)), ((1.6, 0.8), (1.6, 1.3)), ((1.6, 1.3), (1.0, 1.3)), ((1.0, 1.3), (1.0, 0.8)),
        ((-1.2, -0.6), (-0.7, -1.1)), ((2.2, -1.5), (3.0, -0.9))]


def raycast(pose, segs=ROOM, n=720, noise=0.002, rng=None):
    x, y, a = pose
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    d = np.column_stack([np.cos(ang + a), np.sin(ang + a)])
    r = np.full(n, np.inf)
    for (x1, y1), (x2, y2) in segs:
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


def base_to_laser(base, laser_xy, laser_yaw):
    c, s = math.cos(base[2]), math.sin(base[2])
    return (base[0] + c * laser_xy[0] - s * laser_xy[1], base[1] + s * laser_xy[0] + c * laser_xy[1],
            base[2] + laser_yaw)


def test_icp_recovers_a_known_move():
    rng = np.random.default_rng(0)
    p0, p1 = (0.3, 0.2, 0.1), (0.35, 0.17, 0.25)
    a0, r0 = raycast(p0, rng=rng)
    a1, r1 = raycast(p1, rng=rng)
    ref = M.scan_points(r0, 0, 0, angles=a0)
    pts = M.scan_points(r1, 0, 0, angles=a1)
    truth = M.between(p0, p1)
    m = M.icp(ref, pts, init=(0.0, 0.0, truth[2] + 0.05))
    assert np.allclose(m.pose[:2], truth[:2], atol=2e-3)
    assert abs(M.wrap(m.pose[2] - truth[2])) < math.radians(0.1)


def stations(laser_xy, laser_yaw, centre=(0.4, 0.3), headings=None, rng=None):
    """Still lidar poses (by ICP against the first scan) round a spin about centre."""
    headings = headings if headings is not None else np.radians(np.arange(0, 360, 30))
    scans = []
    for h in headings:
        lp = base_to_laser((centre[0], centre[1], h), laser_xy, laser_yaw)
        a, r = raycast(lp, rng=rng)
        scans.append(M.scan_points(r, 0, 0, angles=a))
    model = M.normals(scans[0])
    poses = [(0.0, 0.0, 0.0)]
    for h, s in zip(headings[1:], scans[1:]):
        poses.append(M.icp(scans[0], s, init=(0.0, 0.0, h - headings[0]), ref_model=model).pose)
    return poses


def test_lidar_xy_and_yaw_from_spins_and_legs():
    rng = np.random.default_rng(1)
    laser_xy, laser_yaw = (0.123, -0.006), math.radians(91.3)       # 0 deg mark to the left, 6 mm right of drawn
    poses = stations(laser_xy, laser_yaw, rng=rng)
    c = M.rotation_centre(poses)
    # the legs: 0.5 m each way from the centre, the base turning 0.4 deg on the way
    moves, dirs = [], []
    for beta in (0, math.pi / 2, math.pi, -math.pi / 2):
        b0 = (0.4, 0.3, 0.2)
        b1 = (0.4 + 0.5 * math.cos(0.2 + beta), 0.3 + 0.5 * math.sin(0.2 + beta), 0.2 + math.radians(0.4))
        l0, l1 = base_to_laser(b0, laser_xy, laser_yaw), base_to_laser(b1, laser_xy, laser_yaw)
        s0 = M.scan_points(raycast(l0, rng=rng)[1], 0, 0, angles=raycast(l0)[0])
        s1 = M.scan_points(raycast(l1, rng=rng)[1], 0, 0, angles=raycast(l1)[0])
        guess = M.between(l0, l1)
        moves.append(M.icp(s0, s1, init=(guess[0] + 0.03, guess[1] - 0.02, guess[2])).pose)
        dirs.append(beta)
    prior = M.Prior((0.120, 0.0, 0.163), (0.0, 0.0, 0.0))
    res = M.solve_laser([poses], moves, dirs, None, prior)
    assert res["xyz"][0] == pytest.approx(laser_xy[0], abs=2e-3)
    assert res["xyz"][1] == pytest.approx(laser_xy[1], abs=2e-3)
    assert res["rpy_deg"][2] == pytest.approx(math.degrees(laser_yaw), abs=0.2)
    assert res["measured"]["spins"][0]["circle_rms_mm"] < 2.0
    assert c["n"] == 12


def test_scan_plane_from_a_leant_board():
    """A lidar 163 mm up, pitched 0.8 deg nose down and rolled -0.5 deg: the board's points give it back."""
    z, roll, pitch, yaw = 0.163, math.radians(-0.5), math.radians(0.8), 0.0
    R = M.rpy_to_R(roll, pitch, yaw)
    foot, top = 0.55, 0.40
    obs = []
    for dist in (0.8, 2.4):
        for brg in np.radians([0, 90, 180, 270]):
            # the wall dist + foot ahead along brg (in the lidar's frame), the board's face in front of it
            pts = []
            for b in np.radians(np.linspace(-25, 25, 120)) + brg:
                v = R @ np.array([math.cos(b), math.sin(b), 0.0])
                n = np.array([math.cos(brg), math.sin(brg), 0.0])
                o = np.array([0.0, 0.0, z])
                wall = dist + foot
                tw = wall / (v @ n)
                # the board's face: points at distance (wall - foot(1 - h/top)) along n at height h
                # solve along the ray: s(t) = n.(o + t v), h(t) = (o + t v)_z; s = wall - foot (1 - h / top)
                k = n @ v - foot / top * v[2]
                tb = (wall - foot + foot / top * z) / k
                hit_h = z + tb * v[2]
                lateral = abs((o + tb * v)[0] * -n[1] + (o + tb * v)[1] * n[0])
                t = tb if (0 < hit_h < top and lateral < 0.25) else tw
                p = o + t * v
                q = R.T @ (p - o)                          # back into the lidar's frame (in its plane)
                pts.append(q[:2])
            obs.append(M.board_heights(np.array(pts), foot, top, (brg - math.radians(25), brg + math.radians(25))))
    pl = M.scan_plane(obs)
    assert pl["z"] == pytest.approx(z, abs=1e-3)
    assert math.degrees(pl["pitch"]) == pytest.approx(math.degrees(pitch), abs=0.05)
    assert math.degrees(pl["roll"]) == pytest.approx(math.degrees(roll), abs=0.05)


def imu_data(r_xy, R_bi, slope, rng, bias=(0.03, -0.02, 0.0)):
    """Rest means at headings, legs' dv, and continuous spins for an IMU at r_xy (base axes) rotated R_bi (imu->base)
    on a floor sloping by slope (rad, world x / y)."""
    Ri = R_bi.T
    bias = np.array(bias)

    def up_base(psi):
        s = M.rot2(-psi) @ np.asarray(slope)
        u = np.array([s[0], s[1], 1.0])
        return u / np.linalg.norm(u)

    rests = []
    for psi in np.radians(np.arange(0, 360, 30)):
        rests.append((Ri @ (M.G * up_base(psi)) + bias + rng.normal(0, 0.003, 3), psi))
    legs = []
    for beta in (0, math.pi / 2, math.pi, -math.pi / 2):
        v = 0.25
        dv = Ri @ (v * np.array([math.cos(beta), math.sin(beta), 0.0])) + rng.normal(0, 0.004, 3)
        legs.append(dict(dv=dv, dir=beta, speed=v))
    # spins: rate profile up to +-2 rad/s and back, 100 Hz
    t = np.arange(0, 40, 0.01)
    w = 2.0 * np.sin(2 * math.pi * t / 20) * np.minimum(1, t / 2)
    alpha = np.gradient(w, t)
    psi = np.concatenate([[0], np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(t))])
    r = np.asarray(r_xy)
    gyro, acc = [], []
    for wi, ai, pi in zip(w, alpha, psi):
        a_b = np.array([-wi ** 2 * r[0] - ai * r[1], -wi ** 2 * r[1] + ai * r[0], 0.0]) + M.G * up_base(pi)
        acc.append(Ri @ a_b + bias + rng.normal(0, 0.03, 3))
        gyro.append(Ri @ np.array([0.0, 0.0, wi]) + rng.normal(0, 0.002, 3))
    return rests, legs, dict(t=t, gyro=np.array(gyro), acc=np.array(acc))


def test_imu_rotation_and_lever_arm():
    rng = np.random.default_rng(2)
    R_bi = M.rpy_to_R(math.radians(1.2), math.radians(-0.7), math.radians(-88.5))   # board turned, tilted
    r_xy = (0.092, 0.021)
    rests, legs, spin = imu_data(r_xy, R_bi, (math.radians(0.4), math.radians(-0.3)), rng)
    prior = M.Prior((0.09, 0.02, 0.11), (0.0, 0.0, -90.0))
    res = M.solve_imu(rests, legs, spin, prior)
    R = M.rpy_to_R(*[math.radians(v) for v in res["rpy_deg"]])
    assert math.degrees(M.angle_between(R, R_bi)) < 0.6
    assert res["xyz"][0] == pytest.approx(r_xy[0], abs=4e-3)
    assert res["xyz"][1] == pytest.approx(r_xy[1], abs=4e-3)
    assert res["measured"]["floor_slope_deg"][0] == pytest.approx(0.4, abs=0.1)


def test_level_separates_mount_tilt_from_floor_slope():
    rng = np.random.default_rng(3)
    R_bi = M.rpy_to_R(math.radians(2.0), math.radians(1.0), 0.0)
    rests, _, _ = imu_data((0, 0), R_bi, (math.radians(1.5), 0.0), rng, bias=(0, 0, 0))
    lv = M.imu_level([r[0] for r in rests], [r[1] for r in rests], np.eye(3))
    up_true = R_bi.T @ np.array([0, 0, 1.0])
    assert math.degrees(math.acos(min(1, np.dot(lv["up_imu"], up_true)))) < 0.05
    assert math.degrees(lv["floor_slope_rad"][0]) == pytest.approx(1.5, abs=0.05)


def test_rotation_centre_refuses_too_little_turn():
    with pytest.raises(ValueError):
        M.rotation_centre([(0, 0, 0), (0.01, 0, 0.1), (0.02, 0, 0.2)])


def test_depth_floor_gives_the_cameras_height_and_tilt():
    """A flat floor seen by a camera 131 mm up, pitched 17 deg down and rolled 1 deg, against a drawing of 15 deg:
    depth_points (the optical frame's image) and floor_plane must give the height and base_link's up."""
    R_cb = M.rpy_to_R(math.radians(1.0), math.radians(17.0), math.radians(-2.0))
    K, w, h = (223.4, 223.4, 212.0, 120.0), 424, 240
    v, u = np.mgrid[0:h, 0:w]
    d_opt = np.stack([(u - K[2]) / K[0], (v - K[3]) / K[1], np.ones((h, w))], axis=-1).reshape(-1, 3)
    d_b = d_opt @ (R_cb @ M.BODY_TO_OPTICAL).T
    t = np.where(d_b[:, 2] < -1e-9, 0.131 / np.maximum(-d_b[:, 2], 1e-9), 0.0)
    rng = np.random.default_rng(2)
    depth = np.round(1000 * (t + rng.normal(0, 0.002, len(t)))).clip(0, 65535).reshape(h, w).astype(np.uint16)
    pts = M.depth_points(depth, K)
    f = M.floor_plane(pts, M.rpy_to_R(0.0, math.radians(15.0), 0.0), 0.13)
    assert f["h"] == pytest.approx(0.131, abs=1e-3)
    assert math.degrees(math.acos(min(1.0, float(f["up"] @ R_cb[2])))) < 0.1
