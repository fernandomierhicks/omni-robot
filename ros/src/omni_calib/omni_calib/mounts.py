"""Where the lidar and the IMU sit on base_link, measured from the robot's own motion (Dec 1, Fernando: "calibrate out
positions of imu and LiDAR experimentally", generic, run often from the console). ROS-free; the console's Sensor
mounts tab (omni_console/mount_cal.py) drives the robot and feeds these.

base_link is the floor under the point the robot spins about when told to turn in place (the kinematic centre Nav2's
footprint and controller assume), z up. Nothing here knows a particular robot: the drawn poses (CAD) come in as priors
and only say which way round a sensor is and what to compare with.

  scan_points / icp       a still scan as points; point-to-line ICP between two still scans
  rotation_centre         still lidar poses round an in-place spin -> the spin centre in the lidar's frame
                          (the lidar's x, y on base_link once its yaw is known)
  travel_yaw              still lidar poses before and after straight legs in known base directions -> the lidar's yaw
  imu_rotation            the IMU's up (gravity at rest, the floor's slope taken out over several headings) and its
                          velocity change on the legs -> the IMU's full rotation on base_link
  imu_lever_arm           gyro + accelerometer through continuous spins -> the IMU's x, y from the spin centre
  board_heights / scan_plane   a board leant on a wall -> the scan plane's height, roll and pitch over the floor
  solve                   all of it -> base_link -> laser and base_link -> imu_link, each with sigma and its
                          distance from the drawing
  base_move / odometry_fit   then the odometry against the lidar (the reference once its mount is known): forward,
                          sideways and turn scale factors and the crab, in that order because a lidar yaw error
                          turns every leg the same way while a wheel error depends on the direction
  depth_points / floor_plane / camera_from_walls / solve_camera   a depth camera (the D435, Dec 2) from the same still
                          stations, no target: the floor in its depth image gives its height, roll and pitch (the
                          floor's slope taken out over the headings, as for the IMU); its depth points in a band round
                          the scan plane's height, matched to the lidar's scan of the same walls at the same moment,
                          give its x, y and yaw on base_link

Sign conventions: poses (x, y, yaw); rotations R map the sensor's frame into base_link (v_base = R v_sensor);
roll, pitch, yaw are R = Rz(yaw) Ry(pitch) Rx(roll) (ROS's fixed-axis rpy).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

G = 9.80665
XY_SIGMA_MAX = 0.008          # m: an IMU lever arm less certain than this keeps the drawing's x, y


# -- small helpers ---------------------------------------------------------------------------------------------------

def wrap(a):
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


def rot2(a) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def rpy_to_R(roll, pitch, yaw) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw),
                              math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R) -> tuple:
    R = np.asarray(R, float)
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])


def angle_between(Ra, Rb) -> float:
    c = (np.trace(np.asarray(Ra).T @ np.asarray(Rb)) - 1) / 2
    return math.acos(max(-1.0, min(1.0, c)))


def compose(a, b):
    """Pose a then b (b in a's frame)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], float(wrap(a[2] + b[2])))


def between(a, b):
    """b in a's frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, float(wrap(b[2] - a[2])))


# -- scans and ICP ---------------------------------------------------------------------------------------------------

def scan_points(ranges, angle_min: float, angle_inc: float, rmin: float = 0.15, rmax: float = 8.0,
                angles=None) -> np.ndarray:
    """(N, 2) points in the scan's frame from a LaserScan's ranges (bad, near and far returns dropped)."""
    r = np.asarray(ranges, float)
    a = np.asarray(angles, float) if angles is not None else angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    return np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])


def normals(pts: np.ndarray, k: int = 7):
    """Each point's line normal from its k neighbours, and how line-like they are (0 = a blob, 1 = a straight line)."""
    from scipy.spatial import cKDTree
    tree = cKDTree(pts)
    _, idx = tree.query(pts, k=min(k, len(pts)))
    nb = pts[idx]
    c = nb - nb.mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", c, c)
    w, v = np.linalg.eigh(cov)
    n = v[:, :, 0]
    flat = 1.0 - w[:, 0] / np.maximum(w[:, 1], 1e-12)
    return tree, n, flat


@dataclass
class Match:
    pose: tuple            # the moved scan's frame in the reference scan's frame (x, y, yaw)
    rms: float             # m, point-to-line, inliers
    inliers: float         # share of the moved scan's points matched
    cov: np.ndarray = field(default_factory=lambda: np.full((3, 3), np.nan))


def icp(ref: np.ndarray, pts: np.ndarray, init=(0.0, 0.0, 0.0), iters: int = 60, max_d: float = 0.5,
        min_d: float = 0.05, ref_model=None) -> Match:
    """Point-to-line ICP: the pose of pts' frame in ref's frame. A Huber weight and a shrinking gate (max_d down to
    min_d) let it start from an odometry guess of a few cm / degrees. ref_model: normals(ref), to reuse."""
    tree, nrm, flat = ref_model if ref_model is not None else normals(ref)
    x = np.array(init, float)
    gate = max_d
    for it in range(iters):
        R = rot2(x[2])
        p = pts @ R.T + x[:2]
        d, j = tree.query(p)
        ok = (d < gate) & (flat[j] > 0.8)
        if ok.sum() < 20:
            break
        q, n, pp, src = ref[j[ok]], nrm[j[ok]], p[ok], pts[ok]
        e = np.einsum("ni,ni->n", pp - q, n)
        Rp = src @ R.T
        J = np.column_stack([n[:, 0], n[:, 1], n[:, 0] * -Rp[:, 1] + n[:, 1] * Rp[:, 0]])
        s = max(0.01, 1.4826 * np.median(np.abs(e)))
        w = np.minimum(1.0, 1.5 * s / np.maximum(np.abs(e), 1e-9))
        H = J.T @ (J * w[:, None])
        dx = -np.linalg.solve(H + 1e-9 * np.eye(3), J.T @ (w * e))
        x += dx
        x[2] = float(wrap(x[2]))
        gate = max(min_d, min(gate, 4 * s + 0.02, gate * 0.8))
        if np.abs(dx[:2]).max() < 1e-6 and abs(dx[2]) < 1e-7 and gate <= min_d + 1e-9:
            break
    R = rot2(x[2])
    p = pts @ R.T + x[:2]
    d, j = tree.query(p)
    ok = (d < min_d) & (flat[j] > 0.8)
    e = np.einsum("ni,ni->n", p[ok] - ref[j[ok]], nrm[j[ok]]) if ok.any() else np.array([np.nan])
    rms = float(np.sqrt(np.mean(e ** 2)))
    cov = np.full((3, 3), np.nan)
    if ok.sum() > 10:
        Rp = pts[ok] @ R.T
        n = nrm[j[ok]]
        J = np.column_stack([n[:, 0], n[:, 1], n[:, 0] * -Rp[:, 1] + n[:, 1] * Rp[:, 0]])
        try:
            cov = np.linalg.inv(J.T @ J) * rms ** 2
        except np.linalg.LinAlgError:
            pass
    return Match((float(x[0]), float(x[1]), float(x[2])), rms, float(ok.mean()), cov)


# -- the lidar on base_link ------------------------------------------------------------------------------------------

def rotation_centre(poses) -> dict:
    """poses: (x, y, yaw) of the sensor at still stations round an in-place spin, in any fixed frame. The point the
    sensor turns about, in the sensor's own frame (q) and in the fixed frame (c): c = p_i + R(yaw_i) q for every
    station. rms: m, how far the stations sit off one circle (a wandering centre: uneven wheels, a sprung base
    shifting)."""
    P = np.asarray(poses, float)
    if len(P) < 3 or np.ptp(np.unwrap(P[:, 2])) < math.radians(60):
        raise ValueError("a spin centre needs at least three stations over more than 60 deg")
    A, b = [], []
    for x, y, a in P:
        A.append(np.hstack([np.eye(2), -rot2(a)]))
        b.append([x, y])
    A, b = np.vstack(A), np.concatenate(b)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = A @ sol - b
    dof = max(1, len(b) - 4)
    s2 = float(res @ res) / dof
    cov = np.linalg.inv(A.T @ A) * s2
    return dict(q=sol[2:].tolist(), c=sol[:2].tolist(), rms_m=float(np.sqrt(np.mean(res ** 2))),
                sigma_q_m=float(np.sqrt(max(cov[2, 2], cov[3, 3]))), n=len(P))


def travel_yaw(moves, dirs) -> dict:
    """moves: the sensor's (dx, dy, dyaw) over each straight leg, in its frame at the leg's start; dirs: the leg's
    direction on base_link (rad: 0 forward, pi/2 left). The sensor's yaw on base_link: the leg's direction seen by the
    sensor (half the leg's own turn taken out: the base drives on its heading as it turns) against the command.
    Legs in opposite directions cancel a base that crabs the same way both ways round."""
    phis, w = [], []
    for (dx, dy, da), beta in zip(moves, dirs):
        L = math.hypot(dx, dy)
        if L < 0.05:
            continue
        gamma = math.atan2(dy, dx) - da / 2
        phis.append(float(wrap(beta - gamma)))
        w.append(L)
    if not phis:
        raise ValueError("no leg moved far enough")
    phis, w = np.array(phis), np.array(w)
    m = math.atan2(float(np.sum(w * np.sin(phis))), float(np.sum(w * np.cos(phis))))
    dev = wrap(phis - m)
    return dict(yaw=m, spread_deg=math.degrees(float(np.ptp(dev))) if len(dev) > 1 else 0.0,
                sigma_deg=math.degrees(float(np.std(dev) / math.sqrt(len(dev)))) if len(dev) > 1 else float("nan"),
                per_leg_deg=[round(math.degrees(float(p)), 3) for p in phis])


# -- the IMU on base_link --------------------------------------------------------------------------------------------

def imu_level(acc_means, headings, R_prior) -> dict:
    """acc_means: the accelerometer's mean at rest (IMU frame, with gravity) at several base headings (rad, any zero),
    best four or more spread round a turn. The IMU's up (base_link's z in the IMU's frame) and the floor's slope here:
    a sloping floor tilts the base differently at each heading, the mount the same at all of them. R_prior: the
    IMU's rotation on base_link as far as known (its yaw places the floor's term; first order). Returns up_imu (unit),
    floor slope (rad, x/y in the frame of heading 0) and the rest residual (m/s^2)."""
    A_ = np.asarray(acc_means, float)
    psi = np.asarray(headings, float)
    if len(A_) < 2:
        raise ValueError("at least two headings")
    g = float(np.mean(np.linalg.norm(A_, axis=1)))
    U = A_ / np.linalg.norm(A_, axis=1, keepdims=True)
    Ri = np.asarray(R_prior, float).T                   # base -> imu
    # u_k = u0 + Ri @ [R(-psi_k) s, 0]: unknowns u0 (3), s (2)
    rows, rhs = [], []
    for u, p in zip(U, psi):
        M = np.zeros((3, 5))
        M[:, :3] = np.eye(3)
        Rm = rot2(-p)
        M[:, 3:] = Ri[:, :2] @ Rm
        rows.append(M)
        rhs.append(u)
    A, b = np.vstack(rows), np.concatenate(rhs)
    if len(U) < 3:                                       # two headings: the slope along their line only
        A = np.hstack([A, np.zeros((len(b), 0))])
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    u0 = sol[:3] / np.linalg.norm(sol[:3])
    res = (A @ sol - b) * g
    return dict(up_imu=u0.tolist(), floor_slope_rad=sol[3:5].tolist(), g=g,
                rest_rms=float(np.sqrt(np.mean(res ** 2))), n=len(U))


def leg_dv(t, acc, t_still, t_from, t_to, t_int=None) -> np.ndarray:
    """The velocity change the accelerometer saw from t_from to t_to (IMU frame), its rest reading over t_still
    (t0, t1) taken off first (gravity, bias, the tilt it stands at). t picks the windows; the integral runs over t_int
    (the sensor's own sample times) when given: a sim stamping in slower sim time keeps its own seconds."""
    t, acc = np.asarray(t, float), np.asarray(acc, float)
    ti = t if t_int is None else np.asarray(t_int, float)
    s = (t >= t_still[0]) & (t <= t_still[1])
    if s.sum() < 5:
        raise ValueError("no rest samples before the leg")
    a0 = acc[s].mean(axis=0)
    m = (t >= t_from) & (t <= t_to)
    if m.sum() < 5:
        raise ValueError("no samples on the leg")
    tt, aa = ti[m], acc[m] - a0
    return np.trapezoid(aa, tt, axis=0) if hasattr(np, "trapezoid") else np.trapz(aa, tt, axis=0)


def imu_rotation(up_imu, dvs, dirs, speeds, w_up: float = 20.0) -> dict:
    """The IMU's rotation on base_link (imu -> base) from its up and the legs' velocity changes: each leg's dv (IMU
    frame) is speed x its direction on base_link. A weighted Kabsch; up counts w_up legs (gravity is the cleaner
    measurement). Returns R, the legs' angular residual and the yaw spread."""
    pairs_i, pairs_b, w = [np.asarray(up_imu, float)], [np.array([0.0, 0.0, 1.0])], [w_up]
    per = []
    for dv, beta, v in zip(dvs, dirs, speeds):
        dv = np.asarray(dv, float)
        n = np.linalg.norm(dv)
        if n < 0.02:
            continue
        pairs_i.append(dv / n)
        pairs_b.append(np.array([math.cos(beta), math.sin(beta), 0.0]))
        w.append(1.0)
        per.append((dv, beta, v))
    if len(pairs_i) < 2:
        raise ValueError("no leg with a velocity change")
    Pi, Pb, w = np.array(pairs_i), np.array(pairs_b), np.array(w)
    H = (Pi * w[:, None]).T @ Pb
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    ang = []
    for dv, beta, v in per:
        db = R @ dv
        ang.append(float(wrap(math.atan2(db[1], db[0]) - beta)))
    ang = np.array(ang)
    scale = [float(np.linalg.norm(dv) / v) for dv, _, v in per if v > 0]
    return dict(R=R, leg_err_deg=[round(math.degrees(a), 3) for a in ang],
                yaw_sigma_deg=math.degrees(float(np.std(ang) / math.sqrt(len(ang)))) if len(ang) > 1 else float("nan"),
                dv_over_speed=[round(s, 3) for s in scale])


def _smooth(x, n):
    if n <= 1:
        return np.asarray(x, float)
    k = np.ones(n) / n
    xp = np.pad(np.asarray(x, float), (n // 2, n - 1 - n // 2), mode="edge")
    return np.convolve(xp, k, mode="valid")


def imu_lever_arm(t, gyro, acc, R, min_rate: float = 0.4, smooth_s: float = 0.05) -> dict:
    """Continuous in-place spins (both ways, a few rates, speeding up and slowing down): the IMU's x, y from the spin
    centre, in base_link's axes. In base axes at the IMU: a = alpha x r - w^2 r + a floor term turning with the heading
    + a constant (bias, the mount's residual tilt). Linear least squares; samples below min_rate (rad/s) still carry
    the speeding up. R: imu -> base (imu_rotation)."""
    t = np.asarray(t, float)
    gb = np.asarray(gyro, float) @ np.asarray(R).T
    ab = np.asarray(acc, float) @ np.asarray(R).T
    dt = float(np.median(np.diff(t)))
    n = max(1, int(round(smooth_s / dt)))
    w = _smooth(gb[:, 2], n)
    alpha = np.gradient(w, t)
    alpha = _smooth(alpha, n)
    psi = np.concatenate([[0.0], np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(t))])
    ax, ay = _smooth(ab[:, 0], n), _smooth(ab[:, 1], n)
    use = (np.abs(w) > min_rate) | (np.abs(alpha) > 1.0)
    if use.sum() < 50:
        raise ValueError("too little spinning")
    c, s = np.cos(psi[use]), np.sin(psi[use])
    W, Al = w[use], alpha[use]
    one, zero = np.ones(use.sum()), np.zeros(use.sum())
    # unknowns: rx, ry, cx, cy, A, B
    Ax = np.column_stack([-W ** 2, -Al, one, zero, c, s])
    Ay = np.column_stack([Al, -W ** 2, zero, one, -s, c])
    A, b = np.vstack([Ax, Ay]), np.concatenate([ax[use], ay[use]])
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = A @ sol - b
    # the samples are correlated over the smoothing window: inflate sigma by it
    s2 = float(res @ res) / max(1, len(b) - 6) * n
    cov = np.linalg.inv(A.T @ A) * s2
    return dict(xy=sol[:2].tolist(), sigma_m=float(np.sqrt(max(cov[0, 0], cov[1, 1]))),
                bias=sol[2:4].tolist(), floor_term=float(math.hypot(sol[4], sol[5])),
                rms=float(np.sqrt(np.mean(res ** 2))), max_rate=float(np.abs(w).max()), n=int(use.sum()))


def gyro_scale(t, gyro, R, yaw_from, yaw_to, t_from, t_to, t_int=None) -> float:
    """The gyro's turn over [t_from, t_to] (about base z) against the turn the lidar measured: true / gyro."""
    t = np.asarray(t, float)
    wz = (np.asarray(gyro, float) @ np.asarray(R).T)[:, 2]
    ti = t if t_int is None else np.asarray(t_int, float)
    m = (t >= t_from) & (t <= t_to)
    tt, ww = ti[m], wz[m]
    turned = float(np.sum(0.5 * (ww[1:] + ww[:-1]) * np.diff(tt)))
    return (yaw_to - yaw_from) / turned if abs(turned) > 1e-6 else float("nan")


# -- the odometry against the lidar ----------------------------------------------------------------------------------

def _T(p) -> np.ndarray:
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([[c, -s, p[0]], [s, c, p[1]], [0.0, 0.0, 1.0]])


def _p(T) -> tuple:
    return (float(T[0, 2]), float(T[1, 2]), math.atan2(T[1, 0], T[0, 0]))


def base_move(lidar_move, mount) -> tuple:
    """The base's move (in its frame at the start) from the lidar's (in the lidar's frame at the start), the lidar at
    mount (x, y, yaw) on the base: mount o lidar_move = base_move o mount."""
    M = _T(mount)
    return _p(M @ _T(lidar_move) @ np.linalg.inv(M))


def odometry_fit(legs, turns) -> dict:
    """How the robot's odometry scales against the lidar (the reference, after its mount is known).

    legs: [(odom_move, true_move)] straight legs, each (dx, dy, dyaw) in the base's frame at the leg's start;
    turns: [(odom_turn, true_turn)] rad, in-place turns between still stations.
    An omni base slips differently forward and sideways, so x and y get their own factor: true = k * odometry along
    each axis (least squares through the origin, over the legs mostly along that axis). crab_x: sideways travel per
    metre of forward odometry that the odometry didn't see (crab_y: forward per metre sideways). A rotation (the
    lidar's yaw) shows as crab_x = +a, crab_y = -a, so it can't be told from a crab that turns every direction the
    same way; what is observable is the shear, crab_x + crab_y: the wheels' sideways slip per metre forward plus
    their forward slip per metre sideways. A crab only going forward (c per metre) shows as c/2 in each and a full c
    in the shear, the other half in the lidar's yaw (travel_yaw averages the directions). k_turn: true turn /
    odometry turn."""
    O = np.array([l[0] for l in legs], float)
    B = np.array([l[1] for l in legs], float)
    out = {}
    for ax, name in ((0, "k_x"), (1, "k_y")):
        main = np.abs(O[:, ax]) > 0.6 * np.hypot(O[:, 0], O[:, 1])
        if main.sum() < 1:
            out[name], out[name + "_spread"] = float("nan"), float("nan")
            continue
        o, b = O[main, ax], B[main, ax]
        out[name] = float(b @ o / (o @ o))
        per = b / o
        out[name + "_spread"] = float(np.ptp(per)) if len(per) > 1 else 0.0
        other = 1 - ax
        # signed by the travel: a crab that follows forward speed flips sign going backward
        out["crab_" + ("x" if ax == 0 else "y")] = float(np.median((B[main, other] - O[main, other]) / o))
    if "crab_x" in out and "crab_y" in out:
        out["shear"] = out["crab_x"] + out["crab_y"]
    T = np.array(turns, float) if len(turns) else np.zeros((0, 2))
    big = np.abs(T[:, 0]) > math.radians(20) if len(T) else np.zeros(0, bool)
    if big.sum():
        o, b = T[big, 0], T[big, 1]
        out["k_turn"] = float(b @ o / (o @ o))
        per = b / o
        out["k_turn_spread"] = float(np.ptp(per)) if len(per) > 1 else 0.0
    else:
        out["k_turn"], out["k_turn_spread"] = float("nan"), float("nan")
    res = []
    for (ox, oy, _), (bx, by, _) in zip(O, B):
        k = (out["k_x"] if math.isfinite(out["k_x"]) else 1.0, out["k_y"] if math.isfinite(out["k_y"]) else 1.0)
        res.append(math.hypot(k[0] * ox - bx, k[1] * oy - by))
    out["rms_mm"] = 1000 * float(np.sqrt(np.mean(np.square(res)))) if res else float("nan")
    out["legs"], out["turns"] = len(O), int(big.sum())
    return out


# -- the scan plane: a board leant on a wall -------------------------------------------------------------------------

def _fit_line(p):
    c = p.mean(axis=0)
    _, _, vt = np.linalg.svd(p - c)
    d = vt[0]
    n = np.array([-d[1], d[0]])
    return c, d, n


def _ransac_line(p, tol, iters=300, rng=None):
    rng = rng or np.random.default_rng(0)
    best = None
    for _ in range(iters):
        i, j = rng.choice(len(p), 2, replace=False)
        d = p[j] - p[i]
        L = np.linalg.norm(d)
        if L < 0.05:
            continue
        n = np.array([-d[1], d[0]]) / L
        inl = np.abs((p - p[i]) @ n) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    return best


def board_heights(pts: np.ndarray, foot: float, top: float, window: tuple, tol: float = 0.012,
                  min_pts: int = 8) -> dict:
    """A flat board leant on a wall: its face's foot `foot` m out from the wall, its face touching the wall `top` m up.
    pts: one still scan (the lidar's frame); window: (bearing_lo, bearing_hi) rad round the board, with wall showing
    on at least one side of it. The beam meets the board's face where the face stands g out from the wall, at height
    h = top (1 - g / foot): one height per board point. Returns per point (bearing, horizontal range, h)."""
    a = np.arctan2(pts[:, 1], pts[:, 0])
    lo, hi = window
    inw = wrap(a - lo) <= wrap(hi - lo) if hi != lo else np.ones(len(a), bool)
    p = pts[inw]
    if len(p) < 2 * min_pts:
        raise ValueError("too few points in the board's window")
    rng = np.random.default_rng(1)
    first = _ransac_line(p, tol, rng=rng)
    rest = ~first
    second = np.zeros(len(p), bool)
    if rest.sum() >= min_pts:
        s = _ransac_line(p[rest], tol, rng=rng)
        second[np.flatnonzero(rest)[s]] = True
    lines = []
    for m in (first, second):
        if m.sum() >= min_pts:
            c, d, n = _fit_line(p[m])
            if n @ c < 0:
                n = -n                                    # normal away from the lidar: n.c = the line's distance
            lines.append((m, c, d, n, float(n @ c)))
    if len(lines) < 2:
        raise ValueError("found one line in the window, not a board and a wall")
    (m1, c1, d1, n1, r1), (m2, c2, d2, n2, r2) = lines
    if abs(float(d1 @ d2)) < math.cos(math.radians(8)):
        raise ValueError("the two lines in the window aren't parallel: is the board's foot square to the wall?")
    wall, board = (lines[0], lines[1]) if r1 > r2 else (lines[1], lines[0])
    _, cw, _, nw, rw = wall
    bm = board[0]
    g = rw - p[bm] @ nw                                   # each board point's distance out from the wall
    if np.any(g < -tol) or np.median(g) > foot:
        raise ValueError("the board stands further out than its foot: check the foot distance and the window")
    h = top * (1.0 - g / foot)
    bb = p[bm]
    return dict(bearing=np.arctan2(bb[:, 1], bb[:, 0]).tolist(), range=np.linalg.norm(bb, axis=1).tolist(),
                h=h.tolist(), gap_m=float(np.median(g)), wall_m=rw, n_wall=int(wall[0].sum()), n_board=int(bm.sum()))


def scan_plane(obs) -> dict:
    """obs: board_heights results from several places (at least two distances, three or more bearings in the lidar's
    frame). The beam at bearing b and horizontal range d is at h = z0 + d (a cos b + c sin b): z0 the scan plane's
    height at the lidar over the floor, (a, c) its slope, as the robot stands on its springs. With the lidar's
    rotation R = Rz Ry Rx: a = -sin(pitch), c = cos(pitch) sin(roll)."""
    B = np.concatenate([np.asarray(o["bearing"]) for o in obs])
    D = np.concatenate([np.asarray(o["range"]) for o in obs])
    Hh = np.concatenate([np.asarray(o["h"]) for o in obs])
    A = np.column_stack([np.ones_like(D), D * np.cos(B), D * np.sin(B)])
    sol, *_ = np.linalg.lstsq(A, Hh, rcond=None)
    res = A @ sol - Hh
    s2 = float(res @ res) / max(1, len(Hh) - 3)
    cov = np.linalg.inv(A.T @ A) * s2 * 8.0             # neighbouring points share a board: inflate (est)
    z0, a, c = sol
    pitch = -math.asin(max(-1.0, min(1.0, a)))
    roll = math.asin(max(-1.0, min(1.0, c / math.cos(pitch))))
    return dict(z=float(z0), roll=roll, pitch=pitch, rms_m=float(np.sqrt(np.mean(res ** 2))),
                sigma_z_m=float(math.sqrt(cov[0, 0])), sigma_tilt_deg=math.degrees(math.sqrt(max(cov[1, 1], cov[2, 2]))),
                n=len(Hh), places=len(obs))


# -- the whole calibration -------------------------------------------------------------------------------------------

@dataclass
class Prior:
    """A sensor's drawn pose on base_link (CAD): metres and degrees, ROS rpy."""
    xyz: tuple
    rpy_deg: tuple

    @property
    def R(self) -> np.ndarray:
        return rpy_to_R(*[math.radians(v) for v in self.rpy_deg])

    @classmethod
    def of(cls, d) -> "Prior":
        return cls(tuple(float(v) for v in d["xyz"]), tuple(float(v) for v in d["rpy_deg"]))


def _quat(R) -> list:
    R = np.asarray(R, float)
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
        q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
    if q[3] < 0:
        q = [-c for c in q]
    return [float(c) for c in q]


def frame_result(child: str, xyz, R, prior: Prior, sigma: dict, measured: dict) -> dict:
    """The frame for robot_frames (omni_bringup.frames.apply_calibration) and how far it is from the drawing."""
    xyz = np.asarray(xyz, float)
    d = xyz - np.asarray(prior.xyz)
    roll, pitch, yaw = R_to_rpy(R)
    return dict(child=child, parent="base_link", xyz=[round(float(v), 5) for v in xyz], quat=_quat(R),
                rpy_deg=[round(math.degrees(v), 3) for v in (roll, pitch, yaw)],
                from_drawing_mm=[round(1000 * float(v), 1) for v in d],
                moved_mm=round(1000 * float(np.linalg.norm(d)), 1),
                turned_deg=round(math.degrees(angle_between(prior.R, R)), 3),
                sigma=sigma, measured=measured)


def solve_laser(spin_poses: list, leg_moves: list, leg_dirs: list, plane: dict | None, prior: Prior) -> dict:
    """spin_poses: lists of still lidar poses, one list per spin (each in that spin's first scan's frame); leg_moves /
    leg_dirs: travel_yaw's input; plane: scan_plane's result (None: z, roll and pitch stay the drawing's)."""
    cen = [rotation_centre(p) for p in spin_poses]
    qs = np.array([c["q"] for c in cen])
    q = qs.mean(axis=0)
    ty = travel_yaw(leg_moves, leg_dirs)
    yaw = ty["yaw"]
    xy = -rot2(yaw) @ q
    if plane is not None:
        z, roll, pitch = plane["z"], plane["roll"], plane["pitch"]
    else:
        pr, pp, _ = R_to_rpy(prior.R)
        z, roll, pitch = prior.xyz[2], pr, pp
    R = rpy_to_R(roll, pitch, yaw)
    spread = float(np.max(np.linalg.norm(qs - q, axis=1))) if len(qs) > 1 else 0.0
    sigma = dict(xy_mm=round(1000 * max(max(c["sigma_q_m"] for c in cen), spread / 2), 2),
                 yaw_deg=round(ty["sigma_deg"], 3) if math.isfinite(ty["sigma_deg"]) else None,
                 z_mm=round(1000 * plane["sigma_z_m"], 2) if plane else None,
                 tilt_deg=round(plane["sigma_tilt_deg"], 3) if plane else None)
    measured = dict(spins=[dict(centre_in_lidar_mm=[round(1000 * v, 1) for v in c["q"]],
                                circle_rms_mm=round(1000 * c["rms_m"], 2), stations=c["n"]) for c in cen],
                    centre_spread_mm=round(1000 * spread, 1), legs_yaw_deg=ty["per_leg_deg"],
                    legs_spread_deg=round(ty["spread_deg"], 3),
                    plane=None if plane is None else dict(z_mm=round(1000 * plane["z"], 1),
                                                         rms_mm=round(1000 * plane["rms_m"], 2), n=plane["n"],
                                                         places=plane["places"]),
                    from_drawing="z, roll, pitch" if plane is None else "")
    return frame_result("laser", (xy[0], xy[1], z), R, prior, sigma, measured)


def solve_imu(rests: list, legs: list, spin: dict | None, prior: Prior, laser_yaw_turns=None) -> dict:
    """rests: [(acc_mean (3,), heading rad)] at the still stations; legs: [dict(dv (3,), dir rad, speed m/s)];
    spin: dict(t, gyro (N,3), acc (N,3)) through the continuous spins (None: x, y stay the drawing's);
    laser_yaw_turns: [(t_from, t_to, lidar turn rad)] for the gyro's scale."""
    R = prior.R
    for _ in range(3):                                   # the floor term needs the IMU's yaw: iterate
        lv = imu_level([r[0] for r in rests], [r[1] for r in rests], R)
        rot = imu_rotation(lv["up_imu"], [l["dv"] for l in legs], [l["dir"] for l in legs],
                           [l["speed"] for l in legs])
        R = rot["R"]
    measured = dict(rest_rms=round(lv["rest_rms"], 4), floor_slope_deg=[round(math.degrees(v), 3)
                                                                          for v in lv["floor_slope_rad"]],
                    g=round(lv["g"], 4), legs_err_deg=rot["leg_err_deg"], dv_over_speed=rot["dv_over_speed"])
    sigma = dict(yaw_deg=round(rot["yaw_sigma_deg"], 3) if math.isfinite(rot["yaw_sigma_deg"]) else None,
                 tilt_deg=round(math.degrees(lv["rest_rms"] / max(lv["g"], 1e-6)), 3))
    xy = prior.xyz[:2]
    if spin is not None:
        la = imu_lever_arm(spin.get("t_int", spin["t"]), spin["gyro"], spin["acc"], R)
        sigma["xy_mm"] = round(1000 * la["sigma_m"], 2)
        if la["sigma_m"] <= XY_SIGMA_MAX:
            xy = la["xy"]
        else:                                            # too uncertain to beat the drawing (the EKF doesn't use it)
            measured["xy_not_used"] = f"the spins put it at ({1000 * la['xy'][0]:.0f}, {1000 * la['xy'][1]:.0f}) mm +- "                                       f"{1000 * la['sigma_m']:.0f}: the drawing's x, y kept"
        measured.update(lever_rms=round(la["rms"], 4), max_rate=round(la["max_rate"], 2), lever_n=la["n"],
                        bias=[round(v, 4) for v in la["bias"]])
        if laser_yaw_turns:
            ks = [gyro_scale(spin["t"], spin["gyro"], R, 0.0, turn, a, b, spin.get("t_int")) for a, b, turn in laser_yaw_turns]
            ks = [k for k in ks if math.isfinite(k)]
            if ks:
                measured["gyro_scale"] = round(float(np.median(ks)), 5)
    else:
        measured["from_drawing"] = "x, y"
    if "xy_not_used" in measured:
        measured["from_drawing"] = "x, y"
    measured["from_drawing"] = (measured.get("from_drawing", "") + ", z").lstrip(", ")
    return frame_result("imu_link", (xy[0], xy[1], prior.xyz[2]), R, prior, sigma, measured)


# -- a depth camera on base_link (the D435, Dec 2) -------------------------------------------------------------------
# The camera's own frame is realsense's d435_link: x along the view, y left, z up (its optical frame: z forward, x right,
# y down). Its depth comes as an image in the optical frame with the stream's intrinsics; the factory's depth-to-colour
# extrinsic stays the camera's own.

BODY_TO_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])   # columns: optical x, y, z in body
CAM_BAND_M = 0.035            # m: depth points this far either side of the scan plane's height are matched to the scan
CAM_RANGE_M = 2.5             # m: depth past this is too noisy for a mount (a D435 at 424 px: ~1-2% of range)
CAM_FLOOR_RANGE_M = 2.0       # m: floor points used out to here


def depth_points(depth, K, step: int = 2, rmin: float = 0.15, rmax: float = CAM_RANGE_M,
                 scale: float = 0.001) -> np.ndarray:
    """(N, 3) points in the camera's body frame from a depth image (optical frame, `scale` m per unit: the D435's
    16UC1 is mm), every step-th pixel. K: (fx, fy, cx, cy) of the stream."""
    d = np.asarray(depth)[::step, ::step].astype(float) * scale
    fx, fy, cx, cy = (float(k) for k in K)
    v, u = np.mgrid[0:d.shape[0], 0:d.shape[1]]
    ok = (d > rmin) & (d < rmax)
    z = d[ok]
    x = (u[ok] * step - cx) / fx * z
    y = (v[ok] * step - cy) / fy * z
    return np.column_stack([x, y, z]) @ BODY_TO_OPTICAL.T


def floor_plane(pts, R_prior, z_prior: float, gate: float = 0.06, tol: float = 0.008, rmax: float = CAM_FLOOR_RANGE_M,
                iters: int = 200, max_pts: int = 6000, rng=None) -> dict:
    """The floor in one depth view: base_link's up in the camera's frame and the camera's height over the floor. The
    points the prior puts within `gate` of the floor (a prior a few degrees and a couple of cm off still finds it),
    then a RANSAC plane near the prior's up, then least squares on its inliers. R_prior: camera -> base."""
    P = np.asarray(pts, float)
    up0 = np.asarray(R_prior, float)[2]                   # base z in the camera's frame
    hgt = P @ up0 + z_prior
    cand = P[(np.abs(hgt) < gate) & (np.linalg.norm(P, axis=1) < rmax)]
    if len(cand) < 150:
        raise ValueError(f"too little floor in the depth view ({len(cand)} points)")
    rng = rng or np.random.default_rng(0)
    if len(cand) > max_pts:
        cand = cand[rng.choice(len(cand), max_pts, replace=False)]
    best, cmin = None, math.cos(math.radians(15))
    for _ in range(iters):
        s = cand[rng.choice(len(cand), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        L = np.linalg.norm(n)
        if L < 1e-9:
            continue
        n = n / L
        if n @ up0 < 0:
            n = -n
        if n @ up0 < cmin:
            continue
        inl = np.abs(cand @ n - s[0] @ n) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 100:
        raise ValueError("no floor plane near the drawn tilt")
    q = cand[best]
    for _ in range(2):                                    # least squares, then once more on its own inliers
        c = q.mean(axis=0)
        _, _, vt = np.linalg.svd(q - c)
        n = vt[2] if vt[2] @ up0 > 0 else -vt[2]
        d = -float(n @ c)                                 # n.p + d = 0 on the floor: the camera (at 0) is d above it
        res = cand @ n + d
        q = cand[np.abs(res) < tol]
        if len(q) < 100:
            raise ValueError("the floor plane lost its points")
    res = q @ n + d
    return dict(up=n, h=d, rms_m=float(np.sqrt(np.mean(res ** 2))), n=int(len(q)))


def _rot_between(a, b) -> np.ndarray:
    """The smallest rotation taking unit a to unit b."""
    a, b = np.asarray(a, float) / np.linalg.norm(a), np.asarray(b, float) / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def _rotz(a) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def camera_from_walls(views, init=(0.0, 0.0, 0.0), iters: int = 60, max_d: float = 0.3, min_d: float = 0.04) -> Match:
    """One pose (x, y, yaw) shared by every view that puts the camera's levelled points on that view's lidar lines.
    views: [(ref (M, 2) the lidar's still scan on base_link, pts (N, 2) the camera's points round the scan plane's
    height, levelled, in base axes as the drawing turns them)]. Point-to-line, Huber, a shrinking gate (as icp)."""
    models = [normals(r) for r, _ in views]
    x = np.array(init, float)
    gate = max_d

    def terms(x, gate):
        R = rot2(x[2])
        E, J = [], []
        for (ref, pts), (tree, nrm, flat) in zip(views, models):
            p = pts @ R.T + x[:2]
            d, j = tree.query(p)
            ok = (d < gate) & (flat[j] > 0.8)
            if not ok.any():
                continue
            n = nrm[j[ok]]
            E.append(np.einsum("ni,ni->n", p[ok] - ref[j[ok]], n))
            Rp = pts[ok] @ R.T
            J.append(np.column_stack([n[:, 0], n[:, 1], n[:, 0] * -Rp[:, 1] + n[:, 1] * Rp[:, 0]]))
        n_pts = sum(len(v[1]) for v in views)
        if not E:
            return np.zeros(0), np.zeros((0, 3)), 0.0
        E, J = np.concatenate(E), np.vstack(J)
        return E, J, len(E) / max(1, n_pts)

    for _ in range(iters):
        e, J, _ = terms(x, gate)
        if len(e) < 30:
            raise ValueError("the camera's points don't meet the lidar's walls (wrong drawn pose, or no walls in view?)")
        s = max(0.005, 1.4826 * float(np.median(np.abs(e))))
        w = np.minimum(1.0, 1.5 * s / np.maximum(np.abs(e), 1e-9))
        H = J.T @ (J * w[:, None])
        dx = -np.linalg.solve(H + 1e-9 * np.eye(3), J.T @ (w * e))
        x += dx
        x[2] = float(wrap(x[2]))
        gate = max(min_d, min(gate, 4 * s + 0.02, gate * 0.8))
        if np.abs(dx[:2]).max() < 1e-6 and abs(dx[2]) < 1e-7 and gate <= min_d + 1e-9:
            break
    e, J, share = terms(x, min_d)
    rms = float(np.sqrt(np.mean(e ** 2))) if len(e) else float("nan")
    cov = np.full((3, 3), np.nan)
    if len(e) > 10:
        try:
            cov = np.linalg.inv(J.T @ J) * rms ** 2
        except np.linalg.LinAlgError:
            pass
    return Match((float(x[0]), float(x[1]), float(x[2])), rms, float(share), cov)


def solve_camera(views, prior: Prior, scan_z: float, child: str = "d435_link", band: float = CAM_BAND_M,
                 ref_sigma: dict | None = None) -> dict:
    """views: [dict(pts (N, 3) the camera's depth points in its body frame, heading rad (the base's, any zero: the
    floor's slope), scan (M, 2) the lidar's still scan at that moment on base_link (None: the floor only), floor
    (default True; False: walls only, e.g. a view 1 m off the spot where the floor's slope was fitted))]; scan_z:
    the scan plane's height on base_link (the lidar's frame). The camera's height, roll and pitch from the floor; its
    x, y and yaw from its points round scan_z matched to the scans (needs walls or furniture in view at several
    headings). The drawn yaw and x, y stay when no view has walls. ref_sigma: the lidar's own (its solve's sigma:
    xy_mm, yaw_deg): the camera is placed against it, so its errors carry over (the synthetic run: the camera's yaw
    ~0.1 deg off where its own fit says 0.005) and go into the camera's sigma."""
    Rp = prior.R
    floors, heads = [], []
    for v in views:
        if not v.get("floor", True):
            continue
        try:
            floors.append(floor_plane(v["pts"], Rp, prior.xyz[2]))
            heads.append(v["heading"])
        except ValueError:
            continue
    if len(floors) < 4:
        raise ValueError(f"the floor was found in {len(floors)} depth views (4 or more needed)")
    R = Rp
    for _ in range(2):                                    # the floor term needs the camera's yaw: iterate (as the IMU)
        lv = imu_level([f["up"] for f in floors], heads, R)
        R = _rot_between(R @ np.asarray(lv["up_imu"]), [0.0, 0.0, 1.0]) @ R
    up = np.asarray(lv["up_imu"])
    hs = np.array([f["h"] for f in floors])
    h = float(np.median(hs))
    R0 = _rot_between(Rp @ up, [0.0, 0.0, 1.0]) @ Rp     # levelled, the drawing's heading
    measured = dict(floor_views=len(floors), floor_rms_mm=round(1000 * float(np.median([f["rms_m"] for f in floors])), 2),
                    tilt_rms_deg=round(math.degrees(lv["rest_rms"]), 3),
                    floor_slope_deg=[round(math.degrees(s), 3) for s in lv["floor_slope_rad"]],
                    height_spread_mm=round(1000 * float(np.ptp(hs)), 1))
    sigma = dict(z_mm=round(1000 * float(np.std(hs) / math.sqrt(len(hs))), 2),
                 tilt_deg=round(math.degrees(lv["rest_rms"]) / math.sqrt(len(floors)), 3))
    lo, hi = scan_z - band, scan_z + band
    wv = []
    for v in views:
        if v.get("scan") is None or len(v["scan"]) < 20:
            continue
        q = np.asarray(v["pts"], float) @ R0.T
        z = q[:, 2] + h
        m = (z > lo) & (z < hi)
        if m.sum() >= 30:
            wv.append((np.asarray(v["scan"], float), q[m, :2]))
    xy, dyaw = prior.xyz[:2], 0.0
    if len(wv) >= 4:
        init = (prior.xyz[0], prior.xyz[1], 0.0)
        mt = camera_from_walls(wv, init)
        try:                                              # every other view against the rest: how well they agree
            halves = [camera_from_walls(wv[k::2], mt.pose) for k in (0, 1)] if len(wv) >= 8 else []
        except ValueError:
            halves = []
        xy, dyaw = mt.pose[:2], mt.pose[2]
        hd = (np.abs(np.array(halves[0].pose) - np.array(halves[1].pose)) if halves else np.full(3, np.nan))
        f_xy = float(np.sqrt(max(mt.cov[0, 0], mt.cov[1, 1]))) if np.all(np.isfinite(mt.cov)) else float("nan")
        f_yaw = float(np.sqrt(mt.cov[2, 2])) if np.all(np.isfinite(mt.cov)) else float("nan")
        rs = ref_sigma or {}
        s_xy = 1000 * float(np.nanmax([f_xy, float(np.max(hd[:2])) / 2]))
        s_yaw = math.degrees(float(np.nanmax([f_yaw, hd[2] / 2])))
        sigma.update(xy_mm=round(math.hypot(s_xy, rs.get("xy_mm") or 0.0), 2),
                     yaw_deg=round(math.hypot(s_yaw, rs.get("yaw_deg") or 0.0), 3))
        measured.update(wall_views=len(wv), wall_rms_mm=round(1000 * mt.rms, 2), wall_matched=round(mt.inliers, 3),
                        halves_apart_mm=[round(1000 * float(v), 1) for v in hd[:2]],
                        halves_apart_deg=round(math.degrees(float(hd[2])), 3))
    else:
        measured.update(wall_views=len(wv), from_drawing="x, y, yaw")
    R = _rotz(dyaw) @ R0
    return frame_result(child, (xy[0], xy[1], h), R, prior, sigma, measured)
