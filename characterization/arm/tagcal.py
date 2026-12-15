"""The SO-101 <-> D435 calibration on the arm pen (omni_calib item 9, Dec 6): the keyed tag cube (tag_cube/) on the
fixed finger, still arm poses in the D435's raw colour image, then omni_calib.arm_calib on the corners. ROS-free: the
pose plan, detection, the solve and the configs; pen.py's `tagcal` moves the arm and takes the pictures.

    python tagcal.py plan  [--n 90]                           # the poses (deg) against the pen's config, no arm
    python tagcal.py solve ~/omni_data/pen/tagcal_<stamp>     # detect, solve, report; writes the configs on a pass
    python tagcal.py solve <dir> --write                      # write them even on a fail (to look at)

What the solve writes (a pass: rms < 1.5 px, tool_sigma_mm < 1 and the cube three ways agreeing, or --write):
  <dir>/result.json         every number (zeros, links, sag, the camera, the cube, metrics, per-view residuals)
  <dir>/robot_arm_pen_cal.json   the pen's config calibrated (apply_to_config: zeros folded into the chain, the D435's
                            link moved so its colour frame lands where solved, the colour <- depth offset the factory's)
  robot_arm_cal.json (here) the same at the robot's floor height (the pen's drop added back): pen_config.py lowers it
                            onto the measured surface at every arm_pen.cmd start instead of robot_arm_d435.json

Measured angles are /arm/servo's position_raw (the encoders; the live load model carries no zeros or sag).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "ros" / "src" / "omni_calib"))
sys.path.insert(0, str(REPO / "ros" / "src" / "omni_arm"))

from omni_arm.kinematics import ArmConfig, ArmKinematics  # noqa: E402
from omni_calib import arm_calib as ac  # noqa: E402
from omni_calib.geometry import Camera, T, inv  # noqa: E402
from omni_calib.targets import tag_corners  # noqa: E402

PEN_CFG = HERE / "robot_arm_pen.json"
CAL_CFG = HERE / "robot_arm_cal.json"
CUBE = HERE / "tag_cube" / "out" / "tag_cube_geometry.json"
# pan, lift, elbow, wrist flex, roll (deg): pen.PEN_BOX (the stand's clamp behind the arm: pan +-35, lift no further
# back than -45), copied to stay ROS-free, but the lift forward to 80 as the pen's own floor picks go (x 0.30-0.38 m
# needs lift 45-75): the D435 sees only a thin wedge over the floor, and inside PEN_BOX's +35 the cube is in view at
# ~0.03 % of poses (11 of 40 000, Dec 6). The floor and the robot are kept by kin.clear and the cube's own checks.
PEN_BOX = [[-35, 35], [-45, 35], [-70, 85], [-85, 85], [-90, 90]]
TAGCAL_BOX = [[-35, 35], [-45, 80], [-70, 85], [-85, 85], [-90, 90]]
JAW_CLOSE_DEG = -10.0           # the jaw's goal (real deg): past where it meets the cube (~+2 real), so it clamps it
JAW_MODEL_DEG = -5.8            # the drawing's jaw where it meets the cube (tag_cube check.json): for the plan
MIN_RANGE = 0.13                # m: the colour camera to any tag corner (the reach keeps the cube 0.13-0.3 m away)
APPROACH_DEG = 4.0              # every pose is approached from below on every joint (the same side: backlash)
CUBE_KG = 0.040                 # est (white PLA, ~56 cm^3 of part at 15-20 % infill); weigh it: --cube-kg
# the cube's print and seat (est): its place is held by the tip's stop, the last inner flat and 0.15 mm across; its turn
# about that flat less so (the tool point is ~16 mm from the cube's centre: 1 deg is ~0.3 mm there)
KEYED_PRIOR = dict(block_t=0.0005, block_r=math.radians(1.0))
# Dec 8: 1.5 px, was 1.0: no run on this arm went under 1.06 px (its servos' and the lens' floor, the Dec 7 study), so
# a 1 px bar kept every good calibration out. A pass also needs the cube three ways to agree (PASS_AGREE_MM)
PASS_RMS_PX, PASS_TOOL_MM = 1.5, 1.0
PASS_AGREE_MM = (2.0, 4.0)      # the calibrated model against the tags, against the depth: the medians (mm)


# -- the setup ----------------------------------------------------------------------------------------------------------

MEASURED_INTR = Path(__file__).resolve().parent / "d435_colour_intrinsics.json"    # d435_optics.py intrinsics --write


def camera_from_info(info: dict, measured: bool = True) -> Camera:
    """The colour stream's intrinsics as omni_calib's Camera (forward Brown-Conrady): the board-measured ones
    (MEASURED_INTR, d435_optics.py) when they exist for this size, else the factory's. librealsense's
    "inverse_brown_conrady" coefficients undistort; a forward model is fitted to their inverse on a grid."""
    if measured and MEASURED_INTR.exists():
        m = json.loads(MEASURED_INTR.read_text())
        if int(m["w"]) == int(info["w"]) and int(m["h"]) == int(info["h"]):
            return Camera(m["fx"], m["fy"], m["cx"], m["cy"], m["dist"], int(m["w"]), int(m["h"]))
        print(f"  {MEASURED_INTR.name} is for {m['w']} x {m['h']}, the stream is {info['w']} x {info['h']}: "
              f"the factory intrinsics")
    c = list(info["coeffs"])[:5] + [0.0] * max(0, 5 - len(info["coeffs"]))
    model = info.get("model", "")
    w, h = int(info["w"]), int(info["h"])
    cam = Camera(info["fx"], info["fy"], info["cx"], info["cy"], (0, 0, 0, 0, 0), w, h)
    if not any(abs(v) > 1e-9 for v in c):
        return cam
    if "inverse" not in model.lower():
        cam.dist = np.array([c[0], c[1], c[2], c[3], c[4]], float)
        return cam
    # inverse: distorted normalized (xd, yd) -> undistorted (librealsense rs2_deproject_pixel_to_point)
    k1, k2, p1, p2, k3 = c
    u, v = np.meshgrid(np.linspace(0, w, 25), np.linspace(0, h, 19))
    xd, yd = (u.ravel() - cam.cx) / cam.fx, (v.ravel() - cam.cy) / cam.fy
    r2 = xd * xd + yd * yd
    f = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
    xu = xd * f + 2 * p1 * xd * yd + p2 * (r2 + 2 * xd * xd)
    yu = yd * f + 2 * p2 * xd * yd + p1 * (r2 + 2 * yd * yd)
    from scipy.optimize import least_squares

    def res(d):
        cam.dist = d
        return (cam.distort_px(xu, yu) - np.c_[u.ravel(), v.ravel()]).ravel()
    cam.dist = least_squares(res, np.zeros(5)).x
    return cam


def with_factory_colour(raw: dict, info: dict | None) -> dict:
    """A copy of the config whose d435_color_optical_frame (on d435_link) is the factory's depth -> colour extrinsic,
    so the solved colour frame carries the depth frame (what the picks use) along exactly."""
    import copy
    out = copy.deepcopy(raw)
    if not info or "depth_to_color" not in info:
        return out
    R = np.array(info["depth_to_color"]["R"], float).reshape(3, 3)
    t = np.array(info["depth_to_color"]["t"], float)
    T_cd = T(R, t)                                            # colour <- depth
    fr = {f["child"]: f for f in out["frames"]}
    dep, col = fr["d435_depth_optical_frame"], fr["d435_color_optical_frame"]
    if dep["parent"] != "d435_link" or col["parent"] != "d435_link":
        raise ValueError("the D435's optical frames aren't both on d435_link")
    T_ld = T(ac.quat_xyzw(dep["quat"]), dep["xyz"])
    T_lc = T_ld @ inv(T_cd)
    col["xyz"] = [float(v) for v in T_lc[:3, 3]]
    col["quat"] = ac.to_xyzw(T_lc[:3, :3])
    col["note"] = col.get("note", "") + " [the D435's factory depth -> colour extrinsic]"
    return out


def load_cube(path: Path = CUBE):
    g = json.loads(path.read_text())
    block0 = np.array(g["T_gripper_block"], float)
    tags = {int(i): (np.array(t["T_block_tag"], float), float(t["size_m"])) for i, t in g["tags"].items()}
    return block0, tags


def cube_links(kin: ArmKinematics, block0, cube_kg: float) -> list:
    """The arm's links and the cube in the jaw: what gravity pulls on (the sag's torque)."""
    return list(kin.cfg.inertials) + [dict(body="arm_gripper", mass=cube_kg, com=list(block0[:3, 3]))]


def gravity_fn(kin: ArmKinematics, block0, cube_kg: float):
    links = cube_links(kin, block0, cube_kg)
    return lambda q: kin.gravity(np.r_[np.asarray(q, float)[:5], 0.0], links=links)[:5]


# -- the plan -----------------------------------------------------------------------------------------------------------

def cube_corners(block0) -> np.ndarray:
    h = 0.02
    return np.array([[sx * h, sy * h, sz * h, 1.0] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) @ block0.T


def _judge(qd, A_) -> tuple | None:
    """(qd, tags seen, their mean pixel) if the pose qd (deg, 5) passes plan()'s tests, else None."""
    kin, block0, tags, T_bc, T_cb, cam = A_["kin"], A_["block0"], A_["tags"], A_["T_bc"], A_["T_cb"], A_["cam"]
    qd = np.asarray(qd, float)
    if np.any(qd < A_["lo"]) or np.any(qd > A_["hi"]):
        return None
    q6 = np.r_[np.radians(qd), math.radians(JAW_MODEL_DEG)]
    fz = A_.get("floor_z", 0.0)
    if not kin.clear(q6, floor_margin=fz + 0.02)[0]:
        return None
    pre = q6.copy()
    pre[:5] -= math.radians(APPROACH_DEG)
    if not kin.clear(pre, floor_margin=fz + 0.02)[0]:
        return None
    fk = kin.fk(q6)
    Tg = fk["arm_gripper"]
    C = cube_corners(Tg @ block0)[:, :3]
    if C[:, 2].min() < fz + 0.025:
        return None
    if any(np.any(np.all((C > a) & (C < b), axis=1)) for a, b in A_["boxes"]):
        return None
    rho = np.hypot(C[:, 0], C[:, 1])
    if any(np.any((rho < k["r"] + 0.01) & (C[:, 2] < k["z1"] + 0.01) & (C[:, 0] < k.get("x_max", 9))
                  & (C[:, 0] >= k.get("x_min", -9))) for k in A_["cyls"]):
        return None
    caps = A_["caps"]
    A = np.array([fk[body][:3, :3] @ a + fk[body][:3, 3] for body, a, b, r in caps])
    B = np.array([fk[body][:3, :3] @ b + fk[body][:3, 3] for body, a, b, r in caps])
    Rr = np.array([r for _, _, _, r in caps])
    seen, uvs = [], []
    for i, (Tt, s) in tags.items():
        M = T_cb @ Tg @ block0 @ Tt
        P = tag_corners(s) @ M[:3, :3].T + M[:3, 3]
        if P[:, 2].min() < MIN_RANGE:
            continue
        if M[:3, 2] @ (-M[:3, 3] / np.linalg.norm(M[:3, 3])) < math.cos(math.radians(60)):
            continue
        uv = cam.project(P)
        if not np.all(np.isfinite(uv)) or uv[:, 0].min() < 20 or uv[:, 0].max() > cam.width - 20 or                 uv[:, 1].min() < 20 or uv[:, 1].max() > cam.height - 20:
            continue
        if np.linalg.norm(uv[0] - uv[2]) / math.sqrt(2) < 30:
            continue
        Pw = (np.c_[P, np.ones(4)] @ T_bc.T)[:, :3]
        if any(_ray_hits(T_bc[:3, 3], p, A, B, Rr) for p in Pw):
            continue
        seen.append(i)
        uvs.append(uv.mean(0))
    return (qd, seen, np.mean(uvs, 0)) if seen else None


AVOID = HERE / "tagcal_avoid.json"     # poses (deg, 5) where the arm strained on the way in (Dec 7: the stand's clamps?)
AVOID_DEG = 8.0


def avoid_list() -> list:
    return json.loads(AVOID.read_text()) if AVOID.exists() else []


# Dec 8, the low run (pen.py tagcal --low): with the plate gone there is nothing under the reach (the D435 saw no
# surface at x 0.30-0.54 m down to 10-30 cm below the old plate), so the cube goes down to the floor grasps and below.
# The stand is under the base and the camera, which can't see it: behind x 0.30 the old floor stays, as a box.
LOW_FLOOR_Z = -0.06
LOW_STAND_X = 0.30


def low_config(raw: dict) -> dict:
    """A copy of the pen config for the low run: the floor keep-out LOW_FLOOR_Z, the stand's box behind LOW_STAND_X."""
    import copy
    out = copy.deepcopy(raw)
    for k in out["keep_out"]:
        if k["kind"] == "floor":
            k["z"] = LOW_FLOOR_Z
    out["keep_out"].append(dict(kind="box", min=[-1.0, -1.0, -1.0], max=[LOW_STAND_X, 1.0, 0.002],
                                note="the stand: the old floor kept behind the reach (tagcal --low)"))
    out["generated_by"] = ("LOW copy (pen.py tagcal --low: floor %.2f, the stand's box); " % LOW_FLOOR_Z
                           + out.get("generated_by", ""))
    return out


def plan(raw: dict, cam: Camera, n: int = 90, tries: int = 20000, seed: int = 0, ik_tries: int = 0,
         pairs: int | None = None, pair_tries: int = 8000, avoid: list | None = None, floor_z: float = 0.0,
         low_n: int = 0, low_tries: int = 2500):
    """n still poses (deg, 5) inside TAGCAL_BOX: the arm clear of itself, the floor and the robot (kin.clear), the cube 2.5
    cm over the floor and out of every keep-out box, at least one tag whole in the colour image, facing the camera
    within 60 deg, >= 30 px across, MIN_RANGE or more away, and no arm link (but the gripper's own) across its corners'
    rays; then spread by farthest-point over the joints and the tags' place in the image, ordered as a short tour.
    floor_z (Dec 8, the pen with nothing under the reach): the floor the cube and the links keep clear of, instead of
    z 0 (raw's own keep-outs must allow it: pen.py tagcal --low swaps them). low_n: that many of the n poses aimed at
    the floor grasps (fingers 60-100 deg down, the tool at x 0.30-0.42, y +-0.08, from just over floor_z to 5 cm up),
    where a pick is and the cube otherwise never goes."""
    with_tmp = _tmp_cfg(raw)
    kin = ArmKinematics(ArmConfig(with_tmp))
    block0, tags = load_cube()
    T_bc = ac.frame_pose(raw, "d435_color_optical_frame")
    T_cb = inv(T_bc)
    rng = np.random.default_rng(seed)
    rg = np.degrees(kin.cfg.ranges[:5])
    lo = np.maximum([b[0] for b in TAGCAL_BOX], np.array(rg[:, 0]) + APPROACH_DEG + 1)
    hi = np.minimum([b[1] for b in TAGCAL_BOX], np.array(rg[:, 1]) - 1)
    boxes = [(np.array(k["min"]) - 0.015, np.array(k["max"]) + 0.015) for k in kin.cfg.keep_out if k["kind"] == "box"]
    cyls = [k for k in kin.cfg.keep_out if k["kind"] == "cylinder"]
    caps = [c for c in kin._self_caps if c[0] != "arm_gripper"]      # the fixed finger is inside the cube
    A_ = dict(kin=kin, block0=block0, tags=tags, T_bc=T_bc, T_cb=T_cb, boxes=boxes, cyls=cyls, caps=caps, cam=cam,
              lo=lo, hi=hi, floor_z=floor_z)
    low = []
    if low_n:
        for _ in range(low_tries):
            p = np.array([rng.uniform(0.30, 0.42), rng.uniform(-0.08, 0.08), rng.uniform(floor_z + 0.03, 0.05)])
            q = kin.ik_pose(p, math.radians(rng.uniform(60, 100)), math.radians(rng.uniform(-70, 70)),
                            seed=np.r_[np.radians(rng.uniform(lo, hi)), math.radians(JAW_MODEL_DEG)])
            if q is not None:
                g = _judge(np.degrees(q[:5]), A_)
                if g:
                    low.append(g)
    good = []
    # 1) random joints in the box (most land the cube out of the camera's thin wedge over the floor) ...
    lo_f = lo.copy()
    lo_f[1] = max(lo[1], 30.0)
    for k in range(tries):
        g = _judge(rng.uniform(lo_f if k % 2 else lo, hi), A_)
        if g:
            good.append(g)
    # 2) ... and aimed ones: the tool point on a random pixel's ray 0.17-0.33 m out, a random pitch and roll, by IK
    n_ik = 0
    for _ in range(ik_tries):
        u, v = rng.uniform(0.1, 0.9) * cam.width, rng.uniform(0.15, 0.95) * cam.height
        ray = np.array([(u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, 1.0])
        p = (T_bc @ np.r_[ray / np.linalg.norm(ray) * rng.uniform(0.17, 0.33), 1.0])[:3]
        q = kin.ik_pose(p, math.radians(rng.uniform(-100, 20)), math.radians(rng.uniform(-90, 90)),
                        seed=np.r_[np.radians(rng.uniform(lo, hi)), math.radians(JAW_MODEL_DEG)])
        if q is None:
            continue
        n_ik += 1
        g = _judge(np.degrees(q[:5]), A_)
        if g:
            good.append(g)
    av = np.array(avoid_list() if avoid is None else avoid, float).reshape(-1, 5)
    n_av = 0
    if len(av):                  # every joint within AVOID_DEG of a pose that strained: not this place again
        keep = [g for g in good if np.min(np.abs(av - g[0]).max(1)) > AVOID_DEG]
        n_av, good = len(good) - len(keep), keep
    if len(av) and low:
        low = [g for g in low if np.min(np.abs(av - g[0]).max(1)) > AVOID_DEG]
    if not good and not low:
        return [], dict(tried=tries, ik=n_ik, valid=0)
    # 3) views of two tags at once (the cube corner-on) tie the tags to each other: the solver then sees how each was
    # pasted. Random joints rarely land one, so walk out from the ones found and from one-tag poses (6 deg steps).
    pairs = n // 3 if pairs is None else pairs
    if pairs:
        for _ in range(pair_tries):
            twos = [g for g in good if len(g[1]) >= 2]
            src = twos if twos and rng.random() < 0.7 else good
            g0 = src[int(rng.integers(len(src)))]
            g = _judge(g0[0] + rng.normal(0, 6.0, 5), A_)
            if g and len(av) and np.min(np.abs(av - g[0]).max(1)) <= AVOID_DEG:
                continue
            if g and len(g[1]) >= 2:
                good.append(g)
    # the low poses first (farthest-point among them), then the rest of n from all
    low_pick = []
    if low:
        FL = np.array([np.r_[g[0] / 30.0, g[2] / 200.0] for g in low])
        low_pick = [0]
        dl = np.linalg.norm(FL - FL[0], axis=1)
        while len(low_pick) < min(low_n, len(low)):
            k = int(np.argmax(dl))
            low_pick.append(k)
            dl = np.minimum(dl, np.linalg.norm(FL - FL[k], axis=1))
    low_sel = [low[k] for k in low_pick]
    n_low = len(low_sel)
    n = n - n_low
    good = good + low_sel
    # farthest-point: joints / 30 deg and the image place / 200 px; the two-tag views first (up to pairs of them)
    F = np.array([np.r_[g[0] / 30.0, g[2] / 200.0] for g in good])
    two = np.array([len(g[1]) >= 2 for g in good])
    pick = []
    if pairs and two.any():
        idx = np.flatnonzero(two)
        pick = [int(idx[np.argmin(np.abs(F[idx, :5]).sum(1))])]
        d2 = np.where(two, np.linalg.norm(F - F[pick[0]], axis=1), -1.0)
        while len(pick) < min(pairs, int(two.sum())):
            k = int(np.argmax(d2))
            pick.append(k)
            d2 = np.where(two, np.minimum(d2, np.linalg.norm(F - F[k], axis=1)), -1.0)
            d2[pick] = -1.0
    if not pick:
        pick = [int(np.argmin(np.abs(F[:, :5]).sum(1)))]
    pick += [len(good) - n_low + k for k in range(n_low) if len(good) - n_low + k not in pick]   # the low ones
    n += n_low
    d = np.min([np.linalg.norm(F - F[k], axis=1) for k in pick], axis=0)
    while len(pick) < min(n, len(good)):
        k = int(np.argmax(d))
        pick.append(k)
        d = np.minimum(d, np.linalg.norm(F - F[k], axis=1))
    # the tour: nearest neighbour in joints from the high pose
    rest = [good[k] for k in pick]
    cur = np.degrees(np.array(raw["poses"]["high"][:5]))
    tour = []
    while rest:
        k = int(np.argmin([np.abs(g[0] - cur).max() for g in rest]))
        tour.append(rest.pop(k))
        cur = tour[-1][0]
    tags_per = [len(g[1]) for g in tour]
    return [[round(float(v), 2) for v in g[0]] for g in tour], dict(
        tried=tries, ik=n_ik, valid=len(good), avoided=n_av, picked=len(tour), low=n_low,
        low_valid=len(low), tags_per_pose={int(k): int(v) for k, v in zip(*np.unique(tags_per, return_counts=True))})


def _ray_hits(o, p, A, B, R) -> bool:
    """The segment o -> p (stopping 2 cm short of p) passes within R of any capsule A-B."""
    d = p - o
    L = np.linalg.norm(d)
    q = o + d * max(0.0, (L - 0.02) / L)
    from omni_arm.kinematics import seg_dist
    n = len(A)
    return bool(np.any(seg_dist(np.repeat(o[None], n, 0), np.repeat(q[None], n, 0), A, B) < R))


def as_run(raw: dict) -> dict:
    """A session's config as omni_arm ran it: a sag (arm "compliance") in it is stale. Until Dec 8 omni_arm read none,
    and the sag fit installed first that morning left the key behind in the configs after it, unread. Since then
    omni_arm applies it, and tagcal never installs a sag (INSTALL_BASIS instead; apply_to_config drops the key)."""
    raw["arm"].pop("compliance", None)
    return raw


def _tmp_cfg(raw) -> str:
    import tempfile
    f = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
    json.dump(raw, f)
    f.close()
    return f.name


# -- the solve ----------------------------------------------------------------------------------------------------------

def read_png(path: Path) -> np.ndarray:
    import zlib
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    pos, idat = 8, b""
    w = h = 0
    while pos < len(data):
        n = int.from_bytes(data[pos:pos + 4], "big")
        kind = data[pos + 4:pos + 8]
        body = data[pos + 8:pos + 8 + n]
        if kind == b"IHDR":
            w, h = int.from_bytes(body[:4], "big"), int.from_bytes(body[4:8], "big")
            if body[8] != 8 or body[9] != 2:
                raise ValueError("only 8-bit RGB PNGs (pen.py's)")
        elif kind == b"IDAT":
            idat += body
        pos += 12 + n
    raw = zlib.decompress(idat)
    stride = w * 3
    out = np.empty((h, stride), np.uint8)
    prev = np.zeros(stride, np.int32)
    for y in range(h):
        f = raw[y * (stride + 1)]
        line = np.frombuffer(raw, np.uint8, stride, y * (stride + 1) + 1).astype(np.int32)
        if f == 0:
            cur = line
        elif f == 2:
            cur = (line + prev) & 255
        else:                                              # pen.py writes filter 0 only; anything else: slow path
            cur = _unfilter(f, line, prev)
        out[y] = cur
        prev = cur
    return out.reshape(h, w, 3)


def _unfilter(f, line, prev):
    cur = np.zeros_like(line)
    for x in range(len(line)):
        a = cur[x - 3] if x >= 3 else 0
        b = prev[x]
        c = prev[x - 3] if x >= 3 else 0
        if f == 1:
            p = a
        elif f == 3:
            p = (a + b) // 2
        else:
            pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
            p = a if pa <= pb and pa <= pc else (b if pb <= pc else c)
        cur[x] = (line[x] + p) & 255
    return cur


# a tag's corners across a pose's frames: the arm still (moved_deg), the D435's own frame-to-frame corner noise is
# 0.5-1 px peak to peak (Dec 7: a 0.5 px gate dropped 73 of 119 sightings at still poses); this catches a creeping arm
MAX_SPREAD_PX = 1.5


def detect_session(d: Path, ids) -> list:
    """[{"q": (5,) rad, "tags": {id: (4, 2)}, "name"}] from each pose_*.json and its frames (corners averaged over the
    frames in which every tag of that pose was found; a tag whose corners jump > MAX_SPREAD_PX between frames is dropped)."""
    from omni_calib import detect
    obs = []
    for js in sorted(d.glob("pose_*.json")):
        rec = json.loads(js.read_text())
        found: dict = {}
        if rec.get("tags") is not None:                    # pen.py found them at capture, on every frame
            n_frames = int(rec.get("n_frames", 1))
            for i, hits in rec["tags"].items():
                for h in hits:
                    if int(i) in ids and (h.get("margin") is None or h["margin"] > 30):
                        found.setdefault(int(i), []).append(np.array(h["corners"], float))
        else:
            n_frames = len(rec.get("frames", []))
            for fp in rec.get("frames", []):
                rgb = read_png(d / fp)
                gray = (0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2]).astype(np.uint8)
                for i, c, m in detect.apriltags(gray, "tag36h11"):
                    if i in ids and (m is None or m > 30):
                        found.setdefault(i, []).append(c)
        if rec.get("moved_deg", 0.0) > 0.1:                # the arm crept while the frames were taken
            continue
        tags = {}
        for i, cs in found.items():
            cs = np.array(cs)
            if len(cs) >= max(1, n_frames - 1) and np.ptp(cs, axis=0).max() <= MAX_SPREAD_PX:
                tags[i] = cs.mean(0)
        if tags:
            obs.append(dict(q=np.array(rec["q_raw"], float)[:5], tags=tags, name=js.stem))
    return obs


FIT = ("zero", "link", "sag", "cam", "block", "tag")
INSTALL_BASIS = ac.harmonics(1)    # each joint's error as sin q, cos q: installed (Dec 8, joint_error_study.py)          # "tag": each tag as pasted (Dec 7 robustness study)


def solve(d: Path, write: bool = False, cube_kg: float | None = None, fit_intr: bool = False) -> dict:
    sess = json.loads((d / "session.json").read_text())
    raw0 = as_run(json.loads((d / "config.json").read_text()))         # the pen config the poses were run on
    raw = with_factory_colour(raw0, sess.get("colour"))
    cam = camera_from_info(sess["colour"])
    block0, tags = load_cube(d / "tag_cube_geometry.json" if (d / "tag_cube_geometry.json").exists() else CUBE)
    kin = ArmKinematics(ArmConfig(_tmp_cfg(raw)))
    ckg = cube_kg if cube_kg is not None else float(sess.get("cube_kg", CUBE_KG))
    grav = gravity_fn(kin, block0, ckg)
    obs = detect_session(d, set(tags))
    print(f"  {len(obs)} poses with tags ({sum(len(o['tags']) for o in obs)} tags) of "
          f"{len(list(d.glob('pose_*.json')))}")
    if len(obs) < 15:
        raise SystemExit("  too few views to solve")
    chain = raw["arm"]["chain"]
    T0 = ac.frame_pose(raw, "d435_color_optical_frame")
    common = dict(sigma_px=0.5, prior=KEYED_PRIOR, zero_joints=(1, 2, 3, 4), fit=FIT + (("intr",) if fit_intr else ()))
    res = ac.calibrate_arm(obs, chain, cam, T0, block0, tags, gravity=grav, **common)
    # drop gross outliers (a misdetection, a pose that hadn't settled) and solve again
    TAGS_CACHE.update(tags)
    per = view_residuals(res, obs, cam, grav)
    dropped = []
    bad = [k for k, r in enumerate(per) if r > max(3.0, 4 * np.median(per))]
    if bad:
        print(f"  dropping {len(bad)} views over {max(3.0, 4 * np.median(per)):.1f} px: "
              f"{[obs[k]['name'] for k in bad]}")
        dropped = [obs[k]["name"] for k in bad]
        obs = [o for k, o in enumerate(obs) if k not in bad]
        res = ac.calibrate_arm(obs, chain, cam, T0, block0, tags, gravity=grav, **common)
        per = view_residuals(res, obs, cam, grav)
    # Dec 8: what gets installed is the fit with each joint's own 1x harmonic (INSTALL_BASIS) and no sag term: on
    # poses it never saw (joint_error_study.py: 5-fold, the live checks, one session's fit on the other's poses) it put
    # the cube 0.3-0.5 mm nearer its tags than the plain fit, steadily; the sag added nothing over it (a 1x term takes
    # up the sag's shape) and the 2x terms fitted noise. omni_arm applies it (arm joint_correction: to_true / to_servo)
    plain = ac.calibrate_arm(obs, chain, cam, T0, block0, tags, gravity=None, **common)
    inst = ac.calibrate_arm(obs, chain, cam, T0, block0, tags, gravity=None, joint_basis=INSTALL_BASIS, **common)
    targets = floor_grasps(kin)
    sig = ac.tool_sigma_mm(inst, targets, kin._tool, None)        # the installed fit's
    # the cube three ways (Dec 8): the arm model (the installed config and the calibrated one), the tags, the depth
    import tagcal_depth
    new_cfg = with_factory_colour(ac.apply_to_config(raw, inst), sess.get("colour"))
    kin_new = ArmKinematics(ArmConfig(_tmp_cfg(new_cfg)))
    T_bd_new = ac.frame_pose(new_cfg, "d435_depth_optical_frame")
    T_bd_old = ac.frame_pose(raw, "d435_depth_optical_frame")
    cl = cube_links(kin, block0, ckg)
    agree = tagcal_depth.three_ways(d, obs, raw, cam, res.get("tags_eff") or tags, {
        # measured joints, so each config's sag (if it has one) first: omni_arm's to_true, as arm_brain does
        "installed": lambda q: inv(T_bd_old) @ kin.fk(kin.to_true(np.r_[q[:5], 0.0], cl))["arm_gripper"] @ block0,
        "calibrated": lambda q: inv(T_bd_new) @ kin_new.fk(kin_new.to_true(np.r_[q[:5], 0.0], cl))["arm_gripper"]
        @ inst["T_gripper_block"]})
    ok_agree = (agree.get("calibrated_vs_tags", {}).get("median_mm", 99) < PASS_AGREE_MM[0]
                and agree.get("calibrated_vs_depth", {}).get("median_mm", 0) < PASS_AGREE_MM[1])
    passed = inst["rms_px"] < PASS_RMS_PX and sig < PASS_TOOL_MM and ok_agree
    # what the calibration changes at the floor: the tool (fingertip) where the old and the new models put it, for
    # the same commanded joints, in the camera's frame (what a pick uses), at the floor grasps
    shift = tool_shift_at(raw, inst, kin, targets, lambda q: None)
    out = dict(
        passed=bool(passed), rms_px=inst["rms_px"], tool_sigma_mm=sig, n_views=len(obs),
        n_corners=res["n_corners"], dropped=dropped,
        zeros_deg=inst["zeros_deg"], links=inst["links"], sigma=inst["sigma"],     # the installed fit (above)
        joint_correction_deg=inst["joint_basis_deg"], plain=dict(rms_px=plain["rms_px"], zeros_deg=plain["zeros_deg"]),
        cam_moved_mm=inst["cam_moved_mm"], cam_turned_deg=inst["cam_turned_deg"],
        T_base_cam=inst["T_base_cam"].tolist(), T_base_cam0=T0.tolist(),
        block_moved=list(ac.pose_error_mm_deg(inst["T_gripper_block"], block0)),
        sag_deg_per_nm=res["sag_deg_per_nm"],                          # the sag fit's: not installed (above)
        with_sag=dict(rms_px=res["rms_px"], zeros_deg=res["zeros_deg"], sag_deg_per_nm=res["sag_deg_per_nm"]),
        floor_tool_shift_mm=shift, three_ways=agree, cube_kg=ckg, tags_pasted=res["tags_pasted"],
        intrinsics_fitted=res["cam_fitted"], intr_pct=res["intr_pct"],
        per_view_rms_px={o["name"]: round(float(r), 3) for o, r in zip(obs, per)},
        intrinsics=dict(fx=cam.fx, fy=cam.fy, cx=cam.cx, cy=cam.cy, dist=cam.dist.tolist(), w=cam.width, h=cam.height),
    )
    (d / "result.json").write_text(json.dumps(out, indent=1, default=float))
    print(report(out))
    print(tagcal_depth.three_ways_report(agree))
    if any(d.glob("pose_*_depth.npz")):                # Dec 8: the depth against the colour on the same cube
        dc = tagcal_depth.analyse(d)
        (d / "depth_check.json").write_text(json.dumps(dc, indent=1, default=float))
        print(tagcal_depth.report(dc))
    if passed or write:
        cal = ac.apply_to_config(raw, inst)                          # what the picks use (above)
        cal["calibration"] = dict(source=f"characterization/arm/tagcal.py {d.name}", passed=bool(passed),
                                  rms_px=inst["rms_px"], tool_sigma_mm=sig, pen_drop_m=pen_drop(raw0),
                                  T_gripper_block=np.asarray(inst["T_gripper_block"]).tolist())   # the cube's seat
        (d / "robot_arm_pen_cal.json").write_text(json.dumps(cal, indent=2) + "\n")
        import pen_config
        up = pen_config.lowered(cal, -pen_drop(raw0))                       # back to the robot's floor height
        up["generated_by"] = f"characterization/arm/tagcal.py {d.name}: the pen's calibration at the robot's floor"
        CAL_CFG.write_text(json.dumps(up, indent=2) + "\n")
        print(f"  wrote {d / 'robot_arm_pen_cal.json'} and {CAL_CFG} ({'passed' if passed else 'NOT passed'})")
    return out


def check(d: Path) -> dict:
    """A cubecheck session (pen.py cubecheck: fresh poses, nothing fitted): the cube where the installed config puts it
    (omni_arm's kinematics, what a pick uses) at the commanded joints and at the measured ones, against where the tags
    and the depth find it. Fernando (Dec 8): command the cube somewhere, then confirm the tags and the depth agree it's
    there. Passes when the measured model is within PASS_AGREE_MM of both (medians)."""
    import tagcal_depth
    sess = json.loads((d / "session.json").read_text())
    raw = with_factory_colour(as_run(json.loads((d / "config.json").read_text())), sess.get("colour"))
    cam = camera_from_info(sess["colour"])
    block0, tags = load_cube(d / "tag_cube_geometry.json")
    kin = ArmKinematics(ArmConfig(_tmp_cfg(raw)))
    T_bd = ac.frame_pose(raw, "d435_depth_optical_frame")
    blk = np.array((raw.get("calibration") or {}).get("T_gripper_block", block0), float)   # the cube as last fitted
    cl = cube_links(kin, blk, float(sess.get("cube_kg") or CUBE_KG))

    def at(q):                                       # true angles (what the brain commands)
        return inv(T_bd) @ kin.fk(np.r_[np.asarray(q, float)[:5], 0.0])["arm_gripper"] @ blk

    def at_measured(q):                              # what the servos read: the config's sag first, as arm_brain does
        return at(kin.to_true(np.r_[np.asarray(q, float)[:5], 0.0], cl))
    obs = detect_session(d, set(tags))
    cmd = {js.stem: np.radians(json.loads(js.read_text())["q_cmd_deg"][:5]) for js in d.glob("pose_*.json")}
    r = tagcal_depth.three_ways(d, obs, raw, cam, tags, {"measured": at_measured})
    rc = tagcal_depth.three_ways(d, [dict(o, q=cmd[o["name"]]) for o in obs], raw, cam, tags, {"commanded": at})
    r.update({k: v for k, v in rc.items() if k.startswith("commanded")})
    r["passed"] = bool(r.get("measured_vs_tags", {}).get("median_mm", 99) < PASS_AGREE_MM[0]
                       and r.get("measured_vs_depth", {}).get("median_mm", 0) < PASS_AGREE_MM[1])
    print(f"  {len(obs)} fresh poses with tags; the installed config ({d / 'config.json'}):")
    print(tagcal_depth.three_ways_report({k: v for k, v in r.items() if k != "passed"}))
    print(f"  {'PASS' if r['passed'] else 'FAIL'}: the model where the tags and the depth see the cube")
    (d / "check.json").write_text(json.dumps(r, indent=1))
    return r


def pen_drop(raw) -> float:
    """How far the pen config was lowered from the robot's (m), from its arm mount against robot_arm_d435.json's."""
    src = json.loads((REPO / "ros" / "src" / "omni_arm" / "omni_arm" / "config" / "robot_arm_d435.json").read_text())
    return float(src["arm"]["chain"][0]["pos"][2] - raw["arm"]["chain"][0]["pos"][2])


def view_residuals(res, obs, cam, grav) -> list:
    m = ac.model(res)
    Tc_inv = inv(res["T_base_cam"])
    out = []
    tags_ = res.get("tags_eff") or TAGS_CACHE
    cam = res.get("cam_eff") or cam
    for o in obs:
        M = Tc_inv @ m(o["q"], grav(o["q"]) if res["sag_on"] else None) @ res["T_gripper_block"]
        e = []
        for i, uv in o["tags"].items():
            Tt, s = tags_[i]
            P = np.c_[tag_corners(s), np.ones(4)] @ (M @ Tt).T
            e.append(cam.project(P[:, :3]) - uv)
        out.append(float(np.sqrt(np.mean(np.concatenate(e) ** 2))))
    return out


TAGS_CACHE: dict = {}


def floor_grasps(kin, n: int = 12) -> list:
    """Fingers-down grasps in the pen's strip (x 0.26-0.40, y +-0.1, the tool 1 cm up): the poses tool_sigma is
    judged at (the camera never sees the cube there)."""
    rng = np.random.default_rng(7)
    out = []
    for _ in range(4000):
        p = np.array([rng.uniform(0.26, 0.40), rng.uniform(-0.1, 0.1), 0.01])
        q = kin.ik(p, yaw=rng.uniform(-1.0, 1.0))
        if q is not None:
            out.append(np.asarray(q[:5], float))
        if len(out) >= n:
            break
    return out


def tool_shift_at(raw, res, kin, qs, grav) -> dict:
    """Where the calibrated model puts the tool against the drawing's, for the same measured joints, at the floor
    grasps: in base_link through the solved camera (what changes for a pick the camera located), mm."""
    m = ac.model(res)
    Tc_new, Tc_old = res["T_base_cam"], ac.frame_pose(raw, "d435_color_optical_frame")
    arm = ac.ArmChain(raw["arm"]["chain"])
    rows = []
    for q in qs:
        new_cam = (inv(Tc_new) @ m(q, grav(q)) @ kin._tool)[:3, 3]
        old_cam = (inv(Tc_old) @ arm.fk(q) @ kin._tool)[:3, 3]
        d_base = Tc_old[:3, :3] @ (new_cam - old_cam)                  # the camera-frame difference, base_link axes
        rows.append(1000 * d_base)
    a = np.array(rows)
    return dict(mean_xyz=a.mean(0).round(2).tolist(), max_abs_xyz=np.abs(a).max(0).round(2).tolist())


def report(r: dict) -> str:
    z = ", ".join(f"{k.replace('arm_', '')} {v:+.2f}" for k, v in r["zeros_deg"].items())
    s = ", ".join(f"{k.replace('arm_', '')} {v:.2f}" for k, v in r["sag_deg_per_nm"].items())
    return (f"  {'PASS' if r['passed'] else 'FAIL'}: rms {r['rms_px']:.3f} px (< {PASS_RMS_PX}), tool sigma "
            f"{r['tool_sigma_mm']:.2f} mm (< {PASS_TOOL_MM}) over {r['n_views']} views / {r['n_corners']} corners\n"
            f"  installed: each joint's 1x correction, no sag (plain fit: rms "
            f"{(r.get('plain') or {}).get('rms_px', float('nan')):.3f} px). Zeros (deg, effective): {z}\n"
            f"  camera moved {r['cam_moved_mm']:.1f} mm, turned {r['cam_turned_deg']:.2f} deg; cube moved "
            f"{r['block_moved'][0]:.2f} mm, {r['block_moved'][1]:.2f} deg\n"
            f"  the fit with sag (not installed): rms {r['with_sag']['rms_px']:.3f} px, sag (deg per N m) {s}\n"
            f"  the tool at the floor grasps, calibrated minus drawing (base_link, mm): mean "
            f"{r['floor_tool_shift_mm']['mean_xyz']}, max |.| {r['floor_tool_shift_mm']['max_abs_xyz']}")


def selftest(seed: int = 1, n: int = 90, noise_px: float = 0.3, paste_mm: float = 0.0, paste_deg: float = 0.0,
             tilt_deg: float = 0.0, intr_pct: float = 0.0, quant: bool = False, play_deg: float = 0.0,
             fit_tags: bool = True, fit_intr: bool = False, pairs: int | None = None) -> dict:
    """The plan's poses on a made-up arm (the sim study's errors: zeros 3 deg, links 1 mm / 0.5 deg, the camera 5 mm /
    1.5 deg, the cube 0.3 mm / 0.5 deg, sag 0.4-0.6 deg per N m), corners with noise, then solve(): does it find the
    tool at the floor grasps? No arm, no camera.
    Errors the solver doesn't model (0 = off): each tag pasted off by paste_mm / paste_deg in its plane (1 sigma) and
    tilted tilt_deg (a bubble); the true intrinsics intr_pct % off the ones the solver gets (fx, fy, cx, cy); the
    encoders read in ST3215 steps (4096 a turn); play_deg random per pose and joint (deadband / backlash left after the
    one-sided approach)."""
    raw = with_factory_colour(json.loads(PEN_CFG.read_text()), None)
    info = dict(w=1280, h=720, fx=910.0, fy=910.0, cx=640.0, cy=360.0, coeffs=[0] * 5, model="none")
    cam = camera_from_info(info, measured=False)
    rng_u = np.random.default_rng(seed + 1000)
    e = 1 + rng_u.normal(0, intr_pct / 100, 4)
    cam_true = camera_from_info(dict(info, fx=910.0 * e[0], fy=910.0 * e[1], cx=640.0 * e[2], cy=360.0 * e[3]), measured=False)
    poses, st = plan(raw, cam, n, pairs=pairs)
    kin = ArmKinematics(ArmConfig(_tmp_cfg(raw)))
    block0, tags = load_cube()
    TAGS_CACHE.update(tags)
    grav = gravity_fn(kin, block0, CUBE_KG)
    rng = np.random.default_rng(seed)
    lay = ac.Layout(sag=True)
    x = np.zeros(lay.n)
    x[lay.zero] = rng.normal(0, math.radians(3.0), ac.N_J)
    x[lay.zero.start] = 0.0                                   # pan's zero: the camera's yaw takes it (unseen)
    L = np.zeros((ac.N_J, 5))
    L[:, :2] = rng.normal(0, math.radians(0.5), (ac.N_J, 2))
    L[:, 2:] = rng.normal(0, 0.001, (ac.N_J, 3))
    x[lay.link] = L.ravel()
    x[lay.sag] = np.radians([0.4, 0.4, 0.6])
    x[lay.cam] = np.r_[rng.normal(0, math.radians(1.5), 3), rng.normal(0, 0.005, 3)]
    x[lay.block] = np.r_[rng.normal(0, math.radians(0.5), 3), rng.normal(0, 0.0003, 3)]
    chain = raw["arm"]["chain"]
    arm = ac.ArmChain(chain)
    T0 = ac.frame_pose(raw, "d435_color_optical_frame")
    Tc_inv, Tb, corr = inv(ac._pose(x[lay.cam], T0)), ac._pose(x[lay.block], block0), lay.link_corr(x)
    tags_true = {}
    for i, (Tt, s) in tags.items():                            # as pasted: in-plane shift and turn, a small tilt
        a = rng_u.normal(0, 1, 5) * [paste_mm / 1000, paste_mm / 1000, math.radians(paste_deg),
                                     math.radians(tilt_deg), math.radians(tilt_deg)]
        D = np.eye(4)
        D[:3, :3] = Rotation.from_rotvec([a[3], a[4], a[2]]).as_matrix()
        D[:2, 3] = a[:2]
        tags_true[i] = (Tt @ D, s)
    step = 2 * math.pi / 4096
    obs = []
    for k, qd in enumerate(poses):
        q_true_enc = np.radians(qd) + rng_u.normal(0, math.radians(play_deg), len(qd)) * (np.arange(len(qd)) < 5)
        q = np.round(q_true_enc / step) * step if quant else q_true_enc     # what the encoders report
        M = Tc_inv @ arm.fk(lay.true_q(x, q_true_enc, grav(q_true_enc)), corr) @ Tb
        t = {}
        for i, (Tt, s) in tags_true.items():
            Mt = M @ Tt
            P = tag_corners(s) @ Mt[:3, :3].T + Mt[:3, 3]
            if P[:, 2].min() < 0.1 or Mt[:3, 2] @ (-Mt[:3, 3] / np.linalg.norm(Mt[:3, 3])) < 0.5:
                continue
            uv = cam_true.project(P)
            if np.all(np.isfinite(uv)) and uv.min() > 0 and uv[:, 0].max() < cam.width and uv[:, 1].max() < cam.height:
                t[i] = uv + rng.normal(0, noise_px, uv.shape) + rng.normal(0, 0.6 * noise_px, 2)
        if t:
            obs.append(dict(q=q, tags=t, name=f"pose_{k:03d}"))
    fit = ("zero", "link", "sag", "cam", "block") + (("tag",) if fit_tags else ()) + (("intr",) if fit_intr else ())
    res = ac.calibrate_arm(obs, chain, cam, T0, block0, tags, gravity=grav, sigma_px=0.5, prior=KEYED_PRIOR,
                           zero_joints=(1, 2, 3, 4), fit=fit)
    targets = floor_grasps(kin)
    sig = ac.tool_sigma_mm(res, targets, kin._tool, grav)
    m = ac.model(res)
    err, err0 = [], []
    for q in targets:                                          # the tool in the camera's frame: true vs model
        true_c = (Tc_inv @ arm.fk(lay.true_q(x, q, grav(q)), corr) @ kin._tool)[:3, 3]
        est_c = (inv(res["T_base_cam"]) @ m(q, grav(q)) @ kin._tool)[:3, 3]
        nom_c = (inv(T0) @ arm.fk(q) @ kin._tool)[:3, 3]
        err.append(1000 * np.linalg.norm(est_c - true_c))
        err0.append(1000 * np.linalg.norm(nom_c - true_c))
    out = dict(plan=st, views=len(obs), rms_px=res["rms_px"], tool_sigma_mm=sig,
               tool_err_mm=dict(max=float(np.max(err)), median=float(np.median(err))),
               drawing_err_mm=dict(max=float(np.max(err0)), median=float(np.median(err0))),
               zero_err_deg=[float(v) for v in np.degrees(res["x"][lay.zero] - x[lay.zero])],
               intr_true_pct=[100 * float(v - 1) for v in e], intr_fit_pct=res["intr_pct"],
               tags_pasted=res["tags_pasted"])
    print(json.dumps(out, indent=1, default=float))
    return out


def coarse(files: list, out_path: Path, base_cfg: Path = PEN_CFG) -> dict:
    """The coarse first stage (Dec 7): when the drawing is far off (the bench arm's wrist roll read ~90 deg from the
    model's zero, the camera ~15 deg from the config), calibrate_arm's priors and the planner (both centred on the
    config) can't start from it. From a few `arm-pen tagcheck` views (the roll turned through its range): the roll's
    zero and the camera's pose (7 numbers, multi-start over the roll), folded into a copy of the config
    (apply_to_config) to plan and solve from (`arm-pen tagcal --config`)."""
    from scipy.optimize import least_squares
    recs = [json.loads(Path(f).read_text()) for f in files]
    info = recs[0]["colour"]
    raw = with_factory_colour(json.loads(Path(base_cfg).read_text()), info)
    cam = camera_from_info(info)
    block0, tags = load_cube()
    T0 = ac.frame_pose(raw, "d435_color_optical_frame")
    arm = ac.ArmChain(raw["arm"]["chain"])
    obs = [(np.array(r["q_rad"])[:5], {int(k): np.array(v) for k, v in r["corners"].items()}) for r in recs]
    obs = [o for o in obs if o[1]]
    n_tags = sum(len(t) for _, t in obs)
    print(f"  {len(obs)} views, {n_tags} tags: " + ", ".join(f"roll {math.degrees(q[4]):+.0f} {sorted(t)}" for q, t in obs))

    def resid(x):
        Tc_inv = inv(ac._pose(x[:6], T0))
        out = []
        for q, seen in obs:
            M = Tc_inv @ arm.fk(q + np.r_[0, 0, 0, 0, x[6]]) @ block0
            for i, c in seen.items():
                Tt, s = tags[i]
                Mt = M @ Tt
                P = tag_corners(s) @ Mt[:3, :3].T + Mt[:3, 3]
                out.append((cam.project(P) - c).ravel())
        return np.concatenate(out)
    best = None
    for d0 in np.radians(np.arange(-180, 180, 30)):
        s = least_squares(resid, np.r_[np.zeros(6), d0], loss="soft_l1", f_scale=5.0)
        if best is None or s.cost < best.cost:
            best = s
    x = best.x
    x[6] = (x[6] + math.pi) % (2 * math.pi) - math.pi
    rms = float(np.sqrt(np.mean(np.sum(best.fun.reshape(-1, 2) ** 2, 1))))
    lay = ac.Layout(sag=False)
    xx = np.zeros(lay.n)
    xx[lay.zero.start + 4] = x[6]
    res = dict(layout=lay, x=xx, sag_on=False, T_base_cam=ac._pose(x[:6], T0))
    cfg = ac.apply_to_config(raw, res)
    cfg["generated_by"] = (f"characterization/arm/tagcal.py coarse ({len(obs)} tagcheck views): roll zero "
                           f"{math.degrees(x[6]):+.1f} deg, camera moved {1000 * np.linalg.norm(x[3:6]):.0f} mm / "
                           f"turned {math.degrees(np.linalg.norm(x[:3])):.1f} deg, on " + str(raw.get("generated_by", "")))
    out_path.write_text(json.dumps(cfg, indent=2) + "\n")
    r = dict(rms_px=rms, roll_zero_deg=math.degrees(x[6]), cam_moved_mm=1000 * float(np.linalg.norm(x[3:6])),
             cam_turned_deg=math.degrees(float(np.linalg.norm(x[:3]))), views=len(obs), tags=n_tags, config=str(out_path))
    print(json.dumps(r, indent=1))
    return r


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("cmd", choices=["plan", "solve", "selftest", "coarse"])
    ap.add_argument("files", nargs="*", help="coarse: tagcheck JSONs")
    ap.add_argument("--out", default="", help="coarse: the config to write")
    ap.add_argument("dir", nargs="?")
    ap.add_argument("--n", type=int, default=90)
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--cube-kg", type=float, default=None)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--paste-mm", type=float, default=0.0, help="selftest: tags pasted off in their plane, 1 sigma")
    ap.add_argument("--paste-deg", type=float, default=0.0, help="selftest: tags turned in their plane, 1 sigma")
    ap.add_argument("--tilt-deg", type=float, default=0.0, help="selftest: tags tilted (a bubble), 1 sigma")
    ap.add_argument("--intr-pct", type=float, default=0.0, help="selftest: the true intrinsics off by this %%")
    ap.add_argument("--quant", action="store_true", help="selftest: encoders in ST3215 steps")
    ap.add_argument("--play-deg", type=float, default=0.0, help="selftest: random play per pose and joint")
    ap.add_argument("--no-fit-tags", action="store_true", help="selftest: the tags as drawn (the Dec 6 solver)")
    ap.add_argument("--fit-intr", action="store_true", help="selftest / solve: fit fx, fy, cx, cy too")
    ap.add_argument("--pairs", type=int, default=None, help="plan: poses seeing two tags (default n // 3; 0 = off)")
    ap.add_argument("--info", default="", help="plan: a colour info JSON (session.json's) for the intrinsics")
    a = ap.parse_args()
    if a.cmd == "selftest":
        r = selftest(n=a.n, seed=a.seed, paste_mm=a.paste_mm, paste_deg=a.paste_deg, tilt_deg=a.tilt_deg,
                     intr_pct=a.intr_pct, quant=a.quant, play_deg=a.play_deg, fit_tags=not a.no_fit_tags,
                     fit_intr=a.fit_intr, pairs=a.pairs)
        return 0 if r["tool_err_mm"]["max"] < 1.0 else 1
    if a.cmd == "coarse":
        r = coarse(([a.dir] if a.dir else []) + a.files, Path(a.out or HERE / "robot_arm_pen_coarse.json"))
        return 0 if r["rms_px"] < 10 else 1
    if a.cmd == "plan":
        raw = json.loads(PEN_CFG.read_text())
        info = json.loads(Path(a.info).read_text())["colour"] if a.info else dict(
            w=1280, h=720, fx=910.0, fy=910.0, cx=640.0, cy=360.0, coeffs=[0] * 5, model="none")
        raw = with_factory_colour(raw, info)
        poses, st = plan(raw, camera_from_info(info), a.n)
        print(json.dumps(st, default=int))
        print(json.dumps(poses))
        return 0
    d = a.dir or (a.files[0] if a.files else None)
    if d is None:
        print("solve <session dir>")
        return 2
    r = solve(Path(d).expanduser(), a.write, a.cube_kg, fit_intr=a.fit_intr)
    return 0 if r["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
