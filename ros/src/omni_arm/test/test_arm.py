"""omni_arm's cores without the sim or ROS (design.md 11): kinematics, the STS3215 protocol, motions, the floor and
wrist vision on synthetic images, the tidy task's poses and grasps. The sim's own checks (the kinematics against
MuJoCo, the servo bus, a whole pick) are in simulation/v11 sil/test_v11.py.

    python -m pytest -q ros/src/omni_arm/test
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_arm import floor_vision as fv  # noqa: E402
from omni_arm import motion as mo  # noqa: E402
from omni_arm.kinematics import DOWN, ArmConfig, ArmKinematics, config_path, gap_at, q_for_gap  # noqa: E402
from omni_arm.pick import MJ_TO_OPTICAL, PickParams, TidyTask  # noqa: E402
from omni_arm.wrist_vision import WristFrame, box_corners, held, refine, self_mask  # noqa: E402


@pytest.fixture(scope="module")
def kin():
    return ArmKinematics()


# -- kinematics ------------------------------------------------------------------------------------------------------
def test_ik_puts_the_tool_on_the_floor_ahead_fingers_down_turned_to_the_yaw(kin):
    """Every heading of the opening, one way round or the other (the wrist rolls 320 deg, not 360: the grasp tries
    both, as the fingers close the same way across an object either way). Out to 0.36 m: the arm kit's reach with
    the fingers straight down (design.md 12.3; 0.42 m with them 15 deg off)."""
    n = 0
    for x in (0.27, 0.33, 0.36):
        for y in (-0.08, 0.0, 0.08):
            for yaw in (0.0, 1.0, 2.5):
                sols = [(w, kin.ik([x, y, 0.02], DOWN, yaw=w, flip_ok=False)) for w in (yaw, yaw + math.pi)]
                sols = [(w, q) for w, q in sols if q is not None]
                assert sols, (x, y, yaw)
                for w, q in sols:
                    T = kin.tool(q)
                    assert np.linalg.norm(T[:3, 3] - [x, y, 0.02]) < 0.002
                    assert T[:3, 0] @ DOWN > math.cos(math.radians(2))
                    o = T[:3, 2]
                    assert abs(math.remainder(math.atan2(o[1], o[0]) - w, 2 * math.pi)) < 0.01
                    assert np.all(q >= kin.lo - 1e-9) and np.all(q <= kin.hi + 1e-9)
                n += 1
    assert n == 27


def test_ik_says_none_out_of_reach(kin):
    assert kin.ik([0.9, 0.0, 0.02], DOWN) is None                  # 0.78 m from the mount
    assert kin.ik([0.30, 0.0, 0.40], DOWN) is None                 # fingers down that high: no


def test_clear_sees_the_floor_and_the_robot(kin):
    q = kin.ik([0.33, 0.0, 0.02], DOWN, yaw=math.pi / 2)
    assert kin.clear(q)[0]
    low = kin.ik([0.33, 0.0, 0.002], DOWN, yaw=math.pi / 2)        # fingertips through the floor
    assert low is None or not kin.clear(low)[0]
    near = kin.ik([0.21, 0.0, 0.05], DOWN, yaw=math.pi / 2)         # down onto the bumper
    assert near is None or kin.clear(near)[1] in ("bumper", "robot", "floor", "the left camera pod",
                                                    "the right camera pod")


def test_gap_and_its_inverse():
    c = ArmConfig()
    assert gap_at(c, c.pads["gripper_closed"]) < 0.005               # closed on nothing: ~3 mm
    assert 0.08 < gap_at(c, 1.0) < 0.09
    for g in (0.01, 0.03, 0.06):
        assert abs(gap_at(c, q_for_gap(c, g)) - g) < 1e-5


def test_arm_out(kin):
    t = TidyTask(kin)
    assert not kin.tool_out(t.poses["stow"])                         # folded: inside the bumper
    assert kin.tool_out(kin.ik([0.33, 0.0, 0.05], DOWN))            # reaching for the floor


# -- the bus ---------------------------------------------------------------------------------------------------------
# The STS3215 bus and the driver are omni_cpp's (C++, since Nov 7): ros/src/omni_cpp/test (test_arm_driver.py,
# the recorded-packet checks in test_cores.py).


# -- motions ---------------------------------------------------------------------------------------------------------
def test_motions_are_timed_by_the_slowest_joint(kin):
    sp = mo.speeds(kin)
    q0, q1 = np.zeros(6), np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    m = mo.Motion([q0, q1], sp, t0=10.0)
    assert m.t_end == pytest.approx(10.0 + 1.875 / sp[0])
    assert np.allclose(m.sample(10.0), q0) and np.allclose(m.sample(m.t_end + 1), q1)
    ts = np.linspace(10.0, m.t_end, 400)
    v = np.diff([m.sample(t)[0] for t in ts]) / np.diff(ts)
    assert v.max() <= sp[0] * 1.001


# -- floor vision ----------------------------------------------------------------------------------------------------
def _depth_of(cam_T, K, wh, boxes):
    """Depth image of the floor plane plus axis-aligned boxes (x0, x1, y0, y1, h), by ray casting."""
    W, H = wh
    fx, fy, cx, cy = K
    v, u = np.mgrid[0:H, 0:W]
    rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, float)], axis=-1) @ cam_T[:3, :3].T
    o = cam_T[:3, 3]
    s_best = np.where(rays[..., 2] < 0, (0 - o[2]) / np.minimum(rays[..., 2], -1e-9), np.inf)
    for x0, x1, y0, y1, h in boxes:
        s = (h - o[2]) / np.minimum(rays[..., 2], -1e-9)                    # the top face
        p = o + rays * s[..., None]
        hit = (rays[..., 2] < 0) & (p[..., 0] > x0) & (p[..., 0] < x1) & (p[..., 1] > y0) & (p[..., 1] < y1)
        s_best = np.where(hit & (s < s_best), s, s_best)
    return s_best.astype(np.float32)                                         # z of the optical frame = s (ray z = 1)


K_DEPTH, WH_DEPTH = (142.8, 142.8, 160.0, 100.0), (320, 200)     # the left camera's 70 deg at 320 x 200


def test_detect_finds_a_block_on_the_floor_and_its_size(kin):
    t = TidyTask(kin)
    z = _depth_of(t.T_base_cam, K_DEPTH, WH_DEPTH, [(0.50, 0.54, -0.03, 0.03, 0.03)])   # 40 x 60 x 30 mm, 0.5 m ahead
    dets = fv.detect(fv.DepthFrame(0.0, z, K_DEPTH, t.T_base_cam))
    assert len(dets) == 1
    d = dets[0]
    assert abs(d.x - 0.52) < 0.012 and abs(d.y) < 0.012 and abs(d.top - 0.03) < 0.004
    assert 0.045 < d.length < 0.075 and 0.025 < d.width < 0.055 and not d.big


def test_detect_leaves_out_tall_things(kin):
    t = TidyTask(kin)
    K, wh = K_DEPTH, WH_DEPTH
    z = _depth_of(t.T_base_cam, K, wh, [(0.60, 0.64, -0.02, 0.02, 0.40)])     # a chair leg
    assert fv.detect(fv.DepthFrame(0.0, z, K, t.T_base_cam)) == []


def test_detect_leaves_out_a_rugs_edge(kin):
    """A 12 mm rug whose edge crosses the view, in noisy depth: no objects; a cube on the bare floor beside it: one."""
    t = TidyTask(kin)
    K, wh = K_DEPTH, WH_DEPTH
    rug = (0.45, 2.0, -2.0, -0.02, 0.012)                                  # the rug's top face (to the right)
    rng = np.random.default_rng(1)
    on_rug = (0.55, 0.58, -0.15, -0.12, 0.012 + 0.03)                    # a cube standing on the rug
    for boxes, n in (([rug], 0), ([rug, (0.50, 0.53, 0.06, 0.09, 0.03)], 1), ([rug, on_rug], 1)):
        z = _depth_of(t.T_base_cam, K, wh, boxes)
        z = z * (1 + rng.normal(0, 0.004, z.shape)).astype(np.float32)   # ~4 mm at 1 m
        dets = [d for d in fv.detect(fv.DepthFrame(0.0, z, K, t.T_base_cam)) if not d.big]
        assert len(dets) == n, dets


def test_a_bare_floors_depth_noise_is_no_rug():
    """The riser D435 (30 deg down) sees ~100k floor points: the noise's high tail made rugs 5-10 mm up that flattened
    a crayon and a brick on them, on some RANSAC seeds (Nov 6). Both are found on every seed."""
    T = np.eye(4)
    T[:3, :3] = [[0.0, -0.5, 0.866], [-1.0, 0.0, 0.0], [0.0, -0.866, -0.5]]
    T[:3, 3] = (0.198, 0.018, 0.189)
    K, wh = (244.0, 244.0, 240.0, 135.0), (480, 270)                      # 89 x 58 deg
    crayon, brick = (0.80, 0.89, -0.38, -0.37, 0.011), (0.62, 0.67, -0.35, -0.33, 0.025)
    rng = np.random.default_rng(3)
    z = _depth_of(T, K, wh, [crayon, brick])
    z = z * (1 + rng.normal(0, 0.01, z.shape)).astype(np.float32)         # the floor's heights: sd 2 mm
    for seed in range(10):
        dets = fv.detect(fv.DepthFrame(0.0, z, K, T), rng=np.random.default_rng(seed))
        assert len(dets) == 2, (seed, dets)


def test_floor_map_merges_and_keeps_picked_ones_out():
    m = fv.FloorMap()
    d = fv.Detection(1.0, 0.5, 0.03, 0.04, 0.03, 0.0, 50)
    m.update(0.0, [d])
    m.update(0.1, [fv.Detection(1.02, 0.5, 0.03, 0.04, 0.03, 0.0, 50)])
    assert len(m.tracked) == 1 and m.tracked[0].seen == 2
    m.tracked[0].status = "picked"
    m.update(0.2, [fv.Detection(1.01, 0.5, 0.03, 0.04, 0.03, 0.0, 50)])
    assert m.candidates() == []


def test_floor_map_keeps_a_neighbour_beside_a_picked_one():
    """Two cubes 5 cm apart are two objects, and picking one leaves the other pickable (Dec 9: it was folded into the
    first, then kept out as the picked one's leftover)."""
    m = fv.FloorMap()
    a = fv.Detection(1.0, 0.50, 0.04, 0.04, 0.04, 0.0, 80)
    b = fv.Detection(1.0, 0.55, 0.03, 0.03, 0.03, 0.0, 50)
    m.update(0.0, [a, b])
    m.update(0.1, [b, a])
    assert len(m.tracked) == 2 and all(o.seen == 2 for o in m.tracked)
    first = min(m.tracked, key=lambda o: abs(o.det.y - 0.50))
    assert abs(first.det.y - 0.50) < 1e-9                       # not dragged toward its neighbour
    first.status = "picked"
    m.update(0.2, [fv.Detection(1.0, 0.551, 0.03, 0.03, 0.03, 0.0, 50)])
    assert [round(o.det.y, 2) for o in m.candidates()] == [0.55]
    m.tracked = [first]                                         # the neighbour first seen after the pick
    m.update(0.3, [fv.Detection(1.0, 0.552, 0.03, 0.03, 0.03, 0.0, 50)])
    assert [round(o.det.y, 2) for o in m.candidates()] == [0.55]


# -- wrist vision ----------------------------------------------------------------------------------------------------
def test_refine_finds_a_red_block_on_a_wooden_floor():
    K = (207.8, 207.8, 160.0, 120.0)
    T = np.eye(4)
    T[:3, :3] = np.diag([1.0, -1.0, -1.0])                     # looking straight down from 0.2 m
    T[:3, 3] = (0.35, 0.0, 0.20)
    rng = np.random.default_rng(0)
    img = np.clip(np.array([200, 170, 120]) + rng.normal(0, 4, (240, 320, 3)), 0, 255)
    true = (0.36, 0.012)
    # the block's top (30 x 30 mm at 30 mm) seen from 0.17 m: pixels within it
    f = K[0] / 0.17
    u0, v0 = K[2] + f * (true[0] - 0.35), K[3] + f * (true[1] - 0.0)       # optical x = base x, y = -base y
    v0 = K[3] - f * (true[1])
    img[int(v0 - f * 0.015):int(v0 + f * 0.015), int(u0 - f * 0.015):int(u0 + f * 0.015)] = (200, 30, 30)
    frame = WristFrame(0.0, img.astype(np.uint8), K, T)
    guess = fv.Detection(0.35, 0.0, 0.03, 0.03, 0.03, 0.0, 50)
    r = refine(frame, guess)
    assert r is not None
    assert abs(r.x - true[0]) < 0.004 and abs(r.y - true[1]) < 0.004


def test_the_self_mask_covers_the_fingers(kin):
    t = TidyTask(kin)
    q = kin.ik([0.33, 0.0, 0.12], DOWN, yaw=math.pi / 2)
    fk = kin.fk(q)
    T = fk["wrist_cam"] @ MJ_TO_OPTICAL
    wc = kin.cfg.wrist_cam
    boxes = [box_corners(fk["arm_gripper"], lo, hi) for lo, hi in wc["self_gripper"]]
    m = self_mask((240, 320), (207.8, 207.8, 160.0, 120.0), T, boxes)
    assert 0.02 < m.mean() < 0.45                                    # the fingers at the image's edge, not all of it
    assert not m[120, 160]                                           # the middle (under the fingers) is clear
    del t


def _held_image(kin, q, side, zc, yc, skew, shape=(240, 320), up=0.0):
    """The wrist camera's view (ray-traced) of a purple cube held fingers down: its centre at (zc, yc) in the tool
    frame, turned skew about the fingers, its top face top_x along them; a wooden floor at z = 0, the fingers black."""
    K = (207.8, 207.8, shape[1] / 2, shape[0] / 2)
    fk = kin.fk(q)
    Tc = fk["wrist_cam"] @ MJ_TO_OPTICAL
    Tt = kin.tool(q)
    H, W = shape
    vv, uu = np.mgrid[0:H, 0:W]
    rays = np.stack([(uu - K[2]) / K[0], (vv - K[3]) / K[1], np.ones_like(uu, float)], -1).reshape(-1, 3)
    d = rays @ Tc[:3, :3].T
    o = Tc[:3, 3]
    rng = np.random.default_rng(1)
    img = np.clip(np.array([205, 175, 125]) + rng.normal(0, 4, (H * W, 3)), 0, 255)
    top_x = -(side - 0.011)                                   # gripped 11 mm up (the tool's height at the grasp)
    tx = top_x - up                                           # ... and pushed up the fingers this much
    # the cube in its own frame: the tool frame, shifted to its centre and turned skew about the tool's x axis
    c, s_ = math.cos(skew), math.sin(skew)
    R = Tt[:3, :3] @ np.array([[1, 0, 0], [0, c, s_], [0, -s_, c]])      # z turned toward y
    ctr = Tt[:3, :3] @ np.array([tx + side / 2, yc, zc]) + Tt[:3, 3]
    ol, dl = (o - ctr) @ R, d @ R
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (-side / 2 - ol) / dl, (side / 2 - ol) / dl
    tn, tf_ = np.nanmax(np.minimum(t1, t2), axis=1), np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tn <= tf_) & (tf_ > 0)
    img[hit] = (110, 40, 160)
    img = img.reshape(H, W, 3)
    boxes = [box_corners(fk["arm_gripper"], lo, hi) for lo, hi in kin.cfg.wrist_cam["self_gripper"]]
    m = self_mask((H, W), K, Tc, boxes)
    img[m] = (20, 20, 20)
    return WristFrame(0.0, img.astype(np.uint8), K, Tc, m), Tt, top_x


@pytest.mark.parametrize("yc, skew_deg, up", [(0.0, 0.0, 0.0), (0.006, 0.0, 0.0), (-0.005, 6.0, 0.0),
                                               (0.003, -8.0, 0.0), (-0.002, 0.0, 0.003), (0.004, 4.0, 0.002)])
def test_held_finds_where_the_block_sits_in_the_fingers(kin, yc, skew_deg, up):
    """Across the pads, turned, and pushed up the fingers as it was gripped (the sim's cubes rode 2.5 mm up)."""
    side = 0.04
    q = kin.ik([0.33, 0.0, 0.011 + 0.12], DOWN, yaw=0.4)
    gap = side * (abs(math.cos(math.radians(skew_deg))) + abs(math.sin(math.radians(skew_deg))))
    frame, Tt, top_x = _held_image(kin, q, side, gap / 2, yc, math.radians(skew_deg), up=up)
    r = held(frame, Tt, side, gap, top_x)
    assert r is not None
    assert abs(r.yc - yc) < 0.0015 and abs(math.degrees(r.skew) - skew_deg) < 2.5, (r, yc, skew_deg)
    assert abs((top_x - r.top_x) - up) <= 0.002, (r.top_x, top_x, up)


def test_held_says_none_for_a_block_the_floors_colour(kin):
    q = kin.ik([0.33, 0.0, 0.131], DOWN, yaw=0.4)
    frame, Tt, top_x = _held_image(kin, q, 0.04, 0.02, 0.0, 0.0)
    frame.rgb[(frame.rgb == (110, 40, 160)).all(axis=2)] = (205, 175, 125)
    assert held(frame, Tt, 0.04, 0.04, top_x) is None


def test_a_jog_moves_one_joint_in_its_range_and_never_into_the_robot(kin):
    """The console's "by hand": one joint by a step from where the arm is sent, at most 30 deg, kept in range;
    refused when it would hit something; from the drop (in the bin's box) the arm may move."""
    P = TidyTask(kin).poses
    q = P["ready"]
    t, why = mo.jog(kin, q, 0, math.radians(5))
    assert why == "" and abs(t[0] - q[0] - math.radians(5)) < 1e-9 and np.allclose(t[1:], q[1:])
    t, _ = mo.jog(kin, q, 0, math.radians(90))                          # capped
    assert abs(t[0] - q[0] - mo.JOG_MAX) < 1e-9
    edge = q.copy()
    edge[0] = kin.hi[0]
    assert mo.jog(kin, edge, 0, 0.1)[0] is None                          # the end of its range
    t, _ = mo.jog(kin, q, 1, 0.1, base=mo.jog(kin, q, 1, 0.1)[0])        # a click while one plays adds up
    assert abs(t[1] - q[1] - 0.2) < 1e-9
    # down towards the floor from ready (16 cm over it, fingers down) a step at a time: refused before it gets there
    q2, hit = q.copy(), ""
    for _ in range(40):
        nxt, hit = mo.jog(kin, q2, 1, math.radians(15))
        if nxt is None:
            break
        assert kin.clear(nxt)[0]
        q2 = nxt
    assert hit.startswith("it would hit"), "the shoulder ran its whole range without a refusal"
    assert mo.jog(kin, P["drop"], 4, math.radians(5))[0] is not None     # the wrist turns over the bin


def _touching(kin, P):
    """A pose that touches something: the ready pose with the shoulder lowered until it isn't clear."""
    q = P["ready"].copy()
    while kin.clear(q)[0]:
        q[1] += 0.02
        assert q[1] < kin.hi[1], "never touched"
    return q


def test_no_unchecked_path_plays(kin):
    """plan_checked: plan()'s path, or from a touching pose one step out to a clear via then checked, else None."""
    P = TidyTask(kin).poses
    via = [P[n] for n in ("high", "ready", "predrop") if n in P]
    path, why = mo.plan_checked(kin, P["stow"], P["ready"], via=via)
    assert path is not None and why == ""
    q = _touching(kin, P)
    path, why = mo.plan_checked(kin, q, P["stow"], via=via)
    assert path is not None and why.startswith("recovering") and kin.clear(path[1])[0]
    assert all(kin.path_clear(a, b)[0] for a, b in zip(path[1:-1], path[2:]))
    assert mo.plan_checked(kin, q, P["stow"], via=None) == (None, f"it touches the {kin.clear(q)[1]} and no clear "
                                                                  "way out")


def test_trajectories_are_checked_whole_not_clipped(kin):
    P = TidyTask(kin).poses
    names = list(kin.cfg.joints)
    q0, q1 = P["stow"], P["high"]
    slow = 3.0 * float(np.max(np.abs(q1 - q0))) / kin.cfg.servos["speed"] + 0.5
    times, wps = mo.check_trajectory(kin, q0, names, [(0.0, list(q0)), (slow, list(q1))])
    assert times == [0.0, slow] and np.allclose(wps[-1], q1)                     # MoveIt's start point skipped
    times, wps = mo.check_trajectory(kin, q0, ["wrist_roll"], [(1.0, [q0[4] + 0.2])])  # a subset of the joints
    assert times == [0.0, 1.0] and wps[-1][4] == pytest.approx(q0[4] + 0.2) and np.allclose(wps[-1][:4], q0[:4])
    out = list(q1)
    out[0] = kin.hi[0] + 0.1
    bad = {"names": (["nope"], [(1.0, [0.0])]), "dims": (names, [(1.0, [0.0])]),
           "nan": (names, [(1.0, [math.nan] * 6)]), "range": (names, [(slow, out)]),
           "order": (names, [(2 * slow, list(q1)), (slow, list(q0))]), "fast": (names, [(0.05, list(q1))]),
           "hits": (names, [(slow, list(_touching(kin, P)))])}
    for case, (n, pts) in bad.items():
        times, why = mo.check_trajectory(kin, q0, n, pts)
        assert times is None and why, case


# -- the task --------------------------------------------------------------------------------------------------------
def test_the_tasks_poses_are_clear_and_it_grasps_at_the_sweet_spot(kin):
    t = TidyTask(kin)
    for name in ("stow", "ready"):
        assert kin.clear(t.poses[name])[0], name
    assert kin.clear(t.poses["drop"], allow_bin=True)[0]
    P = t.poses
    via = [P[n] for n in ("high", "ready", "predrop") if n in P]          # as TidyTask._go
    for a, b in (("stow", "ready"), ("ready", "stow"), ("stow", "drop"), ("drop", "stow"), ("ready", "drop")):
        assert mo.plan(kin, P[a], P[b], via=via, allow_bin=True) is not None, (a, b)
    for a, b in (("stow", "high"), ("high", "stow")):                    # the console's other poses
        assert mo.plan(kin, P[a], P[b], via=via) is not None, (a, b)
    p = PickParams()
    for yaw in (0.0, 0.8, 1.6):
        d = fv.Detection(p.sweet[0], p.sweet[1], 0.03, 0.04, 0.03, yaw, 50)
        g = t._grasp_for((0.0, 0.0, 0.0), d, t.poses["ready"])
        assert g is not None, yaw
        hover, tool, qh, gy = g
        assert kin.clear(qh)[0]
        # the fingers close across the short side
        assert abs(math.cos(gy - (yaw + math.pi / 2))) > 0.99


# -- the RealSense D435 as the depth camera (design.md 4.11) ---------------------------------------------------------
def test_depth_images_decode_from_either_camera():
    """32FC1 m (the sim's stereo pair) and 16UC1 mm with 0 = no match (realsense2_camera) give the same metres."""
    z = np.array([[0.5, np.nan], [1.234, 2.0]], np.float32)
    assert np.array_equal(fv.decode_depth("32FC1", z.tobytes(), 2, 2), z, equal_nan=True)
    mm = np.where(np.isfinite(z), np.round(z * 1000), 0).astype(np.uint16)
    got = fv.decode_depth("16UC1", mm.tobytes(), 2, 2)
    assert np.isnan(got[0, 1]) and got[[0, 1, 1], [0, 0, 1]] == pytest.approx([0.5, 1.234, 2.0], abs=1e-6)
    assert fv.decode_depth("rgb8", b"", 0, 0) is None


def test_the_depth_cloud_is_decimated_like_the_drivers_filter():
    """A flat wall 1.5 m ahead, a quarter of it unmatched: one point per 4 x 4 block (each block's median), every
    point on the wall, no point from a block with nothing in it."""
    K = (243.5, 243.5, 240.0, 135.0)
    z = np.full((270, 480), 1.5, np.float32)
    z[:, :120] = np.nan
    P = fv.cloud_points(z, K, 4)
    assert len(P) == (270 // 4) * ((480 - 120) // 4)
    assert P[:, 2] == pytest.approx(1.5) and P[:, 0].min() > (120 - 240) / 243.5 * 1.5
    assert len(fv.cloud_points(z, K, 1)) == np.isfinite(z).sum()


def test_the_d435_robot_has_its_own_config():
    """robot_arm_d435.json (robot_export.ARM_D435): the same arm, the D435's depth camera first (the tidy's looks),
    on the arm riser's front 30 deg down (design.md 4.11, Nov 5; the nose's 7.5 before) so the close look steps back,
    its body a keep-out for the arm, its frames realsense2_camera's names (the colour camera's for the wall tags)."""
    from omni_arm.kinematics import config_path
    stereo, d435 = ArmConfig(), ArmConfig(config_path("d435"))
    assert config_path("") == config_path() and config_path("d435").name == "robot_arm_d435.json"
    assert d435.raw["robot"]["depth_camera"] == "d435" and "depth_camera" not in stereo.raw["robot"]
    c = d435.cameras[0]
    assert c["name"] == "d435" and (c["width"], c["height"]) == (480, 270) and 0.09 < c["min_z"] < 0.13
    view = -np.array(c["R"])[:, 2]                                   # a MuJoCo camera looks along its -z
    assert math.degrees(math.asin(-view[2])) == pytest.approx(30.0, abs=0.5) and 0.17 < c["pos"][0] < 0.217
    assert c["pos"][2] > 0.163 + 0.01                                # over the lidar's scan plane
    # the same arm, its base 6.1 mm lower on the v18 tower (robot_export.ARM_RISER_V18): only the mount's z differs
    mount = lambda cfg: [b for b in cfg.chain if b["body"] == "arm_mount"][0]
    assert mount(stereo)["pos"][2] - mount(d435)["pos"][2] == pytest.approx(0.0061, abs=1e-4)
    assert mount(stereo)["pos"][:2] == mount(d435)["pos"][:2] == [0.14, 0.0]
    rest = lambda cfg: [b for b in cfg.chain if b["body"] != "arm_mount"]
    assert rest(d435) == rest(stereo) and d435.poses.keys() == stereo.poses.keys()
    assert any("D435" in k.get("note", "") for k in d435.keep_out)
    assert {"d435_link", "d435_depth_optical_frame", "d435_color_optical_frame"} <= {f["child"] for f in d435.frames}
    t = TidyTask(ArmKinematics(d435))
    assert t.T_base_cam[:3, 3] == pytest.approx(c["pos"]) and -0.55 < t.T_base_cam[2, 2] < -0.45  # optical z: 30 deg down
    assert t.p.look_back == pytest.approx(0.10) and 0.36 < t.p.view_near < 0.42
    assert TidyTask(ArmKinematics(stereo)).p.look_back == 0.0


# -- carry, put down, the tower (the console's Fetch and Block tower; MuJoCo: studies/arm_carry.py) ------------------
def test_blocks_are_cube_like_things_of_a_blocks_size(kin):
    from omni_arm.floor_vision import Detection
    t = TidyTask(kin)
    assert t.is_block(Detection(1, 0, 0.04, 0.065, 0.042, 0, 200))           # a 40 mm cube, its footprint smeared
    assert not t.is_block(Detection(1, 0, 0.012, 0.03, 0.03, 0, 200))        # a cap: too flat
    assert not t.is_block(Detection(1, 0, 0.012, 0.09, 0.012, 0, 200))       # a crayon
    assert not t.is_block(Detection(1, 0, 0.04, 0.2, 0.15, 0, 200, True))    # too big


def test_the_base_drives_round_the_tower_never_through_it(kin):
    t = TidyTask(kin)
    t.mode, t.state = "tower", "APPROACH"
    t.tower = dict(x=1.0, y=0.0, top=0.08, n=2, yaw=0.0)
    g = t._tower_detour((0.0, 0.05, 0.0), (2.0, 0.0, 0.0))               # straight through it: a point beside it
    assert g != (2.0, 0.0, 0.0) and math.hypot(g[0] - 1.0, g[1]) > t.p.tower_keep and g[1] > 0
    assert t._tower_detour((0.0, 1.0, 0.0), (2.0, 1.0, 0.0)) == (2.0, 1.0, 0.0)     # clear of it: as asked
    t.state = "P_APPROACH"                                                  # to stack on it: the one way in
    assert t._tower_detour((0.0, 0.05, 0.0), (0.69, 0.0, 0.0)) == (0.69, 0.0, 0.0)


def test_an_approach_held_without_headway_gives_the_object_up(kin):
    """Dec 5 (v13 final t1): the straight drive to an object by a doorway held at the jamb by the lidar guard waited
    300 s for the console's timeout; approach_stall s without headway gives that object up and the tidy goes on."""
    from omni_arm.floor_vision import Detection
    from omni_arm.pick import Inputs, Outputs
    t = TidyTask(kin)
    o = fv.Tracked(1, Detection(2.0, 0.0, 0.03, 0.032, 0.011, 0, 200))
    t.target, t.state, t.failed = o, "APPROACH", 0
    t._approach_goal((0.0, 0.0, 0.0))
    held = (1.0, 0.0, 0.0)                                                  # stopped at the jamb, 1 m short
    for k in range(int(t.p.approach_stall / 0.5)):
        out = Outputs()
        t._s_approach(0.5 * k, Inputs(pose=held, arm=None), out, None)
        assert t.state == "APPROACH" and out.twist is not None and out.twist[0] > 0     # still pushing toward it
    out = Outputs()
    t._s_approach(t.p.approach_stall + 1.0, Inputs(pose=held, arm=None), out, None)
    assert t.state == "STOW" and t.target is None and o.status == "failed" and t.unreached == 1
    assert t.failed == 0                                                    # not a try: max_objects counts picks and grasps
    assert out.twist == (0.0, 0.0, 0.0) and "blocked" in t.events[-1][2]
    t2 = TidyTask(kin)                                                      # slow headway is still headway
    t2.target, t2.state = fv.Tracked(1, Detection(2.0, 0.0, 0.03, 0.032, 0.011, 0, 200)), "APPROACH"
    t2._approach_goal((0.0, 0.0, 0.0))
    for k in range(60):
        t2._s_approach(0.5 * k, Inputs(pose=(0.02 * k, 0.0, 0.0), arm=None), Outputs(), None)
    assert t2.state == "APPROACH"


def test_a_look_drive_held_short_marks_the_way_and_looks_from_there(kin):
    """Dec 5 (v13 t2): the drive to the next look's spot held at a gap the lidar guard wouldn't pass waited for the
    console's timeout; now it marks the spot ahead stuck (no plan through it again) and looks round from where it is."""
    from omni_arm.pick import Inputs, Outputs
    t = TidyTask(kin)
    from omni_arm.coverage import Coverage
    t.cover = Coverage((0.0, 0.0), 2.0)
    t.state, t.path = "GO", [(1.0, 0.0), (2.0, 0.0)]
    held = (0.5, 0.0, 0.0)
    for k in range(int(t.p.approach_stall / 0.5) + 3):
        out = Outputs()
        t._s_go(0.5 * k, Inputs(pose=held, arm=None), out, None)
        if not t.path:
            break
        assert out.twist is not None and out.twist[0] > 0                      # still pushing toward the leg's end
    assert t.path == [] and out.twist == (0.0, 0.0, 0.0) and 0.5 * k > t.p.approach_stall
    ij = t.cover.cell(0.8, 0.0)
    assert ij is not None and t.cover.stuck[ij] and not t.cover.traversable()[ij]


def test_a_search_whose_looks_add_nothing_ends(kin):
    """Dec 5 (v13 s1): a tower search circled 20+ look spots at 37-40% checked until the mission's 900 s timeout;
    cover_stall looks that together add under 1% of the floor end it as covered."""
    from types import SimpleNamespace
    t = TidyTask(kin)
    t.start(0.0)

    class Stuck:                                       # always a spot worth a look, never more floor checked
        def plan(self, pose, near, far):
            return SimpleNamespace(goal=(1.0, 0.0), path=[(1.0, 0.0)], gain=0.1, dist=1.0)

        def coverage(self):
            return {"share": 0.40, "unchecked": 1.0}

        def todo_near(self, *a):
            return False

        def end_look(self, *a):
            pass
    t.cover, t.turned = Stuck(), 0
    plans = 0
    for k in range(3 * t.p.cover_stall):
        t.state = "LOOK"
        t._next_look(0.5 * k, SimpleNamespace(pose=(0.0, 0.0, 0.0)))
        if t.state != "GO":
            break
        plans += 1
    assert t.state == "DONE" and plans == t.p.cover_stall


def test_start_and_place_check_what_the_arm_holds(kin):
    t = TidyTask(kin)
    with pytest.raises(ValueError):
        t.start_place(0.0, ahead=True)                                      # nothing held
    t.history.append((0.0, (1.0, 2.0, 0.5)))
    t.held = dict(id=4, width=0.04, height=0.04, yaw=0.0, tip=0.005)
    with pytest.raises(ValueError):
        t.start(0.0)                                                        # holding: put it down first
    t.start_place(0.0, ahead=True)
    sx = t.p.sweet[0]
    assert t.state == "P_HOVER" and t.place["x"] == pytest.approx(1.0 + sx * math.cos(0.5))
    assert t.status()["held"]["id"] == 4 and t.status()["mode"] == "place"
    t.stop(0.1)                                                             # stopped while holding: into the bin
    assert t.state == "TO_BIN" and t.place is None


# -- statics (design.md 4.5): gravity, a point's torque, the Jacobian -------------------------------------------------

def _potential(kin, q, g):
    """The links' potential energy in gravity g: -sum m g . p."""
    _, T = kin.joint_frames(q)
    return -sum(l["mass"] * np.asarray(g) @ (T[l["body"]][:3, :3] @ l["com"] + T[l["body"]][:3, 3])
                for l in kin.cfg.inertials)


def test_gravity_is_minus_the_slope_of_the_potential(kin):
    rng = np.random.default_rng(5)
    g = np.array([0.4, -0.2, -9.79])                                  # a tilted base
    for _ in range(10):
        q = np.r_[rng.uniform(-1, 1, 5), 0.0]
        G = kin.gravity(q, g)
        for j in range(5):
            dq = np.zeros(6)
            dq[j] = 1e-6
            slope = (_potential(kin, q + dq, g) - _potential(kin, q - dq, g)) / 2e-6
            assert G[j] == pytest.approx(-slope, abs=1e-6)
        assert G[5] == 0.0
    assert abs(kin.gravity(np.zeros(6))[0]) < 1e-9                   # level: nothing turns the pan


def test_a_points_torque_is_its_jacobian_transposed(kin):
    rng = np.random.default_rng(6)
    for _ in range(10):
        q = np.r_[rng.uniform(-1, 1, 5), 0.0]
        p = rng.normal(0, 0.03, 3)
        f = rng.normal(0, 3, 3)
        J = kin.jacobian(q, p)
        assert np.allclose(kin.point_torque(q, f, p)[:5], J.T @ f, atol=1e-12)
        dq = np.zeros(6)
        dq[2] = 1e-6                                                  # and the Jacobian is the point's motion
        _, T0 = kin.joint_frames(q)
        _, T1 = kin.joint_frames(q + dq)
        P0 = T0["arm_gripper"][:3, :3] @ p + T0["arm_gripper"][:3, 3]
        P1 = T1["arm_gripper"][:3, :3] @ p + T1["arm_gripper"][:3, 3]
        assert np.allclose((P1 - P0) / 1e-6, J[:, 2], atol=1e-6)


def test_the_links_inertia_is_the_kinetic_energys_mass_matrix(kin):
    """inertia_torque(q, a) = M(q) a with M from the links' kinetic energy (point masses): d KE / d qdot = M qdot."""
    rng = np.random.default_rng(7)

    def ke(q, qd):
        e = 1e-7
        _, T0 = kin.joint_frames(q)
        _, T1 = kin.joint_frames(q + e * qd)
        tot = 0.0
        for l in kin.cfg.inertials:
            p0 = T0[l["body"]][:3, :3] @ l["com"] + T0[l["body"]][:3, 3]
            p1 = T1[l["body"]][:3, :3] @ l["com"] + T1[l["body"]][:3, 3]
            tot += 0.5 * l["mass"] * np.sum(((p1 - p0) / e) ** 2)
        return tot

    for _ in range(5):
        q = np.r_[rng.uniform(-1, 1, 5), 0.0]
        qd = np.r_[rng.normal(0, 1, 5), 0.0]
        Mqd = kin.inertia_torque(q, qd)
        for j in range(5):
            h = np.zeros(6)
            h[j] = 1e-4
            assert Mqd[j] == pytest.approx((ke(q, qd + h) - ke(q, qd - h)) / 2e-4, abs=2e-6)


def test_compliance_maps_true_and_servo_angles(kin, tmp_path):
    """Dec 8: the sag past the encoders (arm "compliance", rad per N m): none, and the maps leave q as it is; some, and
    to_servo inverts to_true, the links hanging below what the servos read where gravity pulls them down."""
    import json
    q = np.radians([10.0, 40.0, -30.0, 20.0, 5.0, 10.0])
    assert np.array_equal(kin.to_true(q), q) and np.array_equal(kin.to_servo(q), q)
    raw = json.loads(kin.cfg.path.read_text())
    raw["arm"]["compliance"] = {"shoulder_lift": math.radians(1.4), "elbow_flex": math.radians(0.5),
                                "wrist_flex": math.radians(-0.5)}
    p = tmp_path / "with_sag.json"
    p.write_text(json.dumps(raw))
    ks = ArmKinematics(ArmConfig(p))
    qs = ks.to_servo(q)
    assert np.allclose(ks.to_true(qs), q, atol=1e-8)
    d = np.degrees(ks.to_true(q) - q)
    assert d[0] == 0.0 and d[4] == 0.0 and d[5] == 0.0
    assert 0.0 < np.abs(d[1:4]).max() < 2.0                  # a fraction of a degree to a degree or so
    tip = kin.fk(q)["arm_gripper"][2, 3]
    assert ks.fk(ks.to_true(q))["arm_gripper"][2, 3] != pytest.approx(tip, abs=1e-5)


def test_a_motion_planned_during_a_long_step_starts_when_sent():
    """Dec 14: the robot's grasp planning took 5 s; the motion planned at the step's start reached the driver 5 s
    late and was played from its end, at the servos' full speed. MotionSync shifts a new one to start now."""
    from types import SimpleNamespace
    from omni_arm import motion as mo
    from omni_arm.brain_core import MotionSync
    m = mo.Motion([np.zeros(6), np.full(6, 0.5)], np.full(6, 1.0), 10.0)
    dur = m.t[-1] - m.t[0]
    task = SimpleNamespace(motion=m, goal=None)
    s = MotionSync()
    (cmd, times, _, _), = s.commands(task, 15.0)
    assert times[0] == pytest.approx(15.0) and times[-1] - times[0] == pytest.approx(dur)
    assert m.t[0] == pytest.approx(15.0)                       # the task's copy too: it waits for the real motion
    assert s.commands(task, 16.0) == []                        # sent: never shifted again
    m.t[-1] += 0.5                                             # re-timed by the task: sent as it is
    (_, times, _, _), = s.commands(task, 30.0)
    assert times[0] == pytest.approx(15.0)
    on_time = mo.Motion([np.zeros(6), np.ones(6)], np.full(6, 1.0), 40.0)
    (_, times, _, _), = MotionSync().commands(SimpleNamespace(motion=on_time, goal=None), 40.0)
    assert times[0] == 40.0


def test_close_across_and_the_standoff():
    """Dec 14, his rules: the jaw closes along the robot's left-right only, fingers down; the object 0.165 m straight
    ahead of the depth camera, the close look and the grasp from there (no creep)."""
    kin = ArmKinematics(ArmConfig(config_path("d435")))
    t = TidyTask(kin)
    t.p.close_across = True
    t.set_standoff(0.165)
    assert t.p.sweet == (pytest.approx(kin.cfg.cameras[0]["pos"][0] + 0.165, abs=1e-4), 0.0) and t.p.look_back == 0.0
    gp_ = t._grasp_params()
    assert gp_.close_psi == pytest.approx(math.pi / 2)
    d = fv.Detection(x=t.p.sweet[0], y=0.0, yaw=0.7, length=0.05, width=0.04, top=0.047, n=200)
    hover, tool, qh, yaw = t._grasp_for((0.0, 0.0, 0.0), d, kin.cfg.poses["stow"])
    assert abs(math.sin(yaw)) == pytest.approx(1.0) and abs(tool[0] - t.p.sweet[0]) < 1e-6


def test_letting_go_waits_for_the_jaw_to_open():
    """Dec 14, the robot at 20 % speed: a fixed 0.8 s over the bin ended before the jaw opened past the object, and the
    stow carried it back. The release waits for the jaw to get there (or stop), then let_go for it to fall."""
    kin = ArmKinematics(ArmConfig(config_path("d435")))
    t = TidyTask(kin)
    q = np.array(kin.cfg.poses["drop"], float)
    t.goal = q.copy()
    t.goal[5] = math.radians(47)
    t.motion = None
    t.state, t.t_state = "RELEASE", 0.0
    jaw = lambda deg: np.r_[q[:5], math.radians(deg)]
    assert not t._jaw_open(0.1, jaw(28))                         # just begun
    for k in range(10, 47):                                       # still opening: 28 -> 47 deg at ~20 deg/s
        assert not t._jaw_open(0.02 * k + 0.5, jaw(min(47, 28 + 20 * 0.02 * k)))
    k_open = next(k for k in range(60, 200) if t._jaw_open(0.02 * k + 0.5, jaw(47)))
    assert 0.02 * k_open >= t.p.let_go
    t2 = TidyTask(kin)                                            # stopped short (held by something): still counts
    t2.goal, t2.motion, t2.state, t2.t_state = t.goal.copy(), None, "RELEASE", 0.0
    done = [s for s in np.arange(0.2, 3.0, 0.02) if t2._jaw_open(s, jaw(35))]
    assert done and done[0] < 0.2 + t2.p.jaw_still_s + t2.p.let_go + 0.1


def test_a_far_look_follows_only_what_stands_clear_of_the_floors_noise(kin):
    """Dec 14, the robot's D435: a tidy drove to 9 things 1.0-1.5 m off, 9-24 mm wide, none there on the close look.
    far_top / far_px: a far detection is followed only when it is taller than the floor's error there and a few
    pixels wide; near ones as before."""
    from omni_arm.floor_vision import Detection
    t = TidyTask(kin)
    t.p.far_top, t.p.far_px = 0.008, 3.0
    fx, cam = 211.9, np.array([0.2, 0.0])

    def solid(d):                                        # _s_look's test
        r = math.hypot(d.x - cam[0], d.y - cam[1])
        return d.top >= fv.H_MIN + t.p.far_top * r * r and d.width >= t.p.far_px * r / fx
    assert not solid(Detection(1.5, 0.0, 0.012, 0.034, 0.011, 0, 40))      # a phantom: flat and thin far off
    assert solid(Detection(1.5, 0.0, 0.045, 0.06, 0.045, 0, 60))           # a toy there
    assert solid(Detection(0.4, 0.0, 0.010, 0.02, 0.008, 0, 80))           # near: as before
