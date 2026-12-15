"""The arm pen (Dec 6): the D435's frames over TCP (d435_link) and the tidy task with a fixed base (the arm on its riser,
no robot under it), on synthetic D435 depth. No ROS, no sim.

    python -m pytest -q ros/src/omni_arm/test/test_pen.py
"""

from __future__ import annotations

import io
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_arm import d435_link  # noqa: E402
from omni_arm import floor_vision as fv  # noqa: E402
from omni_arm.kinematics import ArmConfig, ArmKinematics, config_path  # noqa: E402
from omni_arm.pick import Inputs, TidyTask  # noqa: E402


# -- the D435 over TCP -------------------------------------------------------------------------------------------------
def test_frames_go_through_the_link_whole():
    w, h = 6, 4
    depth = bytes(range(2 * w * h))
    color = bytes(3 * w * h)
    meta = dict(w=w, h=h, fx=1.0, fy=1.0, cx=3.0, cy=2.0, n=7, serial="x", usb="3.2", aligned=True)
    s = io.BytesIO(d435_link.pack(meta, depth, color) + d435_link.pack(meta, depth))
    m, d, c = d435_link.read_frame(s.read)
    assert m == meta and d == depth and c == color
    m, d, c = d435_link.read_frame(s.read)                  # depth only
    assert d == depth and c is None
    with pytest.raises(ConnectionError):                    # the stream's end
        d435_link.read_frame(s.read)


def test_the_link_refuses_a_broken_stream():
    meta = dict(w=4, h=4, fx=1.0, fy=1.0, cx=2.0, cy=2.0)
    with pytest.raises(ValueError):
        d435_link.read_frame(io.BytesIO(b"XXXX" + d435_link.pack(meta, bytes(32))[4:]).read)
    with pytest.raises(ValueError):                         # a depth part of the wrong size for 4 x 4
        d435_link.read_frame(io.BytesIO(d435_link.pack(meta, bytes(30))).read)


# -- the fixed base ----------------------------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def kin():
    return ArmKinematics(ArmConfig(config_path("d435")))


def _d435(t: TidyTask):
    """The config's D435 depth intrinsics (480 x 270, 58 deg high)."""
    c = t.cam
    f = (c["height"] / 2) / math.tan(math.radians(c["fovy_deg"]) / 2)
    return (f, f, c["width"] / 2, c["height"] / 2), (c["width"], c["height"])


def _depth(t: TidyTask, boxes):
    """The floor plus boxes (x0, x1, y0, y1, h) in base_link, by ray casting from the D435."""
    K, (W, H) = _d435(t)
    T = t.T_base_cam
    v, u = np.mgrid[0:H, 0:W]
    rays = np.stack([(u - K[2]) / K[0], (v - K[3]) / K[1], np.ones_like(u, float)], axis=-1) @ T[:3, :3].T
    o = T[:3, 3]
    s_best = np.where(rays[..., 2] < 0, -o[2] / np.minimum(rays[..., 2], -1e-9), np.inf)
    for x0, x1, y0, y1, h in boxes:
        s = (h - o[2]) / np.minimum(rays[..., 2], -1e-9)
        p = o + rays * s[..., None]
        hit = (rays[..., 2] < 0) & (p[..., 0] > x0) & (p[..., 0] < x1) & (p[..., 1] > y0) & (p[..., 1] < y1)
        s_best = np.where(hit & (s < s_best), s, s_best)
    z = s_best.astype(np.float32)
    z[~np.isfinite(z) | (z > 4.0)] = 0.0
    return z, K


def _run(t: TidyTask, boxes, until, t_end=40.0, dt=0.05):
    """Step the task with an arm that follows its goals exactly, a fresh depth frame every step and no wrist camera;
    (states visited, every twist) until until(t) or t_end."""
    z, K = _depth(t, boxes)
    q = t.poses["stow"].copy()
    states, twists, now = [], [], 0.0
    while now < t_end and not until(t):
        depth = fv.DepthFrame(now, z, K, t.T_base_cam)
        out = t.step(now, Inputs((0.0, 0.0, 0.0), SimpleNamespace(q=q), depth, None))
        twists.append(out.twist)
        if not states or states[-1] != t.state:
            states.append(t.state)
        q = out.arm_goal.copy()
        now += dt
    return states, twists


DRIVING = {"TURN", "GO", "APPROACH", "CREEP", "P_APPROACH", "P_CREEP"}


def test_the_pen_task_never_drives_and_goes_down_without_a_wrist_camera(kin):
    """A 30 mm cube 0.345 m ahead (in the camera's view and the arm's reach): look, close look, hover, and down on the
    depth's spot once no wrist frame comes (the real arm has no wrist camera: REFINE waited for ever before Dec 6)."""
    t = TidyTask(kin, fixed_base=True)
    assert t.p.fixed_base and t.p.look_back == 0.0
    t.start(0.0, max_objects=1)
    states, twists = _run(t, [(0.33, 0.36, -0.015, 0.015, 0.03)], lambda t: t.state in ("DESCEND", "CLOSE", "DONE"))
    assert t.state in ("DESCEND", "CLOSE"), (states, t.events)
    # (the arm starts stowed: STOW hands over to LOOK in its first step)
    assert states[:5] == ["LOOK", "CHECK", "HOVER", "REFINE", "DESCEND"], states
    assert not DRIVING & set(states) and all(tw is None for tw in twists)
    d = t.grasp["det"]
    assert abs(d.x - 0.345) < 0.015 and abs(d.y) < 0.015


def test_the_pen_task_says_what_it_cant_reach_and_stops(kin):
    t = TidyTask(kin, fixed_base=True)
    t.start(0.0)
    states, twists = _run(t, [(0.585, 0.615, -0.015, 0.015, 0.03)], lambda t: t.state == "DONE", t_end=10.0)
    assert t.state == "DONE" and t.done_reason == "nothing in reach", t.events
    assert "out of reach: object 1 at (0.60" in t.events[-1][2] and "it reaches x" in t.events[-1][2]
    assert not DRIVING & set(states) and all(tw is None for tw in twists)
    t2 = TidyTask(kin, fixed_base=True)                                  # a bare floor: done, nothing in view
    t2.start(0.0)
    _run(t2, [], lambda t: t.state == "DONE", t_end=10.0)
    assert t2.state == "DONE" and t2.done_reason == "nothing in view"


def test_an_ai_pick_out_of_reach_ends_out_of_reach(kin):
    t = TidyTask(kin, fixed_base=True)
    fmap = fv.FloorMap()
    fmap.update(0.0, [fv.Detection(0.60, 0.0, 0.03, 0.03, 0.03, 0.0, 200)])
    t.start(0.0, only=1, fmap=fmap)
    _run(t, [(0.585, 0.615, -0.015, 0.015, 0.03)], lambda t: t.state == "DONE", t_end=10.0)
    assert t.state == "DONE" and t.outcome == "out_of_reach", t.events


def test_the_reach_band_overlaps_the_cameras_floor(kin):
    """Where the pen works: the arm's grasp band (hover and a fingers-down descent) on the centreline must reach past
    where the D435 starts to see the floor (view_near less its 5 cm margin), or nothing it sees can be picked. It is
    thin: 0.26-0.365 m against the floor from 0.311 m, ~5 cm (on the robot the base looks from 10 cm back and creeps in;
    the pen can't). The planned grasps (grasp.py, Dec 9: tilted, or held higher up) reach farther: 0.395 m, twice the
    band past the camera's floor."""
    box = TidyTask(kin, fixed_base=True, params=None)
    box.p.planner = False
    lo, hi = box.reach_band()
    floor_from = box.p.view_near - 0.05
    assert lo < floor_from < hi and 0.04 < hi - floor_from < 0.07, (lo, hi, floor_from)
    t = TidyTask(kin, fixed_base=True)
    lo2, hi2 = t.reach_band()
    assert lo2 == pytest.approx(lo) and hi2 > hi + 0.02, (lo2, hi2, hi)


def test_the_robot_task_is_unchanged(kin):
    t = TidyTask(kin)
    assert not t.p.fixed_base and t.p.look_back == pytest.approx(0.10)
