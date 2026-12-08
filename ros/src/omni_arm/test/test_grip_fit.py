"""grip_fit.py: the hand rendered into depth images by a camera that is off from where the config says; the fit finds
the offset.

    python -m pytest -q ros/src/omni_arm/test/test_grip_fit.py
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_arm import grip_fit as gf  # noqa: E402
from omni_arm.kinematics import ArmKinematics  # noqa: E402
from omni_arm.pick import TidyTask  # noqa: E402

MESH = Path(__file__).resolve().parents[2] / "omni_console" / "web" / "models" / "so101.json"
W, H = 480, 270
K = (240.0, 240.0, 240.0, 135.0)


@pytest.fixture(scope="module")
def setup():
    kin = ArmKinematics()
    return kin, TidyTask(kin).T_base_cam, gf.load_mesh(MESH)


def render(M_base, T_base_cam_true, floor=True):
    """A depth image (m) of the model's points and the floor z 0, nearest wins (a 2 x 2 splat: the points are sparse)."""
    Ti = np.linalg.inv(T_base_cam_true)
    z = np.full((H, W), np.inf)
    pts = [M_base]
    if floor:
        g = np.mgrid[0.15:0.7:0.002, -0.35:0.35:0.002].reshape(2, -1).T
        pts.append(np.c_[g, np.zeros(len(g))])
    P = gf.to_base(np.vstack(pts), Ti)
    P = P[P[:, 2] > 0.05]
    u = np.round(K[0] * P[:, 0] / P[:, 2] + K[2]).astype(int)
    v = np.round(K[1] * P[:, 1] / P[:, 2] + K[3]).astype(int)
    for du in (0, 1):
        for dv in (0, 1):
            uu, vv = u + du, v + dv
            ok = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
            np.minimum.at(z, (vv[ok], uu[ok]), P[ok, 2])
    z[~np.isfinite(z)] = 0.0
    return z


def poses(kin):
    out = []
    for x, y, zz, pitch in [(0.33, -0.05, 0.06, 90), (0.36, 0.05, 0.08, 90), (0.40, 0.0, 0.05, 60),
                            (0.32, 0.06, 0.10, 60), (0.38, -0.06, 0.09, 75), (0.35, 0.0, 0.12, 45)]:
        q = kin.ik_pose([x, y, zz], math.radians(pitch), 0.0, seed=np.r_[np.zeros(5), 0.5])
        if q is not None:
            q = np.asarray(q, float)
            q[5] = 0.5                                     # the jaw a little open
            out.append(q)
    return out


def test_the_fit_finds_a_camera_that_is_off(setup):
    kin, T_cfg, mesh = setup
    D_true = np.eye(4)                                     # where the camera really is: 8 mm out, 4 mm left, 1 deg
    D_true[:3, :3] = Rotation.from_euler("xyz", [0.0, 1.0, 0.5], degrees=True).as_matrix()
    D_true[:3, 3] = [0.008, 0.004, -0.003]
    T_true = D_true @ T_cfg                                # base_link frame
    qs = poses(kin)
    assert len(qs) >= 5
    samples = []
    for q in qs:
        M = gf.model_points(mesh, kin.fk(q))
        samples.append((gf.depth_points(render(M, T_true), K), M))
    one = gf.fit(samples[:1], T_cfg, rotation=False)
    # the config's camera sees the hand displaced: seen - model is roughly the camera's error at the hand
    assert one["ok"] and one["before_mm"] > 3 * one["after_mm"]
    res = gf.fit(samples, T_cfg, rotation=True)
    assert res["ok"] and res["used"] == len(qs)
    assert res["after_mm"] < 1.5 < res["before_mm"]
    D = np.asarray(res["D_base"])
    hand = np.array([0.36, 0.0, 0.08])                    # where it matters: the hand's region
    err = (D @ np.r_[hand, 1])[:3] - (D_true @ np.r_[hand, 1])[:3]
    assert np.linalg.norm(err) < 0.0015, err
    assert all(p["seen_mm"] is not None for p in res["poses"])


def test_the_correction_moves_the_cameras_frame_and_its_twin_together():
    raw = json.loads((Path(gf.__file__).parent / "config" / "robot_arm_d435.json").read_text())
    D = np.eye(4)
    D[:3, :3] = Rotation.from_euler("z", 2.0, degrees=True).as_matrix()
    D[:3, 3] = [0.01, -0.005, 0.002]
    out = gf.apply_camera(raw, D, note="test")
    for fr in ("d435_link", "d435_depth_optical_frame", "d435_color_optical_frame"):
        assert np.allclose(gf.frame_pose(out, fr), D @ gf.frame_pose(raw, fr), atol=1e-9)
    c0 = next(c for c in raw["cameras"] if c["name"] == "d435")
    c1 = next(c for c in out["cameras"] if c["name"] == "d435")
    assert np.allclose(gf._T(c1["R"], c1["pos"]), D @ gf._T(c0["R"], c0["pos"]), atol=1e-9)


def test_the_tag_cube_in_the_jaw_finds_it_too(setup):
    """The tag cube clamped in the jaw (gripcal --cube) is fitted the same way."""
    kin, T_cfg, _ = setup
    block = np.eye(4)
    block[:3, :3] = np.diag([1.0, -1.0, -1.0])
    block[:3, 3] = [-0.02, 0.0, -0.0877]                 # the tag cube's design pose on the fixed finger
    D_true = np.eye(4)
    D_true[:3, :3] = Rotation.from_euler("xyz", [0.3, -0.8, 0.4], degrees=True).as_matrix()
    D_true[:3, 3] = [-0.007, 0.003, 0.004]
    samples = []
    for q in poses(kin):
        M = gf.to_base(gf.cube_points(), kin.fk(q)["arm_gripper"] @ block)
        samples.append((gf.depth_points(render(M, D_true @ T_cfg), K), M))
    res = gf.fit(samples, T_cfg)
    assert res["ok"] and res["after_mm"] < 1.0 < res["before_mm"]
    D = np.asarray(res["D_base"])
    hand = np.array([0.36, 0.0, 0.08, 1.0])
    assert np.linalg.norm((D @ hand)[:3] - (D_true @ hand)[:3]) < 0.0015


def test_no_arm_in_view_is_said(setup):
    kin, T_cfg, mesh = setup
    q = poses(kin)[0]
    M = gf.model_points(mesh, kin.fk(q))
    P = gf.depth_points(render(M[:0], T_cfg), K)          # the floor only
    assert not gf.fit([(P, M)], T_cfg)["ok"]
