"""omni_vio.view (the VIO page's annotations; ROS-free, OpenCV): epipolar distance, triangulation, projection, the
KLT tracks and the stereo checks on a synthetic textured plane.
    python -m pytest -q ros/src/omni_vio/test/test_view.py
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_vio.frames import transform  # noqa: E402
from omni_vio.view import Cam, StereoView, ViewConfig, epipolar_px, triangulate_z  # noqa: E402


def rows(flat, n):
    """A flat overlay array as rows of n."""
    return [flat[i:i + n] for i in range(0, len(flat), n)]

cv2 = pytest.importorskip("cv2")

F, W, H, B = 400.0, 640, 400, 0.13         # focal px, image size, baseline m (the sim's pair: 130 mm)
K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1]])
T_R_L = transform((-B, 0.0, 0.0), (0, 0, 0, 1))      # a rectified pair: the right camera B to the left's right


def cam():
    return Cam(K.copy(), np.zeros(5), (W, H))


def texture(seed=1, w=W + 200, h=H):
    rng = np.random.default_rng(seed)
    a = rng.integers(0, 255, (h // 8, w // 8), dtype=np.uint8)
    return cv2.GaussianBlur(cv2.resize(a, (w, h), interpolation=cv2.INTER_NEAREST), (3, 3), 0)


def test_the_epipolar_distance_and_the_depth_of_a_rectified_pair():
    z = 2.0
    xl = np.array([[0.1, 0.05], [-0.2, -0.1]])
    xr = xl - np.array([B / z, 0.0])               # same row, shifted by the disparity
    assert np.allclose(epipolar_px(xl, xr, T_R_L, F), 0.0, atol=1e-9)
    assert np.allclose(triangulate_z(xl, xr, T_R_L), z)
    off = xr + np.array([0.0, 3.0 / F])            # 3 px off its row: 3 px off the epipolar line
    assert np.allclose(epipolar_px(xl, off, T_R_L, F), 3.0, atol=1e-6)


def test_projection_keeps_what_is_in_front_and_in_the_image():
    uv, z = cam().project(np.array([[0.0, 0.0, 2.0], [0.5, 0.25, 2.0], [0, 0, -1.0], [10.0, 0, 1.0]]))
    assert np.allclose(uv, [[W / 2, H / 2], [W / 2 + 100, H / 2 + 50]]) and np.allclose(z, [2.0, 2.0])


def test_tracks_follow_the_image_and_stereo_finds_the_plane_at_its_depth():
    tex = texture()
    d = 26                                          # px of disparity: a plane at F B / d = 2.0 m
    left = tex[:, 100:100 + W]
    right = tex[:, 100 + d:100 + d + W]             # the right camera sees the plane shifted left by d
    v = StereoView(ViewConfig(), cam(), cam(), T_R_L)
    o1 = v.frame(left, right)
    tr1, st1 = rows(o1["tracks"], 4), rows(o1["stereo"], 4)
    assert len(tr1) > 50 and len(st1) == len(tr1) and o1["corners_l"] and o1["corners_r"]
    ok = [s for s in st1 if s[2] == 0]
    assert len(ok) > 0.75 * len(st1)                   # the rest: within d px of the left edge, not in the right image
    assert np.median([s[3] for s in ok]) / 100 == pytest.approx(F * B / d, rel=0.03)
    ids1 = {t[0]: (t[1] / 10, t[2] / 10) for t in tr1}
    # the next frame: the image moved 4 px left (the robot turned); the tracks keep their ids and move with it
    o2 = v.frame(tex[:, 104:104 + W], tex[:, 104 + d:104 + d + W])
    tr2 = rows(o2["tracks"], 4)
    moved = [(ids1[t[0]][0] - t[1] / 10) for t in tr2 if t[0] in ids1]
    assert len(moved) > 0.7 * len(ids1) and np.median(moved) == pytest.approx(4.0, abs=0.2)
    assert all(t[3] == 1 for t in tr2 if t[0] in ids1)
    assert sum(map(sum, o2["grid"])) == len(tr2)


def test_a_miscalibrated_pair_shows_as_epipolar_rejections():
    tex = texture(2)
    left, right = tex[:, 100:100 + W], np.roll(tex[:, 74:74 + W], 6, axis=0)    # the right image 6 px low
    o = StereoView(ViewConfig(), cam(), cam(), T_R_L).frame(left, right)
    n = o["stereo_n"]
    m = len(o["stereo"]) // 4
    assert n["epipolar"] > 0.7 * m and n["ok"] < 0.2 * m


def test_vios_points_project_into_both_cameras():
    v = StereoView(ViewConfig(), cam(), cam(), T_R_L)
    X = np.array([[0.0, 0.0, 2.0], [0.4, -0.2, 4.0]])        # VIO's global frame = the left camera here
    o = v.frame(texture()[:, :W], None, np.eye(4), {"slam": X, "msckf": np.zeros((0, 3))})
    assert o["vio"]["slam"]["l"][:3] == [W * 5, H * 5, 200]
    assert o["vio"]["slam"]["r"][0] / 10 == pytest.approx(W / 2 - F * B / 2.0, abs=0.1)
    assert o["vio"]["msckf"] == {"l": [], "r": []} and "stereo" not in o
