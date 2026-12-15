"""The Arm page's view (arm_view.py): the scene's points and objects, and the annotated picture, on the synthetic
scenes of test_color_vision.py.

    python -m pytest -q ros/src/omni_arm/test
"""

from __future__ import annotations

import base64
import math

import numpy as np
import pytest

from test_color_vision import K, RED, box, found, scene

from omni_arm import arm_view as av
from omni_arm import floor_vision as fv
from omni_arm.kinematics import ArmKinematics
from omni_arm.pick import TidyTask


@pytest.fixture(scope="module")
def T():
    return TidyTask(ArmKinematics()).T_base_cam


def test_the_scene_is_the_depth_on_a_grid_with_the_floor_marked_and_the_object_boxed(T):
    z, rgb = scene(T, boxes=[box(0.60, 0.0, 0.05, 0.05, 0.04, RED)])
    res, _ = found(T, z, rgb, "red", "any")
    assert res["candidates"] and "yaw_deg" in res["candidates"][0]
    frame = fv.DepthFrame(0.0, z, K, T)
    s = av.scene(frame, rgb, res, (0.0, 0.0, 0.0), 1.0, max_points=7000, use_jpeg=False)
    assert s["fmt"] == 2 and s["rows"] * s["cols"] <= 7000 and s["stride"] > 1
    pts, flags, col = av.decode(s)
    assert len(pts) == len(flags) == len(col) == s["rows"] * s["cols"]
    valid, floor = (flags & 1) > 0, (flags & 2) > 0
    assert floor.sum() > 0.5 * valid.sum()                           # mostly floor
    assert np.all(np.abs(pts[floor, 2]) < 0.01)
    top = valid & (pts[:, 2] > 0.03)                                  # the box's top, red, where it stands
    assert top.sum() > 3 and np.allclose(np.median(pts[top, :2], axis=0), [0.60, 0.0], atol=0.02)
    assert np.all(col[top][:, 0] > 150)
    # a pixel maps to its grid point: the box's centre pixel is one of the top's points
    o = s["objects"][0]
    assert o["id"] == res["candidates"][0]["id"] and o["size_mm"][2] == pytest.approx(40, abs=6)
    u = (o["px"][0] + o["px"][2]) / 2
    v = (o["px"][1] + o["px"][3]) / 2
    k = int(round(v / s["stride"])) * s["cols"] + int(round(u / s["stride"]))
    assert math.hypot(pts[k, 0] - 0.60, pts[k, 1]) < 0.04


def test_the_scene_whole_with_its_colour_as_a_jpeg(T):
    """Dec 8: the whole grid (stride 1) and the colour as a JPEG of the same view; the depth to the millimetre."""
    z, rgb = scene(T, boxes=[box(0.60, 0.0, 0.05, 0.05, 0.04, RED)])
    frame = fv.DepthFrame(0.0, z, K, T)
    s = av.scene(frame, rgb, None, (0.0, 0.0, 0.0), 1.0, max_points=z.size)
    assert s["stride"] == 1 and (s["rows"], s["cols"]) == z.shape
    if "jpeg" in s:                                                   # an encoder here (simplejpeg, cv2 or Pillow)
        assert base64.b64decode(s["jpeg"])[:2] == bytes([0xFF, 0xD8]) and (s["jpeg_h"], s["jpeg_w"]) == rgb.shape[:2]
    pts, flags, _ = av.decode(s)
    ok = np.isfinite(z) & (z > 0.05) & (z < 3.0)
    zz = np.frombuffer(base64.b64decode(s["depth"]), "<u2").reshape(z.shape)
    assert np.all(np.abs(zz[ok] / 1000.0 - z[ok]) <= 0.0006)
    assert ((flags & 2) > 0).sum() > 0.5 * ((flags & 1) > 0).sum()


def test_objects_follow_the_base_and_leave_the_view(T):
    z, rgb = scene(T, boxes=[box(0.60, 0.0, 0.05, 0.05, 0.04, RED)])
    res, _ = found(T, z, rgb, "red", "any")
    frame = fv.DepthFrame(0.0, z, K, T)
    here = av.objects(res, (0.0, 0.0, 0.0), frame)[0]
    moved = av.objects(res, (0.2, 0.0, 0.0), frame)[0]                # the base 20 cm forward: the object 20 cm nearer
    assert moved["x"] == pytest.approx(here["x"] - 0.2, abs=1e-6)
    turned = av.objects(res, (0.0, 0.0, math.pi), frame)[0]           # turned round: behind, out of the picture
    assert turned["x"] < 0 and turned["px"] is None


def test_the_view_tints_the_floor_boxes_the_objects_and_marks_the_target(T):
    z, rgb = scene(T, boxes=[box(0.60, 0.0, 0.05, 0.05, 0.04, RED)])
    res, _ = found(T, z, rgb, "red", "any")
    frame = fv.DepthFrame(0.0, z, K, T)
    oid = res["candidates"][0]["id"]
    task = dict(state="HOVER", mode="tidy", target=dict(id=oid, x=0.60, y=0.0))
    img = av.view_image(frame, rgb, res, (0.0, 0.0, 0.0), "color", tool=(0.35, 0.0, 0.15), task=task)
    assert img.shape == rgb.shape
    magenta = np.all(img == (255, 0, 255), axis=-1)
    assert magenta.sum() > 50                                         # the target's box and cross
    H, W = z.shape
    floor_px = img[H - 5, W // 2].astype(int)                         # a floor pixel near the robot: tinted green
    assert floor_px[0] < rgb[H - 5, W // 2, 0] - 40                   # (the wood's red pulled toward green)
    dep = av.view_image(frame, rgb, res, (0.0, 0.0, 0.0), "depth")
    assert dep.shape == rgb.shape and not np.array_equal(dep, img)
