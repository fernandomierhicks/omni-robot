"""omni_perception.objects (design.md 4.16): decode, merge, filters, places, tracks. ROS-free, no model files.
    python -m pytest -q ros/src/omni_perception/test/test_objects.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_perception import objects as ob  # noqa: E402
from omni_perception.people_vision import Camera  # noqa: E402

NAMES = ["Person", "Man", "Footwear", "Table", "Chair"]


def v8_output(boxes, n_anchor=50):
    """A synthetic Ultralytics output (4 + classes, anchors): boxes = [(cx, cy, w, h, {class: score})] in input px."""
    out = np.zeros((4 + len(NAMES), n_anchor), np.float32)
    for i, (cx, cy, w, h, sc) in enumerate(boxes):
        out[:4, i] = (cx, cy, w, h)
        for c, s in sc.items():
            out[4 + NAMES.index(c), i] = s
    return out[None]


def test_decode_v8_maps_back_through_the_letterbox_and_folds_a_twin_label():
    # a 640 x 320 frame letterboxed into 640: scale 1, padded 160 px top and bottom
    out = v8_output([(320, 320, 100, 200, {"Person": 0.9, "Man": 0.6}),
                     (322, 321, 98, 198, {"Man": 0.8}),                   # the same box as "Man": NMS folds it in
                     (100, 200, 40, 20, {"Footwear": 0.5})])
    dets = ob.decode_v8(out, 1.0, (0, 160), NAMES, min_score=0.3, nms_iou=0.5)
    assert [d.label for d in dets] == ["Person", "Footwear"]
    p = dets[0]
    assert (p.x0, p.y0, p.x1, p.y1) == pytest.approx((270, 60, 370, 260))
    assert "Man" in p.alts
    assert dets[1].score == pytest.approx(0.5)


def test_merge_takes_coco_into_open_images_words_and_keeps_the_better_box():
    a = [ob.Det(10, 10, 110, 210, 0.6, "person")]                        # COCO
    b = [ob.Det(12, 11, 108, 208, 0.4, "Man", ("Person",)), ob.Det(300, 300, 340, 320, 0.5, "Footwear")]
    m = ob.merge([a, b], 0.5)
    assert [d.label for d in m] == ["Person", "Footwear"]
    assert "Man" in m[0].alts


def test_filters_allow_matches_alts_ignore_matches_the_label():
    d = ob.Det(0, 0, 10, 10, 0.5, "Man", ("Person",))
    assert ob.keep(d, ob.norm_labels("person"), frozenset())
    assert not ob.keep(d, ob.norm_labels("chair, table"), frozenset())
    assert not ob.keep(ob.Det(0, 0, 1, 1, 0.9, "Human face"), frozenset(), ob.norm_labels(ob.IGNORE))
    assert ob.keep(ob.Det(0, 0, 1, 1, 0.9, "Person", ("Clothing",)), frozenset(), ob.norm_labels(ob.IGNORE))


def forward_cam(z=0.2, pitch_deg=0.0, w=640, h=480, f=500.0):
    """a camera at (0.1, 0, z) in the base frame looking along +x, pitched down by pitch_deg"""
    p = math.radians(pitch_deg)
    # optical axes in the base frame: x_o = -y_b; z_o = forward (pitched down); y_o = z_o x x_o
    zo = np.array([math.cos(p), 0.0, -math.sin(p)])
    xo = np.array([0.0, -1.0, 0.0])
    yo = np.cross(zo, xo)
    T = np.eye(4)
    T[:3, :3] = np.stack([xo, yo, zo], 1)
    T[:3, 3] = (0.1, 0.0, z)
    return Camera((f, f, w / 2, h / 2), w, h, T)


def test_place_floor_finds_the_foot_point():
    cam = forward_cam(z=0.2, pitch_deg=10.0)
    # a thing whose bottom middle sits on the floor 2 m ahead (x 2.1 in the base frame)
    uv = cam.project((2.1, 0.0, 0.0))
    d = ob.Det(uv[0] - 20, uv[1] - 60, uv[0] + 20, uv[1], 0.8, "Chair")
    xyz, size, sigma = ob.place_floor(cam, d)
    assert xyz[0] - size[1] / 2 == pytest.approx(2.1, abs=0.02) and abs(xyz[1]) < 0.01     # its near edge there
    assert size[0] == pytest.approx(40 / 500 * math.hypot(2.0, 0.2), rel=0.05)
    assert 0.0 < sigma < 0.5
    cut = ob.Det(uv[0] - 20, 400, uv[0] + 20, 479.5, 0.8, "Chair")          # its bottom off the frame
    assert ob.place_floor(cam, cut) is None


def test_place_scan_ranges_a_person_boxed_to_the_hips_with_the_lidar():
    cam = forward_cam(z=0.15, pitch_deg=-20.0)                      # 20 degrees up, under the lidar (the IMX662)
    # a person 2 m ahead, 0.3 m left: boxed from the head (1.7 m) to the hips (0.9 m), all above the horizon
    top, hip = cam.project((2.1, 0.3, 1.7)), cam.project((2.1, 0.3, 0.9))
    d = ob.Det(top[0] - 40, top[1], top[0] + 40, hip[1], 0.5, "Person")
    assert ob.place_floor(cam, d) is None
    # the lidar (at the base's origin, yaw 0): the legs 2.0 m ahead, a wall 4 m ahead, a chair off to the right
    ang = np.radians(np.arange(-180, 180, 0.5))
    rng = np.full(len(ang), np.inf)
    rng[np.abs(np.cos(ang)) > 0.3] = 4.0 / np.abs(np.cos(ang[np.abs(np.cos(ang)) > 0.3]))
    legs = np.array([[2.1, 0.25], [2.1, 0.35], [2.12, 0.27], [2.12, 0.33]])
    for x, y in legs:
        i = int(np.argmin(np.abs(ang - math.atan2(y, x))))
        rng[i] = math.hypot(x, y)
    pts = ob.scan_points(rng, ang[0], math.radians(0.5))
    pts = np.vstack([pts, legs, [[1.0, -0.8]]])
    xyz, size, sigma = ob.place_scan(cam, d, pts)
    assert xyz[0] == pytest.approx(2.1 + 0.15, abs=0.1) and xyz[1] == pytest.approx(0.3, abs=0.08)
    assert size[2] == pytest.approx(1.7, abs=0.15) and sigma < 0.1
    got = ob.place(cam, ob.Det(d.x0, d.y0, d.x1, d.y1, 0.5, "Person"), scan=pts)
    assert got.how == "scan" and got.xyz == pytest.approx(xyz)
    # nothing in the scan between the box's sides: no place
    assert ob.place_scan(cam, d, np.array([[1.0, -0.8], [4.0, -2.0]])) is None


def test_place_depth_takes_the_thing_not_the_floor_or_the_wall_behind():
    cam = forward_cam(z=0.2, pitch_deg=30.0, w=480, h=270, f=300.0)
    # a depth image of a floor at z 0 and a wall at x 3.0, with a 10 cm cube at x 0.8 (its near face at 0.75)
    H, W = 270, 480
    depth = np.zeros((H, W), np.uint16)
    fx, fy, cx, cy = cam.K
    R, t = cam.T[:3, :3], cam.T[:3, 3]
    for v in range(H):
        for u in range(W):
            d = R @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
            best = math.inf
            if d[2] < -1e-6:
                best = min(best, -t[2] / d[2])                                   # the floor
            if d[0] > 1e-6:
                s = (3.0 - t[0]) / d[0]
                best = min(best, s)                                              # the wall
            # the cube: x 0.75..0.85, y -0.05..0.05, z 0..0.1 (slab test)
            lo, hi = np.array([0.75, -0.05, 0.0]), np.array([0.85, 0.05, 0.1])
            with np.errstate(divide="ignore", invalid="ignore"):
                t1, t2 = (lo - t) / d, (hi - t) / d
            tn, tf = np.nanmax(np.minimum(t1, t2)), np.nanmin(np.maximum(t1, t2))
            if tf >= max(tn, 0):
                best = min(best, tn)
            if math.isfinite(best):
                depth[v, u] = int(best * 1000)       # d has optical z 1: the ray's parameter is the optical depth
    # the cube's box in the image
    pts = [cam.project((x, y, z)) for x in (0.75, 0.85) for y in (-0.05, 0.05) for z in (0.0, 0.1)]
    us, vs = [p[0] for p in pts], [p[1] for p in pts]
    d = ob.Det(min(us), min(vs), max(us), max(vs), 0.7, "Toy")
    xyz, size, sigma = ob.place_depth(cam, d, depth)
    assert xyz[0] == pytest.approx(0.8, abs=0.05) and abs(xyz[1]) < 0.03
    assert size[2] < 0.2 and max(size[0], size[1]) < 0.2
    assert ob.kind_of(["Toy"], xyz, size) == "small"


def test_tracker_keeps_an_id_drops_a_missing_thing_in_view_remembers_one_out_of_view():
    cam = forward_cam(z=0.5, pitch_deg=10.0)
    tr = ob.ObjectTracker(miss_frames=3, memory_s=30.0)

    def det(x, y, label="Chair"):
        return ob.Det(0, 0, 10, 10, 0.8, label, (), xyz=(x, y, 0.4), size=(0.5, 0.5, 0.8), how="depth", sigma=0.05)

    pose = (0.0, 0.0, 0.0)
    for k in range(3):
        tr.update(float(k), [det(2.0 + 0.02 * k, 0.0), det(2.0, 1.0, "Table")], pose, cam)
    ids = {t.label: t.id for t in tr.tracks}
    assert set(ids) == {"Chair", "Table"} and len(tr.tracks) == 2
    rep = tr.report(3.0, pose)
    assert {r["label"] for r in rep} == {"Chair", "Table"}
    # the chair stays seen; the table (in view at 2 m) is missed three frames in a row: gone
    for k in range(3, 6):
        tr.update(float(k), [det(2.0, 0.0)], pose, cam)
    assert [t.label for t in tr.tracks] == ["Chair"] and tr.tracks[0].id == ids["Chair"]
    # turn away: the chair is out of view and remembered
    for k in range(6, 12):
        tr.update(float(k), [], (0.0, 0.0, math.pi), cam)
    assert [t.label for t in tr.tracks] == ["Chair"]
