"""omni_slam.doors on ray-cast scans of a doorway: the leaf's opening found from either side, a door out of sight stays
unknown, and a belief follows a door that was opened."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from omni_slam.doors import Door, DoorTracker, doors_from_places, observe, scan_points  # noqa: E402

DOOR = Door("test", hinge=np.array([0.0, 0.0]), shut=np.array([0.8, 0.0]), open=np.array([0.0, 0.8]), width=0.8)


def segments(f):
    """A wall along y = 0 with the doorway x 0..0.8, a far wall y = 3 and y = -3, the leaf open f."""
    a = DOOR.leaf_angle(f)
    return [((-12, 0), (0, 0)), ((0.8, 0), (12, 0)), ((-12, 3), (12, 3)), ((-12, -3), (12, -3)),
            ((0, 0), (0.8 * math.cos(a), 0.8 * math.sin(a)))]


def cast(origin, segs, n=720, rmax=12.0):
    o = np.asarray(origin, float)
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    r = np.full(n, np.inf)
    d = np.stack([np.cos(ang), np.sin(ang)], 1)
    for a, b in segs:
        a, b = np.asarray(a, float), np.asarray(b, float)
        e = b - a
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        ok = np.abs(den) > 1e-12
        w = a - o
        s = (w[0] * e[1] - w[1] * e[0]) / np.where(ok, den, 1)
        u = (w[0] * d[:, 1] - w[1] * d[:, 0]) / np.where(ok, den, 1)
        hit = ok & (s > 0) & (u >= 0) & (u <= 1)
        r = np.where(hit & (s < r), s, r)
    r[r > rmax] = np.inf
    return ang, r


def tracked(f, origin, scans=3):
    trk = DoorTracker([DOOR])
    ang, r = cast(origin, segments(f))
    o, ends = scan_points((origin[0], origin[1], 0.0), (0, 0, 0), r, ang[0], ang[1] - ang[0])
    for k in range(scans):
        trk.update(o, ends, float(k))
    return trk.states()["test"]


@pytest.mark.parametrize("origin", [(0.4, -1.5), (1.5, 1.6), (-1.2, -1.0)])
@pytest.mark.parametrize("f,want", [(0.0, "shut"), (0.4, "ajar"), (1.0, "open")])
def test_state_from_either_side(f, want, origin):
    s = tracked(f, origin)
    assert s["state"] == want, s
    assert s["confidence"] > 0.6
    if want == "ajar":
        assert abs(s["open"] - f) <= 0.15


def test_out_of_sight_is_unknown():
    # behind the wall, 6 m off along it: no beam looks into the swing
    s = tracked(0.0, (6.0, -2.5))
    assert s["state"] in ("unknown", "shut")
    far = observe(DOOR, (30.0, 0.0), np.array([[31.0, 0.0]]))
    assert far is None


def test_belief_follows_a_change():
    trk = DoorTracker([DOOR])
    for f, t0 in ((0.0, 0.0), (1.0, 100.0)):
        ang, r = cast((0.4, -1.5), segments(f))
        o, ends = scan_points((0.4, -1.5, 0.0), (0, 0, 0), r, ang[0], ang[1] - ang[0])
        for k in range(6):
            trk.update(o, ends, t0 + k)
    assert trk.states()["test"]["state"] == "open"


def test_places_roundtrip():
    d = doors_from_places({"doors": {"a": dict(hinge=[0, 0], shut=[0.8, 0], open=[0, 0.8], width=0.8,
                                               rooms=["hall", "bedroom 1"])}, "places": {}})
    assert d[0].name == "a" and d[0].rooms == ("hall", "bedroom 1")
    assert doors_from_places({}) == []
