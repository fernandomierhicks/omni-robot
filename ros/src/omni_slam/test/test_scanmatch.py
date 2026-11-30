"""omni_slam.scanmatch on a made-up L-shaped flat: a ray-cast scan is explained at its pose and not 0.6 m off, a moved
chair shows as points in free space, and the global search puts a scan back where it was taken."""

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from omni_slam.scanmatch import MapField, explain, relocalize  # noqa: E402

RES = 0.05


def flat():
    """An 8 x 6 m flat: two rooms joined by a 0.9 m door, a box in one, walls 0.1 m (True = occupied)."""
    occ = np.zeros((int(6 / RES), int(8 / RES)), bool)
    occ[:2, :] = occ[-2:, :] = occ[:, :2] = occ[:, -2:] = True
    occ[:, 80:82] = True                       # the wall between the rooms at x 4.0
    occ[40:58, 80:82] = False                  # its door, y 2.0-2.9
    occ[80:96, 20:50] = True                   # a cupboard in the west room
    occ[20:28, 120:124] = True                 # a post in the east room
    return MapField(occ, RES, 0.0, 0.0)


def cast(f, pose, extra=None, n=360, rmax=8.0):
    x, y, yaw = pose
    occ = f.occ.copy()
    if extra is not None:
        occ |= extra
    out = []
    for a in yaw + np.linspace(-math.pi, math.pi, n, endpoint=False):
        for r in np.arange(0.1, rmax, 0.01):
            j, i = int((x + r * math.cos(a)) / RES), int((y + r * math.sin(a)) / RES)
            if not (0 <= i < occ.shape[0] and 0 <= j < occ.shape[1]):
                break
            if occ[i, j]:
                out.append((r * math.cos(a - yaw), r * math.sin(a - yaw)))
                break
    return np.array(out)


def test_explained_at_pose_not_off_it():
    f = flat()
    pose = (2.0, 2.5, 0.4)
    pts = cast(f, pose)
    good = explain(f, pose, pts)
    off = explain(f, (pose[0] + 0.6, pose[1], pose[2]), pts)
    assert good.explained > 0.95 and good.in_free < 0.02
    assert off.explained < 0.7


def test_a_new_chair_is_in_free_space():
    f = flat()
    chair = np.zeros_like(f.occ)
    chair[60:70, 60:70] = True                 # 0.5 m square at (3.0-3.5, 3.0-3.5)
    pts = cast(f, (2.0, 2.5, 0.0), extra=chair)
    e = explain(f, (2.0, 2.5, 0.0), pts)
    assert e.in_free > 0.05 and e.explained > 0.6
    # ignoring the chair's disc gives back the clean score
    e2 = explain(f, (2.0, 2.5, 0.0), pts, ignore=((3.25, 3.25, 0.6),))
    assert e2.explained > 0.95


def test_relocalize_finds_the_pose():
    f = flat()
    for pose in ((1.5, 1.5, 1.0), (6.0, 4.0, -2.0)):
        fx = relocalize(f, cast(f, pose))
        assert fx is not None
        assert math.hypot(fx.pose[0] - pose[0], fx.pose[1] - pose[1]) < 0.05
        assert abs(math.remainder(fx.pose[2] - pose[2], 2 * math.pi)) < math.radians(2)
        assert fx.explained > 0.9 and fx.score > fx.runner_score
