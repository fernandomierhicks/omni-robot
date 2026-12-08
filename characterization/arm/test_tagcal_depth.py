"""tagcal_depth.py: the cube's pose from its tags' corners, and the depth's shift and scale from its faces.

    python -m pytest -q characterization/arm/test_tagcal_depth.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))

import tagcal as tc  # noqa: E402
import tagcal_depth as td  # noqa: E402
from omni_calib.geometry import Camera, T  # noqa: E402
from omni_calib.targets import tag_corners  # noqa: E402


def test_the_cube_from_its_tags():
    cam = Camera(910.0, 910.0, 640.0, 360.0, (0.08, -0.19, 0.0, 0.0, 0.0), 1280, 720)
    _, tags = tc.load_cube()
    Tb = T(Rotation.from_euler("xyz", [20, -35, 10], degrees=True).as_matrix(), np.array([0.02, 0.01, 0.22]))
    seen = {}
    for i, (Tbt, size) in tags.items():
        M = Tb @ Tbt
        c = tag_corners(size) @ M[:3, :3].T + M[:3, 3]
        if M[:3, :3][:, 2] @ (M[:3, 3] / np.linalg.norm(M[:3, 3])) < -0.2:     # faces the camera
            seen[i] = cam.project(c) + np.random.default_rng(i).normal(0, 0.2, (4, 2))
    assert len(seen) >= 2
    got, px = td.cube_in_colour(cam, seen, tags)
    assert px < 0.5
    assert np.linalg.norm(got[:3, 3] - Tb[:3, 3]) < 0.0007


def test_the_depth_shift_and_scale():
    assert td.selftest() == 0
