"""target_cal.py: the rigid fit, and a synthetic touch-target session with a known camera error found again.

    python -m pytest -q characterization/arm/test_target_cal.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))

import target_cal as tcal  # noqa: E402


def test_rigid():
    rng = np.random.default_rng(1)
    A = rng.normal(0, 0.1, (6, 3))
    R = Rotation.from_euler("xyz", [10, -20, 35], degrees=True).as_matrix()
    B = A @ R.T + [0.1, -0.2, 0.05]
    M = tcal.rigid(A, B)
    assert np.allclose(M[:3, :3], R, atol=1e-9) and np.allclose(M[:3, 3], [0.1, -0.2, 0.05], atol=1e-9)


def test_a_session_finds_the_camera():
    assert tcal.selftest() == 0


def test_the_target_from_its_tags():
    """The target's three flat tags (one plane) give its pose from the colour as the cube's do."""
    import tagcal_depth as td
    from omni_calib.geometry import Camera, T
    from omni_calib.targets import tag_corners
    tgt = tcal.load_target()
    cam = Camera(910.0, 910.0, 640.0, 360.0, (0.08, -0.19, 0.0, 0.0, 0.0), 1280, 720)
    # the camera 30 deg down, 0.3 m from the target: the target 0.25 m ahead, its x away from the camera
    R = (Rotation.from_euler("x", -120, degrees=True).as_matrix()
         @ Rotation.from_euler("z", -90, degrees=True).as_matrix())
    Tt = T(R, np.array([0.01, 0.03, 0.30]))
    seen = {}
    for i, (Ttt, size) in tgt["tags"].items():
        M = Tt @ Ttt
        c = tag_corners(size) @ M[:3, :3].T + M[:3, 3]
        assert M[:3, 2] @ M[:3, 3] < 0                     # faces the camera
        seen[i] = cam.project(c) + np.random.default_rng(i).normal(0, 0.2, (4, 2))
    got, px = td.cube_in_colour(cam, seen, tgt["tags"])
    assert px < 0.5
    assert np.linalg.norm(got[:3, 3] - Tt[:3, 3]) < 0.001
    assert np.degrees(np.arccos((np.trace(got[:3, :3].T @ Tt[:3, :3]) - 1) / 2)) < 0.3
