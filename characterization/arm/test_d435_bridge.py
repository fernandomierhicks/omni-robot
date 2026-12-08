"""d435_bridge.py without a camera: the robot config's mount and the floor fit that checks the pen's surface height.

    C:\\Users\\ferna\\.venvs\\realsense\\Scripts\\python.exe -m pytest -q test_d435_bridge.py   (or the sim venv)
"""

from __future__ import annotations

import math

import numpy as np
import pytest

import d435_bridge as br


def _floor_depth(h: float, tilt_deg: float, roll_deg: float = 0.0, W=640, H=480, f=380.0):
    """Depth (mm) of a level floor h under a camera pitched tilt down and rolled roll (optical frame: x right, y down,
    z ahead), and its intrinsics."""
    meta = dict(fx=f, fy=f, cx=W / 2, cy=H / 2)
    v, u = np.mgrid[0:H, 0:W]
    rays = np.stack([(u - W / 2) / f, (v - H / 2) / f, np.ones((H, W))], -1)
    th, ro = math.radians(tilt_deg), math.radians(roll_deg)
    up = np.array([math.sin(ro) * math.cos(th), -math.cos(ro) * math.cos(th), -math.sin(th)])   # world up, optical
    down = rays @ -up
    z = np.where(down > 1e-6, h / np.maximum(down, 1e-6), 0.0)
    z[(z > 4.0)] = 0.0
    return (z * 1000).astype(np.uint16), meta


def test_the_configs_mount_is_the_robots():
    h, tilt = br.expected_mount()
    assert h == pytest.approx(0.18885, abs=1e-4) and tilt == pytest.approx(30.0, abs=0.1)


@pytest.mark.parametrize("h,tilt,roll", [(0.18885, 30.0, 0.0), (0.169, 30.0, 0.0), (0.20, 34.0, 2.0)])
def test_the_floor_fit_reads_the_cameras_height_and_tilt(h, tilt, roll):
    z, meta = _floor_depth(h, tilt, roll)
    fh, ft, fr, share = br.floor_fit(z, meta)
    assert fh == pytest.approx(h, abs=0.002) and ft == pytest.approx(tilt, abs=0.3)
    assert fr == pytest.approx(roll, abs=0.3) and share > 0.9


def test_no_floor_no_fit():
    assert br.floor_fit(np.zeros((480, 640), np.uint16), dict(fx=380.0, fy=380.0, cx=320.0, cy=240.0)) is None
