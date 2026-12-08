"""d435_optics.py on synthetic frames (no camera): the board rendered through a known camera; intrinsics recovers it,
depthcheck finds a planted depth bias. The realsense venv (OpenCV with ChArUco):

    C:/Users/ferna/.venvs/realsense/Scripts/python.exe -m pytest -q test_d435_optics.py
"""
from __future__ import annotations

import math

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
import d435_optics as O  # noqa: E402

W, H = 1280, 720
K_TRUE = np.array([[915.0, 0, 646.0], [0, 912.0, 355.0], [0, 0, 1]])
INFO = dict(w=W, h=H, fx=910.0, fy=910.0, cx=640.0, cy=360.0, model="distortion.inverse_brown_conrady",
            coeffs=[0, 0, 0, 0, 0], depth_to_color=dict(R=np.eye(3).ravel().tolist(), t=[0.015, 0.0, 0.0]),
            depth=dict(w=640, h=480, fx=385.0, fy=385.0, cx=320.0, cy=240.0, model="distortion.brown_conrady",
                       coeffs=[0, 0, 0, 0, 0]))
PX = 80                                                     # board render: px per square


def _board_img():
    return O.board().generateImage((O.SX * PX, O.SY * PX), marginSize=0, borderBits=1)


def render(rvec, tvec, K=K_TRUE):
    """The board (its frame: x across, y down, z into it, origin at the top-left corner) seen by K at pose rvec,
    tvec: rgb, white around."""
    img = _board_img()
    s = O.SQUARE_MM / 1000 / PX                              # m per board pixel
    R = cv2.Rodrigues(np.asarray(rvec, float))[0]
    Hm = K @ np.c_[R[:, 0] * s, R[:, 1] * s, np.asarray(tvec, float)]
    out = cv2.warpPerspective(img, Hm, (W, H), flags=cv2.INTER_AREA, borderValue=255)
    out = cv2.GaussianBlur(out, (3, 3), 0.6)
    return np.repeat(out[:, :, None], 3, 2)


def views(n=30, seed=0):
    rng = np.random.default_rng(seed)
    out = []
    while len(out) < n:
        rv = np.radians(rng.uniform(-35, 35, 3)) * [1, 1, 0.3]
        z = rng.uniform(0.35, 0.6)
        R = cv2.Rodrigues(rv)[0]
        c = np.array([O.SX, O.SY, 0]) * O.SQUARE_MM / 2000        # the board's centre
        u, v = rng.uniform(0.25, 0.75) * W, rng.uniform(0.25, 0.75) * H
        ray = np.linalg.inv(K_TRUE) @ [u, v, 1]
        t = ray * z - R @ c
        out.append((rv, t))
    return out


def test_board_pdf(tmp_path, monkeypatch):
    monkeypatch.setattr(O, "HERE", tmp_path)
    p = O.make_pdf()
    assert p.exists() and p.stat().st_size > 1000


def test_intrinsics_recovers_the_lens(tmp_path, monkeypatch):
    monkeypatch.setattr(O, "OUT", tmp_path)
    monkeypatch.setattr(O, "MEASURED", tmp_path / "m.json")
    frames = [render(rv, t) for rv, t in views(30)]
    seq = iter([f for f in frames for _ in range(2)])          # each view twice: still

    def snap(k=1, depth=False, timeout=5.0):
        return INFO, [next(seq)], [None]
    monkeypatch.setattr(O, "snapshot", snap)
    try:
        out = O.intrinsics(15, O.SQUARE_MM, write=True, preview=False)    # some views repeat a place: 15 of 30
    except StopIteration:
        pytest.fail("fewer views were taken than rendered")
    assert out["views"] >= 12
    assert abs(out["fx"] - 915) < 3 and abs(out["fy"] - 912) < 3
    assert abs(out["cx"] - 646) < 3 and abs(out["cy"] - 355) < 3
    assert out["rms_px"] < 0.5
    assert out["vs_factory_sigmas"] > 3                       # 5 px off in fx, 6 / 5 px in the centre: noticed
    assert (tmp_path / "m.json").exists()


def test_depthcheck_finds_a_bias(tmp_path, monkeypatch):
    monkeypatch.setattr(O, "OUT", tmp_path)
    monkeypatch.setattr(O, "MEASURED", tmp_path / "none.json")
    info = dict(INFO, fx=915.0, fy=912.0, cx=646.0, cy=355.0)  # the factory right here: only the depth is off
    # the board on the plate as a camera looking down sees it: tilted 50 deg away, its centre 0.45 m out
    rv = np.array([math.radians(50), 0.0, 0.0])
    R = cv2.Rodrigues(rv)[0]
    c = np.array([O.SX, O.SY, 0]) * O.SQUARE_MM / 2000
    t = np.array([0.0, 0.05, 0.45]) - R @ c
    rgb = render(rv, t)
    # depth: the board's plane in the depth frame (p_c = p_d + t_dc), read 1% long
    Kd = np.array([[385.0, 0, 320], [0, 385.0, 240], [0, 0, 1]])
    n_c, d_c = R[:, 2], R[:, 2] @ t
    tdc = np.array(INFO["depth_to_color"]["t"])
    d_d = d_c - n_c @ tdc
    v, u = np.mgrid[0:480, 0:640]
    rays = np.stack([(u - 320) / 385.0, (v - 240) / 385.0, np.ones_like(u, float)], -1)
    z = d_d / (rays @ n_c)
    z[(z < 0) | (z > 3)] = 0
    zmm = np.clip(1000 * z * 1.01, 0, 65535).astype(np.uint16)

    def snap(k=1, depth=False, timeout=5.0):
        return info, [rgb] * k, [zmm] * k
    monkeypatch.setattr(O, "snapshot", snap)
    out = O.depthcheck(O.SQUARE_MM, k=3)
    assert abs(out["bias_pct_of_range"]["mean"] - 1.0) < 0.25
    assert abs(out["depth_vs_colour_fit"]["scale"] - 1.01) < 0.01 or abs(out["bias_mm"]["mean"]) > 2
