"""What the arm sees, for the Arm page (Dec 7): ROS-free, arm_brain calls it on request.

scene(): the depth camera's picture as points in base_link for the page's 3D view, on a regular pixel grid (every
`stride`-th pixel, so a pixel of the camera picture maps to a point: row v // stride, column u // stride), each with its
colour and whether it lies on the floor; the floor plane; and the last find's objects as boxes in base_link with their
box in this picture. Packed for the console's command reply (one message on request, never a stream): int16 mm and
uint8 arrays, base64.

view_image(): the camera picture annotated with what the vision and the task are doing: the floor it found (tinted
green), each object of the last find (its box and id; the task's target in magenta), the tool point and a line to the
target, and a line of text (the task's stage). mode "color" (the colour registered to the depth) or "depth" (the depth
coloured by height over the floor). web_video_server streams it to the page (/arm/view_image).

Drawing only: every pick, plan and collision decision stays the task's (pick.py) and arm_node's.
"""
from __future__ import annotations

import base64
import math

import numpy as np

from omni_arm import floor_vision as fv
from omni_arm.color_vision import FONT as DIGITS, _resize_nearest, draw_box, pixel_points

MAX_POINTS = 7000                    # the scene's grid at most (the page draws every point each frame)
FLOOR_TOL = 0.006                    # m: a point this close to the floor plane is floor
_GLYPHS = {
    "A": "010101111101101", "B": "110101110101110", "C": "011100100100011", "D": "110101101101110",
    "E": "111100110100111", "F": "111100110100100", "G": "011100101101011", "H": "101101111101101",
    "I": "111010010010111", "J": "001001001101010", "K": "101101110101101", "L": "100100100100111",
    "M": "101111111101101", "N": "110101101101101", "O": "010101101101010", "P": "110101110100100",
    "Q": "010101101110011", "R": "110101110101101", "S": "011100010001110", "T": "111010010010010",
    "U": "101101101101111", "V": "101101101101010", "W": "101101111111101", "X": "101101010101101",
    "Y": "101101010010010", "Z": "111001010100111", ":": "000010000010000", "/": "001001010100100",
    "_": "000000000000111", "(": "010100100100010", ")": "010001001001010", "%": "101001010100101",
    "+": "000010111010000", ",": "000000000010100", "=": "000111000111000",
}
FONT = {**DIGITS, **_GLYPHS}


def text(img: np.ndarray, x: int, y: int, s: str, color, scale: int = 2):
    """A 3 x 5 pixel font (upper case, digits, a little punctuation) on a dark box, so it reads on any picture."""
    s = s.upper()
    H, W = img.shape[:2]
    w, h = (4 * len(s) + 1) * scale, 7 * scale
    x, y = max(0, min(W - w, int(x))), max(0, min(H - h, int(y)))
    img[y:y + h, x:x + w] = (img[y:y + h, x:x + w] * 0.25).astype(img.dtype)
    for k, ch in enumerate(s):
        bits = FONT.get(ch, FONT["?"])
        for r in range(5):
            for c in range(3):
                if bits[3 * r + c] == "1":
                    yy, xx = y + (r + 1) * scale, x + (4 * k + c + 1) * scale
                    img[yy:yy + scale, xx:xx + scale] = color


def to_base(x: float, y: float, pose) -> tuple:
    """An odom point into base_link with the base at pose (x, y, yaw)."""
    px, py, yaw = pose if pose is not None else (0.0, 0.0, 0.0)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x - px, y - py
    return c * dx + s * dy, -s * dx + c * dy


def project(frame: fv.DepthFrame, pts: np.ndarray):
    """base_link points (N x 3) -> (u, v) pixels (N x 2) and in front of the camera (N)."""
    T = frame.T_base_cam
    pc = (np.asarray(pts, float) - T[:3, 3]) @ T[:3, :3]
    fx, fy, cx, cy = frame.K
    front = pc[:, 2] > 0.02
    z = np.where(front, pc[:, 2], 1.0)
    return np.stack([fx * pc[:, 0] / z + cx, fy * pc[:, 1] / z + cy], axis=1), front


def box_corners(x: float, y: float, yaw: float, length: float, width: float, z0: float, z1: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for a in (-length / 2, length / 2):
        for b in (-width / 2, width / 2):
            for z in (z0, z1):
                out.append((x + a * c - b * s, y + a * s + b * c, z))
    return np.array(out)


def objects(found: dict | None, pose, frame: fv.DepthFrame | None = None, target_id=None) -> list:
    """The last find's candidates in base_link (the base at pose now), each with its 3D box's corners and, given a
    frame, its box in that picture (None out of view)."""
    out = []
    for c in (found or {}).get("candidates") or []:
        if c.get("status") in ("picked", "gone"):
            continue
        xb, yb = to_base(float(c["x"]), float(c["y"]), pose)
        L, W_, top = (float(v) / 1000.0 for v in c.get("size_mm", (30, 30, 30)))
        yaw = math.radians(float(c.get("yaw_deg", 0.0))) - (pose[2] if pose is not None else 0.0)
        corners = box_corners(xb, yb, yaw, max(L, 0.005), max(W_, 0.005), 0.0, max(top, 0.005))
        o = dict(id=int(c["id"]), x=round(xb, 4), y=round(yb, 4), yaw_deg=round(math.degrees(yaw), 1),
                 size_mm=[round(1000 * L), round(1000 * W_), round(1000 * top)],
                 color=(c.get("color") or {}).get("name"), shape=(c.get("shape") or {}).get("class"),
                 score=c.get("score"), status=c.get("status"), target=target_id is not None and int(c["id"]) == target_id,
                 corners=np.round(corners, 4).tolist(), px=None)
        if frame is not None:
            uv, front = project(frame, corners)
            H, W = frame.depth.shape
            if front.all():
                u0, v0 = uv.min(axis=0)
                u1, v1 = uv.max(axis=0)
                if u1 >= 0 and v1 >= 0 and u0 < W and v0 < H:
                    o["px"] = [int(max(0, u0)), int(max(0, v0)), int(min(W - 1, u1)), int(min(H - 1, v1))]
        out.append(o)
    return out


def _b64(a: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode("ascii")


def floor_heights(frame: fv.DepthFrame):
    """(points H x W x 3 base_link, valid H x W, height over the floor H x W, plane (n, d))."""
    P, ok = pixel_points(frame)
    rng = np.random.default_rng(0)
    n, d = fv._floor_plane(P[ok][:: max(1, int(ok.sum()) // 20000)], rng) if ok.any() else (np.array([0, 0, 1.0]), 0.0)
    return P, ok, P @ n + d, (n, d)


def scene(frame: fv.DepthFrame, rgb: np.ndarray | None, found: dict | None, pose, t: float,
          max_points: int = MAX_POINTS, target_id=None) -> dict:
    """See the module notes. pose: the base's (x, y, yaw) in odom now (the find's objects are kept in odom)."""
    H, W = frame.depth.shape
    P, ok, hgt, (n, d) = floor_heights(frame)
    s = max(1, int(math.ceil(math.sqrt(H * W / max_points))))
    Ps, oks, hs = P[::s, ::s], ok[::s, ::s], hgt[::s, ::s]
    rows, cols = oks.shape
    mm = np.clip(np.round(Ps * 1000.0), -32767, 32767).astype("<i2")
    mm[~oks] = 0
    if rgb is not None:
        col = _resize_nearest(np.asarray(rgb, np.uint8), (H, W))[::s, ::s]
    else:                                                      # no colour: grey by height
        g = np.clip(80 + 1500 * hs, 40, 230).astype(np.uint8)
        col = np.stack([g, g, g], axis=-1)
    flags = (oks.astype(np.uint8) | ((oks & (np.abs(hs) < FLOOR_TOL)).astype(np.uint8) << 1))
    T = frame.T_base_cam
    return dict(t=round(t, 2), w=W, h=H, stride=s, rows=rows, cols=cols,
                pts=_b64(mm.reshape(-1, 3)), rgb=_b64(np.asarray(col, np.uint8).reshape(-1, 3)), flags=_b64(flags.ravel()),
                plane=[round(float(v), 5) for v in n] + [round(float(d), 5)], K=[round(float(v), 2) for v in frame.K],
                cam=[round(float(v), 4) for v in T[:3, 3]], T_base_cam=np.round(T, 5).tolist(),
                objects=objects(found, pose, frame, target_id), n_valid=int(oks.sum()))


def _depth_colours(hgt: np.ndarray, ok: np.ndarray) -> np.ndarray:
    """Height over the floor as colour: the floor dark blue-grey, 0-15 cm blue -> green -> yellow -> red, no depth black."""
    h = np.clip(hgt / 0.15, 0.0, 1.0)
    r = np.clip(3 * h - 1.2, 0, 1)
    g = np.clip(1.6 - np.abs(3 * h - 1.4), 0, 1)
    b = np.clip(1.4 - 2.5 * h, 0, 1)
    img = (np.stack([r, g, b], axis=-1) * 220 + 30).astype(np.uint8)
    floor = ok & (np.abs(hgt) < FLOOR_TOL)
    img[floor] = (60, 70, 90)
    img[~ok] = 0
    return img


def view_image(frame: fv.DepthFrame, rgb: np.ndarray | None, found: dict | None, pose, mode: str = "color",
               tool=None, task: dict | None = None, label: str = "") -> np.ndarray:
    """See the module notes. tool: the tool point in base_link (m) or None; task: the pick task's status()."""
    H, W = frame.depth.shape
    P, ok, hgt, _ = floor_heights(frame)
    if mode == "depth" or rgb is None:
        img = _depth_colours(hgt, ok)
    else:
        img = _resize_nearest(np.asarray(rgb, np.uint8), (H, W)).copy()
        floor = ok & (np.abs(hgt) < FLOOR_TOL)
        img[floor] = (img[floor] * 0.65 + np.array([0, 160, 60]) * 0.35).astype(np.uint8)
    target = (task or {}).get("target") or None
    tid = int(target["id"]) if target else None
    objs = objects(found, pose, frame, tid)
    for o in objs:
        if o["px"] is None:
            continue
        colr = (255, 0, 255) if o["target"] else (255, 220, 0)
        draw_box(img, *o["px"], colr)
        text(img, o["px"][0], o["px"][1] - 16, str(o["id"]), colr)
    tgt_uv = None
    if target:
        xb, yb = to_base(float(target["x"]), float(target["y"]), pose)
        uv, front = project(frame, np.array([[xb, yb, 0.0]]))
        if front[0]:
            tgt_uv = uv[0]
            _cross(img, tgt_uv, (255, 0, 255), 12)
    if tool is not None:
        uv, front = project(frame, np.array([tool], float))
        if front[0]:
            _cross(img, uv[0], (0, 230, 255), 8)
            if tgt_uv is not None:
                _line(img, uv[0], tgt_uv, (0, 230, 255))
    st = (task or {}).get("state")
    line = label or (f"{(task or {}).get('mode', 'task')} {st}" + (f" object {tid}" if tid is not None else "")
                     if st and st not in ("IDLE",) else f"floor + {len(objs)} object{'s' if len(objs) != 1 else ''}")
    text(img, 6, 6, line.replace("_", " "), (255, 255, 255))
    return img


def _cross(img: np.ndarray, uv, color, r: int):
    H, W = img.shape[:2]
    u, v = int(round(uv[0])), int(round(uv[1]))
    for k in range(-r, r + 1):
        for du, dv in ((k, 0), (0, k)):
            for w in (-1, 0, 1):
                uu, vv = u + du + (w if dv else 0), v + dv + (w if du else 0)
                if 0 <= uu < W and 0 <= vv < H:
                    img[vv, uu] = color


def _line(img: np.ndarray, a, b, color):
    H, W = img.shape[:2]
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
    for k in range(0, n, 2):                       # dashed
        f = k / max(1, n - 1)
        u, v = int(a[0] + f * (b[0] - a[0])), int(a[1] + f * (b[1] - a[1]))
        if 0 <= u < W and 0 <= v < H:
            img[max(0, v - 1):v + 1, max(0, u - 1):u + 1] = color
