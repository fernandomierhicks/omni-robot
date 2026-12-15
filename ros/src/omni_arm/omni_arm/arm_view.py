"""What the arm sees, for the Arm page (Dec 7): ROS-free, arm_brain calls it on request.

scene(): what the depth camera sees, for the page's 3D view, on a regular pixel grid (every `stride`-th pixel, so a
pixel of the camera picture maps to a grid point: row v // stride, column u // stride). Dec 8 (format 2): the depth
itself (uint16 mm per grid point, 0 none) with the camera's K and pose, so the page rebuilds the points (and joins
neighbours into a surface); the colour picture as a JPEG (the page paints the surface with it at the colour's own
resolution, and takes the grid's colours from it), else uint8 rgb per grid point; the floor plane; and the last find's
objects as boxes in base_link with their box in this picture. Base64 in JSON for the console's command reply. At the
half-resolution depth (320 x 240) every pixel: ~150 kB of depth and ~30-60 kB of JPEG, against the 4800 points
(stride 4) of before. decode() is the page's arithmetic in numpy (the tests).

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

MAX_POINTS = 80000                   # the scene's grid at most (the page draws it in WebGL: the half-res depth whole)
JPEG_Q = 80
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


def jpeg(img: np.ndarray, quality: int = JPEG_Q) -> bytes | None:
    """An RGB picture as a JPEG: simplejpeg (libjpeg-turbo, the robot's), else OpenCV, else Pillow; None without."""
    a = np.ascontiguousarray(img, np.uint8)
    try:
        import simplejpeg
        return simplejpeg.encode_jpeg(a, quality=quality, colorspace="RGB")
    except ImportError:
        pass
    try:
        import cv2
        ok, buf = cv2.imencode(".jpg", a[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, quality])
        return buf.tobytes() if ok else None
    except ImportError:
        pass
    try:
        import io
        from PIL import Image
        b = io.BytesIO()
        Image.fromarray(a).save(b, "JPEG", quality=quality)
        return b.getvalue()
    except ImportError:
        return None


def scene(frame: fv.DepthFrame, rgb: np.ndarray | None, found: dict | None, pose, t: float,
          max_points: int = MAX_POINTS, target_id=None, use_jpeg: bool = True) -> dict:
    """See the module notes. pose: the base's (x, y, yaw) in odom now (the find's objects are kept in odom)."""
    H, W = frame.depth.shape
    P, ok, hgt, (n, d) = floor_heights(frame)
    s = max(1, int(math.ceil(math.sqrt(H * W / max(1000, max_points)))))
    z, oks = np.asarray(frame.depth, float)[::s, ::s], ok[::s, ::s]
    rows, cols = oks.shape
    zmm = np.where(oks & np.isfinite(z), np.clip(np.round(z * 1000.0), 1, 65535), 0).astype("<u2")
    T = frame.T_base_cam
    out = dict(fmt=2, t=round(t, 2), w=W, h=H, stride=s, rows=rows, cols=cols, depth=_b64(zmm),
               plane=[round(float(v), 5) for v in n] + [round(float(d), 5)], floor_tol=FLOOR_TOL,
               K=[round(float(v), 3) for v in frame.K], cam=[round(float(v), 4) for v in T[:3, 3]],
               T_base_cam=np.round(T, 6).tolist(), objects=objects(found, pose, frame, target_id),
               n_valid=int(oks.sum()))
    if rgb is not None:
        img = np.asarray(rgb, np.uint8)
        if img.shape[:2] != (H, W) and (img.shape[0] * W != img.shape[1] * H):   # not the depth's picture: onto it
            img = _resize_nearest(img, (H, W))
        j = jpeg(img) if use_jpeg else None
        if j is not None:                                      # the colour at its own resolution (the same view)
            out.update(jpeg=base64.b64encode(j).decode("ascii"), jpeg_w=int(img.shape[1]), jpeg_h=int(img.shape[0]))
        else:
            out["rgb"] = _b64(_resize_nearest(img, (H, W))[::s, ::s].reshape(-1, 3))
    else:                                                      # no colour: grey by height
        g = np.clip(80 + 1500 * hgt[::s, ::s], 40, 230).astype(np.uint8)
        out["rgb"] = _b64(np.stack([g, g, g], axis=-1).reshape(-1, 3))
    return out


def decode(s: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray | None]:
    """A format-2 scene as the page rebuilds it: (points N x 3 base_link m, flags N: 1 valid, 2 floor, rgb N x 3 or
    None when it came as a JPEG), N = rows x cols, grid point (r, c) at pixel (c * stride, r * stride)."""
    rows, cols, st = s["rows"], s["cols"], s["stride"]
    z = np.frombuffer(base64.b64decode(s["depth"]), "<u2").reshape(rows, cols).astype(float) / 1000.0
    fx, fy, cx, cy = s["K"]
    v, u = np.mgrid[0:rows, 0:cols] * st
    pc = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], axis=-1).reshape(-1, 3)
    T = np.array(s["T_base_cam"], float)
    P = pc @ T[:3, :3].T + T[:3, 3]
    ok = z.ravel() > 0
    n, d = np.array(s["plane"][:3]), s["plane"][3]
    flags = ok.astype(np.uint8) | ((ok & (np.abs(P @ n + d) < s.get("floor_tol", FLOOR_TOL))).astype(np.uint8) << 1)
    col = np.frombuffer(base64.b64decode(s["rgb"]), np.uint8).reshape(-1, 3) if "rgb" in s else None
    return P, flags, col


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
