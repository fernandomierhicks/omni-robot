"""Objects: what a camera sees, by name, and where it is. ROS-free (design.md 4.16; objects_node.py runs it).

A pretrained detector names the things in a camera's frame; no training here, only the classes the model ships with
(Fernando, Dec 14). The default is Ultralytics' YOLOv8 on Open Images V7: 600 classes, Footwear, Toy, Ball, Table,
Coffee table, Chair, Couch, Bed and Person among them (COCO's 80 have no shoe). COCO models (YOLO11, and the YOLOX the
people node used) still load.

  Detector    an ONNX model on onnxruntime: the robot's CPU, or the PC's GPU (DirectML) in ros/tools/detect's
              detect_server.py, the same code. Two output formats: "yolov8" (Ultralytics: 4 + classes rows by anchors,
              boxes in input pixels, no objectness) and "yolox" (Megvii: anchors by 5 + classes, on its grid). The class
              names come from the file's metadata ("names"), else COCO's.
  decode      the boxes above min_score in the frame's pixels, after class-agnostic NMS: Open Images names one thing
              several ways (Person and Man, Table and Coffee table), each a near copy of the same box. The best label
              is kept with the others as alts (a "Man" box has "Person" among its alts)
  filter      allow (only these labels) and ignore (never these: by default body parts and clothes, which Open Images
              boxes on every person); matched against a box's label and its alts, case ignored
  place       where a box is, in the base frame: from the depth registered to the frame (the D435's), the box's nearer
              surfaces (its inner part, the floor's points dropped, the nearest cluster); or, with no depth, where the
              box's bottom meets the floor (a forward USB camera; rough: sigma grows with the square of the range), or
              the lidar's nearest returns between the box's sides (the camera's bearing, the lidar's range: a person
              boxed to the hips, whose box never meets the floor; people try it first)
  track       ObjectTracker keeps them in a fixed frame (odom) with ids: by place and by label (a box whose label or
              alts share one with the track's), the label voted over frames. A track the camera should see but
              doesn't is dropped after miss_s; one out of view is remembered memory_s (people: person_memory_s)

Kinds: "person" (the labels in PERSON) is what Follow takes. "small" (its top under small_h above the floor and
narrower than small_w, est: what the arm can pick) is what Pick takes. Everything else is "thing". Go To takes any
with a place (where to stand beside it is the console's: console_objects.beside).
"""

from __future__ import annotations

import ast
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from omni_perception.people_vision import Camera, nms

COCO = ("person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light",
        "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
        "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis",
        "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
        "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
        "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
        "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone",
        "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
        "hair drier", "toothbrush")
PERSON = frozenset({"person", "man", "woman", "boy", "girl"})
# Open Images boxes parts of every person: these say nothing about what is in the room (the page's Ignore edits it)
IGNORE = ("Human face", "Human head", "Human hair", "Human arm", "Human hand", "Human leg", "Human body", "Human eye",
          "Human nose", "Human mouth", "Human ear", "Human beard", "Clothing", "Jeans", "Dress", "Shorts", "Skirt",
          "Suit", "Trousers", "Shirt", "Jacket", "Coat", "Fashion accessory", "Glasses", "Sunglasses", "Hat",
          "Necklace", "Earrings", "Tie", "Belt", "Mammal", "Furniture", "Plant", "Tree", "House", "Building", "Room",
          "Window", "Door", "Wall", "Floor", "Ceiling")


# -- the model -----------------------------------------------------------------------------------------------------------

def model_info(path: str | Path, sess=None) -> dict:
    """{fmt, size, names} of an ONNX detector: the sidecar <name>.json and the file's metadata, else by its shape."""
    path = Path(path)
    side = {}
    js = path.with_suffix(".json")
    if js.exists():
        try:
            side = json.loads(js.read_text())
        except (OSError, ValueError):
            side = {}
    names = None
    meta = {}
    if sess is not None:
        meta = sess.get_modelmeta().custom_metadata_map or {}
        if "names" in meta:
            try:
                d = ast.literal_eval(meta["names"])
                names = [d[k] for k in sorted(d)] if isinstance(d, dict) else list(d)
            except (ValueError, SyntaxError):
                names = None
    fmt = side.get("format") or ("yolov8" if "names" in meta or "stride" in meta else "yolox")
    size = side.get("imgsz")
    if size is None and sess is not None:
        size = sess.get_inputs()[0].shape[-1]
    if names is None:
        names = list(COCO)
    return dict(fmt=fmt, size=int(size or 640), names=names, family=side.get("family", "coco" if len(names) == 80
                                                                              else "oiv7"))


def letterbox_v8(rgb: np.ndarray, size: int):
    """Ultralytics' letterbox: centred, padded with 114, RGB scaled to 0..1, NCHW. -> (input, scale, (pad x, pad y))"""
    import cv2
    h, w = rgb.shape[:2]
    r = min(size / h, size / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    img = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_LINEAR) if (nw, nh) != (w, h) else rgb
    px, py = (size - nw) / 2, (size - nh) / 2
    top, left = int(round(py - 0.1)), int(round(px - 0.1))
    out = np.full((size, size, 3), 114, np.uint8)
    out[top:top + nh, left:left + nw] = img
    return (out.transpose(2, 0, 1)[None].astype(np.float32) / 255.0), r, (left, top)


@dataclass
class Det:
    """One thing in a frame: its box (frame pixels, x0 < x1, y0 < y1), score, label, other labels it also scored
    (alts), and where it is (place())."""
    x0: float
    y0: float
    x1: float
    y1: float
    score: float
    label: str
    alts: tuple = ()
    xyz: tuple | None = None            # base frame, m: its middle
    size: tuple | None = None           # (width across the view, depth along it, height), m
    how: str = ""                       # depth | floor | scan | "" (no place)
    sigma: float = math.inf             # m: the place's one-sigma error
    track: int | None = None            # the ObjectTracker's id it went to

    @property
    def h(self) -> float:
        return self.y1 - self.y0

    @property
    def w(self) -> float:
        return self.x1 - self.x0

    def labels(self):
        return (self.label,) + tuple(self.alts)


def decode_v8(out: np.ndarray, scale: float, pad: tuple, names, min_score: float = 0.25, nms_iou: float = 0.5,
              alt_frac: float = 0.5, max_det: int = 100) -> list:
    """Ultralytics' output (4 + classes, anchors: cx, cy, w, h in input px, then each class's score) -> [Det] in the
    frame's pixels, best first, after class-agnostic NMS. alts: the anchor's other labels scoring >= alt_frac of its
    best, and the labels of the boxes NMS folded into it."""
    out = np.asarray(out, np.float32)
    if out.ndim == 3:
        out = out[0]
    if out.shape[0] > out.shape[1]:                     # (anchors, 4 + classes): transposed export
        out = out.T
    cls = out[4:]
    best = cls.argmax(0)
    score = cls[best, np.arange(cls.shape[1])]
    keep = np.nonzero(score >= min_score)[0]
    if not len(keep):
        return []
    keep = keep[np.argsort(-score[keep])][:max_det * 10]
    b = out[:4, keep].T
    xyxy = np.stack([b[:, 0] - b[:, 2] / 2, b[:, 1] - b[:, 3] / 2, b[:, 0] + b[:, 2] / 2, b[:, 1] + b[:, 3] / 2], 1)
    xyxy -= np.array([pad[0], pad[1], pad[0], pad[1]], np.float32)
    xyxy /= scale
    s = score[keep]
    kept = nms(xyxy, s, nms_iou)[:max_det]
    dets = []
    for i in kept:
        a = keep[i]
        col = cls[:, a]
        others = [names[j] for j in np.argsort(-col)[1:4] if col[j] >= alt_frac * s[i] and j != best[a]]
        # what NMS folded into it: the same box under another label
        x0, y0, x1, y1 = xyxy[i]
        ious = _iou(xyxy[i], xyxy)
        for j in np.nonzero(ious > nms_iou)[0]:
            lab = names[best[keep[j]]]
            if lab != names[best[a]] and lab not in others:
                others.append(lab)
        dets.append(Det(float(x0), float(y0), float(x1), float(y1), float(s[i]), names[best[a]], tuple(others[:6])))
    return dets


def decode_yolox(out: np.ndarray, size: int, scale: float, names, min_score: float = 0.25, nms_iou: float = 0.5,
                 max_det: int = 100) -> list:
    """YOLOX's output (anchors, 5 + classes, on its grid) -> [Det], class-agnostic NMS (people_vision.decode's grid)."""
    from omni_perception.people_vision import grids
    out = np.asarray(out, np.float32).reshape(-1, out.shape[-1])
    g, st = grids(size)
    cls = out[:, 5:] * out[:, 4:5]
    best = cls.argmax(1)
    score = cls[np.arange(len(cls)), best]
    keep = np.nonzero(score >= min_score)[0]
    if not len(keep):
        return []
    o = out[keep]
    cxy = (o[:, :2] + g[keep]) * st[keep, None]
    wh = np.exp(np.clip(o[:, 2:4], -10, 10)) * st[keep, None]
    b = np.concatenate([cxy - wh / 2, cxy + wh / 2], 1) / scale
    s = score[keep]
    return [Det(*map(float, b[i]), float(s[i]), names[best[keep[i]]]) for i in nms(b, s, nms_iou)[:max_det]]


def _iou(a, b) -> np.ndarray:
    xx0, yy0 = np.maximum(a[0], b[:, 0]), np.maximum(a[1], b[:, 1])
    xx1, yy1 = np.minimum(a[2], b[:, 2]), np.minimum(a[3], b[:, 3])
    inter = np.clip(xx1 - xx0, 0, None) * np.clip(yy1 - yy0, 0, None)
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1]) - inter + 1e-9)


class Detector:
    """detect(rgb) -> [Det] (unfiltered: filter() them). model: an .onnx path. providers: onnxruntime's, best first
    (the robot: CPU; the PC's server: DirectML then CPU)."""

    def __init__(self, model: str | Path, threads: int = 2, min_score: float = 0.25, nms_iou: float = 0.5,
                 providers=("CPUExecutionProvider",)):
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.intra_op_num_threads = int(threads)
        so.inter_op_num_threads = 1
        avail = ort.get_available_providers()
        prov = [p for p in providers if p in avail] or ["CPUExecutionProvider"]
        self.sess = ort.InferenceSession(str(model), so, providers=prov)
        self.provider = self.sess.get_providers()[0]
        info = model_info(model, self.sess)
        self.fmt, self.size, self.names, self.family = info["fmt"], info["size"], info["names"], info["family"]
        self.input = self.sess.get_inputs()[0].name
        self.min_score, self.nms_iou = min_score, nms_iou
        self.name = Path(model).stem
        self.ms = 0.0                                   # the last frame's inference (and decode), ms

    def detect(self, rgb: np.ndarray) -> list:
        t = time.perf_counter()
        if self.fmt == "yolox":
            from omni_perception.people_vision import letterbox
            img, r = letterbox(rgb, self.size)
            out = self.sess.run(None, {self.input: img.transpose(2, 0, 1)[None]})[0]
            dets = decode_yolox(out[0], self.size, r, self.names, self.min_score, self.nms_iou)
        else:
            img, r, pad = letterbox_v8(rgb, self.size)
            out = self.sess.run(None, {self.input: img})[0]
            dets = decode_v8(out, r, pad, self.names, self.min_score, self.nms_iou)
        self.ms = 1000.0 * (time.perf_counter() - t)
        return dets


# COCO's names in Open Images' words, so two models' boxes on one thing agree (and the page shows one vocabulary)
COCO_TO_OIV7 = {"person": "Person", "bicycle": "Bicycle", "car": "Car", "motorcycle": "Motorcycle", "bus": "Bus",
                "truck": "Truck", "boat": "Boat", "bench": "Bench", "bird": "Bird", "cat": "Cat", "dog": "Dog",
                "backpack": "Backpack", "umbrella": "Umbrella", "handbag": "Handbag", "tie": "Tie",
                "suitcase": "Suitcase", "frisbee": "Flying disc", "skateboard": "Skateboard",
                "sports ball": "Ball", "tennis racket": "Tennis racket", "bottle": "Bottle", "wine glass": "Wine glass",
                "cup": "Mug", "fork": "Fork", "knife": "Knife", "spoon": "Spoon", "bowl": "Bowl", "banana": "Banana",
                "apple": "Apple", "orange": "Orange", "broccoli": "Broccoli", "carrot": "Carrot", "pizza": "Pizza",
                "donut": "Doughnut", "cake": "Cake", "chair": "Chair", "couch": "Couch", "potted plant": "Houseplant",
                "bed": "Bed", "dining table": "Table", "toilet": "Toilet", "tv": "Television", "laptop": "Laptop",
                "mouse": "Computer mouse", "remote": "Remote control", "keyboard": "Computer keyboard",
                "cell phone": "Mobile phone", "microwave": "Microwave oven", "oven": "Oven", "toaster": "Toaster",
                "sink": "Sink", "refrigerator": "Refrigerator", "book": "Book", "clock": "Clock", "vase": "Vase",
                "scissors": "Scissors", "teddy bear": "Teddy bear", "toothbrush": "Toothbrush"}


def common_name(label: str) -> str:
    """a COCO label in Open Images' words (others as they are)"""
    return COCO_TO_OIV7.get(label, label)


def merge(per_model: list, nms_iou: float = 0.5) -> list:
    """Several models' boxes on one frame -> one list: labels in Open Images' words, class-agnostic NMS across them,
    each kept box taking the labels of the boxes it folded in as alts."""
    dets = []
    for ds in per_model:
        for d in ds:
            d.label = common_name(d.label)
            d.alts = tuple(dict.fromkeys(common_name(a) for a in d.alts if common_name(a) != d.label))
            dets.append(d)
    if len(per_model) <= 1 or not dets:
        return dets
    b = np.array([[d.x0, d.y0, d.x1, d.y1] for d in dets], np.float32)
    s = np.array([d.score for d in dets], np.float32)
    out = []
    for i in nms(b, s, nms_iou):
        d = dets[i]
        extra = [dets[j].label for j in np.nonzero(_iou(b[i], b) > nms_iou)[0]
                 if dets[j].label != d.label]
        d.alts = tuple(dict.fromkeys(list(d.alts) + extra))[:6]
        out.append(d)
    return out


def norm_labels(labels) -> frozenset:
    """a comma-separated string or a list -> lower-case labels"""
    if isinstance(labels, str):
        labels = labels.split(",")
    return frozenset(s.strip().lower() for s in labels or () if s and s.strip())


def keep(d: Det, allow: frozenset, ignore: frozenset) -> bool:
    """allow (empty: all) matches the label or any alt; ignore matches the label (a Person box whose alt is Clothing
    stays a person)."""
    labs = [s.lower() for s in d.labels()]
    if d.label.lower() in ignore:
        return False
    return not allow or any(s in allow for s in labs)


def kind_of(labels, xyz=None, size=None, small_h: float = 0.25, small_w: float = 0.30) -> str:
    """person | small (on the floor and small enough for the arm, est) | thing"""
    if any(s.lower() in PERSON for s in labels):
        return "person"
    if xyz is not None and size is not None and xyz[2] + size[2] / 2 <= small_h and max(size[0], size[1]) <= small_w:
        return "small"
    return "thing"


# -- where a box is ------------------------------------------------------------------------------------------------------

def place_depth(cam: Camera, d: Det, depth: np.ndarray, depth_scale: float = 0.001, inner: float = 0.2,
                floor_z: float = 0.02, max_points: int = 1500, min_points: int = 12, rng: tuple = (0.15, 8.0)):
    """The box's place from a depth image registered to the frame (any size: scaled to the frame's). Its inner part
    (inner of the box off each side), the points above floor_z (the floor round a shoe is not the shoe), then the
    nearest cluster: the points from the nearest decile out to as deep as the box is wide there (a thing is about as
    deep as it is wide; what is behind it isn't it). -> (xyz middle, (width, depth, height), sigma) or None."""
    H, W = depth.shape[:2]
    sx, sy = W / cam.width, H / cam.height
    bw, bh = d.w * inner, d.h * inner
    c0, c1 = int(max(0, (d.x0 + bw) * sx)), int(min(W, math.ceil((d.x1 - bw) * sx)))
    r0, r1 = int(max(0, (d.y0 + bh) * sy)), int(min(H, math.ceil((d.y1 - bh) * sy)))
    if c1 - c0 < 1 or r1 - r0 < 1:
        return None
    patch = depth[r0:r1, c0:c1].astype(np.float32) * depth_scale
    vv, uu = np.nonzero((patch > rng[0]) & (patch < rng[1]))
    if len(vv) < min_points:
        return None
    if len(vv) > max_points:
        pick = np.linspace(0, len(vv) - 1, max_points).astype(int)
        vv, uu = vv[pick], uu[pick]
    z = patch[vv, uu]
    u = (uu + c0 + 0.5) / sx
    v = (vv + r0 + 0.5) / sy
    fx, fy, cx, cy = cam.K
    pc = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], 1)        # the optical frame
    pb = pc @ cam.T[:3, :3].T + cam.T[:3, 3]                           # the base frame
    up = pb[:, 2] > floor_z
    if up.sum() >= min_points:
        pb, z = pb[up], z[up]
    near = float(np.percentile(z, 10))
    deep = max(0.08, d.w / fx * near)                                 # the box's width at that range
    m = z <= near + deep
    if m.sum() < min_points // 2:
        return None
    p = pb[m]
    lo, hi = np.percentile(p, 5, axis=0), np.percentile(p, 95, axis=0)
    mid = (lo + hi) / 2
    # across and along the view, from the camera to what it sees
    a = math.atan2(mid[1] - cam.origin[1], mid[0] - cam.origin[0])
    along = np.array([math.cos(a), math.sin(a)])
    side = np.array([-along[1], along[0]])
    q = p[:, :2] @ np.stack([along, side], 1)
    q_lo, q_hi = np.percentile(q, 5, axis=0), np.percentile(q, 95, axis=0)
    span = q_hi - q_lo
    # the box's own width across (the depth may see only part of it), and its height to the box's top
    width = max(float(span[1]), d.w / fx * near)
    top = cam.ray(0.5 * (d.x0 + d.x1), d.y0)
    rng_h = float(np.hypot(mid[0] - cam.origin[0], mid[1] - cam.origin[1]))
    h_top = cam.origin[2] + top[2] / max(1e-6, math.hypot(top[0], top[1])) * rng_h if d.y0 > 2 else float(hi[2])
    z0 = float(max(0.0, lo[2] if lo[2] > 0.05 else 0.0))
    z1 = float(max(hi[2], h_top))
    # the camera sees a thing's near side: its middle is half its depth behind that, the depth at least as much as
    # it is wide (est: things are about as deep as wide; a sofa seen end-on comes out short)
    depth_m = max(float(span[0]), min(width, 1.5), 0.02)
    xy = (q_lo[0] + depth_m / 2) * along + (q_lo[1] + q_hi[1]) / 2 * side
    sigma = 0.01 + 0.005 * near * near                                # D435-like, est
    return (float(xy[0]), float(xy[1]), (z0 + z1) / 2), (width, depth_m, z1 - z0), sigma


def place_floor(cam: Camera, d: Det, edge_px: float = 3.0):
    """No depth: where the box's bottom middle meets the floor (things stand on it), or None (its bottom is cut off by
    the frame or above the horizon). Width from the box at that range; height to the box's top. sigma grows with the
    range squared over the camera's height (a pixel moves a far foot point a lot)."""
    if d.y1 >= cam.height - edge_px:
        return None
    um = 0.5 * (d.x0 + d.x1)
    p = cam.floor_point(um, d.y1)
    if p is None:
        return None
    o = cam.origin
    r = float(math.hypot(p[0] - o[0], p[1] - o[1]))
    fx = cam.K[0]
    width = d.w / fx * math.hypot(r, o[2])
    top = cam.ray(um, d.y0)
    h = o[2] + top[2] / max(1e-6, math.hypot(top[0], top[1])) * r if d.y0 > edge_px else 1.0
    h = max(0.02, h)
    s_ang = max(2.0, 0.03 * d.h) / cam.K[1]
    sigma = (r * r + o[2] ** 2) / max(o[2], 0.02) * s_ang + 0.02 * r
    # the box's bottom is the thing's near edge: its middle half a depth (its width, est) further along the view
    depth_m = min(width, 1.5)
    ax, ay = (p[0] - o[0]) / max(r, 1e-6), (p[1] - o[1]) / max(r, 1e-6)
    return (float(p[0] + ax * depth_m / 2), float(p[1] + ay * depth_m / 2), h / 2), (width, depth_m, h), sigma


def scan_points(ranges, angle_min: float, inc: float, laser=(0.0, 0.0, 0.0), rng: tuple = (0.05, 12.0)) -> np.ndarray:
    """A LaserScan's returns as N x 2 points in the base frame (laser = its x, y, yaw on the base)"""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + inc * np.arange(len(r)) + laser[2]
    ok = np.isfinite(r) & (r > rng[0]) & (r < rng[1])
    return np.stack([laser[0] + r[ok] * np.cos(a[ok]), laser[1] + r[ok] * np.sin(a[ok])], 1)


def place_scan(cam: Camera, d: Det, pts: np.ndarray, inner: float = 0.15, rng: tuple = (0.15, 8.0),
               min_points: int = 2):
    """No depth: the lidar's returns (N x 2, base frame) between the box's sides (inner of it off each), the nearest
    cluster: a person's legs, a chair's, a sofa's front. The camera gives the bearing, the lidar the range: for what
    the floor point can't place (a person boxed from the head to the hips, the box's bottom above the horizon or cut
    off by the frame). It is the thing only if the thing reaches down to the scan plane (est: furniture and people do;
    a lamp on a table gives the table). -> (xyz middle, (width, depth, height), sigma) or None."""
    if pts is None or len(pts) < min_points:
        return None
    o = cam.origin
    bw = d.w * inner
    vm = 0.5 * (d.y0 + d.y1)
    a_l, a_r, a_m = (cam.ray(u, vm) for u in (d.x0 + bw, d.x1 - bw, 0.5 * (d.x0 + d.x1)))
    am = math.atan2(a_m[1], a_m[0])
    wrap = lambda a: (a - am + math.pi) % (2 * math.pi) - math.pi          # noqa: E731
    lo, hi = sorted((wrap(math.atan2(a_l[1], a_l[0])), wrap(math.atan2(a_r[1], a_r[0]))))
    rel = pts - o[:2]
    r = np.hypot(rel[:, 0], rel[:, 1])
    b = (np.arctan2(rel[:, 1], rel[:, 0]) - am + math.pi) % (2 * math.pi) - math.pi
    m = (b >= lo) & (b <= hi) & (r > rng[0]) & (r < rng[1])
    if m.sum() < min_points:
        return None
    r_in = r[m]
    near = float(np.percentile(r_in, 10))
    fx = cam.K[0]
    width = d.w / fx * near
    clus = r_in <= near + max(0.15, min(width, 1.5))
    if clus.sum() < min_points:
        return None
    person = bool(PERSON & {s.lower() for s in d.labels()})
    depth_m = min(width, 0.3 if person else 1.5)                      # a person ~0.3 deep; things ~as deep as wide (est)
    rr = near + depth_m / 2
    xy = o[:2] + rr * np.array([math.cos(am), math.sin(am)])
    top = cam.ray(0.5 * (d.x0 + d.x1), d.y0)
    h = o[2] + top[2] / max(1e-6, math.hypot(top[0], top[1])) * near if d.y0 > 3 else 1.0
    h = max(0.05, h)
    sigma = 0.03 + 0.01 * near                                        # the lidar's range; the bearing's match (est)
    return (float(xy[0]), float(xy[1]), h / 2), (width, depth_m, h), sigma


def place(cam: Camera, d: Det, depth: np.ndarray | None = None, depth_scale: float = 0.001,
          scan: np.ndarray | None = None) -> Det:
    """d with its place: depth first; else, for a person the lidar then the floor point (a person's box often ends at
    the hips, above the horizon), for anything else the floor point then the lidar"""
    got = place_depth(cam, d, depth, depth_scale) if depth is not None else None
    how = "depth"
    if got is None:
        ways = [("floor", lambda: place_floor(cam, d))]
        if scan is not None:
            ways.append(("scan", lambda: place_scan(cam, d, scan)))
            if PERSON & {s.lower() for s in d.labels()}:
                ways.reverse()
        for how, f in ways:
            got = f()
            if got is not None:
                break
    if got is not None:
        d.xyz, d.size, d.sigma, d.how = got[0], got[1], got[2], how
    return d


# -- tracks --------------------------------------------------------------------------------------------------------------

@dataclass
class Track:
    id: int
    x: float
    y: float
    z: float
    size: list
    t0: float
    t: float                                            # last seen
    votes: dict = field(default_factory=dict)          # label: summed score
    alts: set = field(default_factory=set)
    score: float = 0.0                                  # smoothed
    hits: int = 0
    sigma: float = 0.1
    how: str = ""
    box: tuple | None = None                            # the last frame's box, while seen this frame
    t_box: float = -math.inf
    missed: int = 0                                     # frames in view and not seen, in a row
    kind: str = "thing"

    @property
    def label(self) -> str:
        return max(self.votes, key=self.votes.get) if self.votes else "?"

    def labels(self) -> set:
        return {s.lower() for s in self.votes} | {s.lower() for s in self.alts}


def _related(track_labels: set, d: Det) -> bool:
    labs = {s.lower() for s in d.labels()}
    if labs & track_labels:
        return True
    return bool(labs & PERSON) and bool(track_labels & PERSON)


class ObjectTracker:
    """update(t, dets with a place in the base frame, base pose (x, y, yaw) in the fixed frame, cam) -> tracks.

    Association: greedy nearest pairs of a related label (shared label or alt) within gate + 3 sigma (+ the thing's
    own size: a sofa's middle moves as more of it comes into view). A new place starts a track. Smoothing: alpha by
    the place's sigma (a far floor point moves a track little). A track in the camera's view (its middle inside the
    frame, nearer than view_max) and not seen for miss_frames frames in a row goes; out of view it is remembered
    memory_s (person_memory_s for people: they walk off)."""

    def __init__(self, gate: float = 0.5, alpha: float = 0.5, miss_frames: int = 4, memory_s: float = 60.0,
                 person_memory_s: float = 4.0, confirm_hits: int = 2, view_max: float = 5.0, small_h: float = 0.25,
                 small_w: float = 0.30):
        self.gate, self.alpha, self.miss_frames = gate, alpha, miss_frames
        self.memory_s, self.person_memory_s, self.confirm_hits, self.view_max = (memory_s, person_memory_s,
                                                                                confirm_hits, view_max)
        self.small_h, self.small_w = small_h, small_w
        self.tracks: list[Track] = []
        self._next = 1

    def update(self, t: float, dets: list, pose, cam: Camera | None = None) -> list:
        x0, y0, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        placed = [(i, d) for i, d in enumerate(dets) if d.xyz is not None]
        world = {i: (x0 + c * d.xyz[0] - s * d.xyz[1], y0 + s * d.xyz[0] + c * d.xyz[1]) for i, d in placed}
        pairs = []
        for ti, tr in enumerate(self.tracks):
            tl = tr.labels()
            for i, d in placed:
                if not _related(tl, d):
                    continue
                wx, wy = world[i]
                dist = math.hypot(wx - tr.x, wy - tr.y)
                g = self.gate + 3 * min(d.sigma, 1.0) + 0.5 * max(tr.size[0], tr.size[1], 0.0)
                if tr.kind == "person":
                    g += 1.0 * min(2.0, t - tr.t)                  # people walk
                if dist < g:
                    pairs.append((dist, ti, i))
        pairs.sort()
        used_t, used_d = set(), set()
        for _, ti, i in pairs:
            if ti in used_t or i in used_d:
                continue
            used_t.add(ti)
            used_d.add(i)
            self._correct(self.tracks[ti], dets[i], world[i], t)
        for i, d in placed:
            if i in used_d:
                continue
            wx, wy = world[i]
            tr = Track(self._next, wx, wy, d.xyz[2], list(d.size), t, t, sigma=d.sigma, how=d.how)
            self._next += 1
            self._correct(tr, d, (wx, wy), t, first=True)
            self.tracks.append(tr)
        # misses: in view and not seen this frame
        keep = []
        for tr in self.tracks:
            if tr.t < t:
                tr.box = None
                if cam is not None and self._in_view(tr, pose, cam):
                    tr.missed += 1
                if tr.missed >= self.miss_frames:
                    continue
                limit = self.person_memory_s if tr.kind == "person" else self.memory_s
                if tr.hits < self.confirm_hits:
                    limit = min(limit, 1.0)
                if t - tr.t > limit:
                    continue
            keep.append(tr)
        self.tracks = keep
        return self.tracks

    def _correct(self, tr: Track, d: Det, w, t: float, first: bool = False):
        a = 1.0 if first else min(self.alpha, self.alpha * 0.1 / max(d.sigma, 0.1) * 2)
        tr.x += a * (w[0] - tr.x)
        tr.y += a * (w[1] - tr.y)
        tr.z += a * (d.xyz[2] - tr.z)
        # a thing only grows as more of it comes into view; it shrinks slowly
        tr.size = [max(o, n) * 0.9 + n * 0.1 if not first else n for o, n in zip(tr.size, d.size)]
        tr.votes[d.label] = tr.votes.get(d.label, 0.0) + d.score
        tr.alts |= set(d.alts)
        tr.score = d.score if first else 0.7 * tr.score + 0.3 * d.score
        tr.hits += 1
        tr.t, tr.missed = t, 0
        tr.sigma = d.sigma if first else min(tr.sigma, d.sigma) * 0.8 + d.sigma * 0.2
        tr.how = d.how
        tr.box, tr.t_box = (d.x0, d.y0, d.x1, d.y1), t
        tr.kind = kind_of(tr.labels(), (0, 0, tr.z), tr.size, self.small_h, self.small_w)
        d.track = tr.id

    def _in_view(self, tr: Track, pose, cam: Camera) -> bool:
        x0, y0, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = tr.x - x0, tr.y - y0
        bx, by = c * dx + s * dy, -s * dx + c * dy
        if math.hypot(bx - cam.origin[0], by - cam.origin[1]) > self.view_max:
            return False
        uv = cam.project((bx, by, tr.z))
        m = 0.08
        return uv is not None and m * cam.width <= uv[0] <= (1 - m) * cam.width and \
            m * cam.height <= uv[1] <= (1 - m) * cam.height

    def report(self, t: float, pose, to_map=None) -> list:
        """the confirmed tracks as dicts for /objects: fixed-frame (odom) and base-frame place, the map's when to_map
        (odom (x, y) -> map (x, y)) is given, size, label, kind, evidence; people first, then nearest"""
        x0, y0, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        out = []
        for tr in self.tracks:
            if tr.hits < self.confirm_hits:
                continue
            dx, dy = tr.x - x0, tr.y - y0
            bx, by = c * dx + s * dy, -s * dx + c * dy
            d = dict(id=tr.id, label=tr.label, kind=tr.kind, score=round(tr.score, 2),
                     alts=sorted(tr.alts - {tr.label})[:6], x=round(tr.x, 3), y=round(tr.y, 3), z=round(tr.z, 3),
                     size=[round(v, 3) for v in tr.size], base_x=round(bx, 3), base_y=round(by, 3),
                     range=round(math.hypot(bx, by), 2), bearing_deg=round(math.degrees(math.atan2(by, bx)), 1),
                     sigma=round(tr.sigma, 3), how=tr.how, seen_s=round(t - tr.t, 2), age_s=round(t - tr.t0, 1),
                     hits=tr.hits, in_view=tr.box is not None,
                     box=[round(v, 1) for v in tr.box] if tr.box is not None else None)
            if to_map is not None:
                m = to_map(tr.x, tr.y)
                if m is not None:
                    d["map_x"], d["map_y"] = round(m[0], 3), round(m[1], 3)
            out.append(d)
        out.sort(key=lambda d: (d["kind"] != "person", not d["in_view"], d["range"]))
        return out


def overlay(dets: list, raw: int, ms: float, w: int, h: int, seq: int, stamp: float, backend: str, model: str,
            age_s: float = 0.0) -> dict:
    """one frame's annotations for the page (/objects/<cam>/view/overlay): boxes in the frame's pixels"""
    return dict(seq=seq, t=round(stamp, 3), w=w, h=h, ms=round(ms, 1), backend=backend, model=model, raw=raw,
                age_s=round(age_s, 3),
                dets=[dict(b=[round(d.x0, 1), round(d.y0, 1), round(d.x1, 1), round(d.y1, 1)], s=round(d.score, 2),
                           l=d.label, a=list(d.alts[:3]), id=d.track, how=d.how,
                           r=None if d.xyz is None else round(math.hypot(d.xyz[0], d.xyz[1]), 2),
                           sz=None if d.size is None else [round(v, 2) for v in d.size]) for d in dets])
