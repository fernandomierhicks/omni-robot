"""What the VIO pair sees, annotated for the console's VIO page (ROS-free; design.md 4.15, proposal).

The page's own look at the images, for troubleshooting OpenVINS: it is not OpenVINS's tracker and never feeds it. One
call per frame pair (StereoView.frame) gives, in the left/right image's pixels:

  corners   FAST corners at OpenVINS's threshold, on the image as OpenVINS prepares it (its histogram equalization):
            where the image has texture it can track at all
  tracks    KLT tracks on the left image (forward-backward checked), each an id the page joins into trails
  stereo    each track found in the right image, kept when it lies on its epipolar line (the pair's calibration) and
            triangulates in front at a sane range; otherwise rejected with the reason (epipolar, depth, lost)
  vio       OpenVINS's own features (points_msckf: used in the last update, points_slam: in its state) projected into
            both cameras from its pose: what the filter really uses, and how well its map lines up with the image
  grid      tracks per cell of an 8 x 5 grid: where the image gives nothing

The JSON is flat integer arrays, to stay small over rosbridge (~6 kB a frame): pixels in tenths (corners whole),
depths in cm (-1: none).
  corners_l, corners_r   [u, v, ...] px
  tracks                 [id, u, v, age (frames), ...]
  stereo                 [u, v, code, depth, ...] in the right image, one per track in tracks' order; code 0 kept,
                         REJECT's otherwise
  vio                    {msckf | slam: {l | r: [u, v, depth, ...]}}
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

try:
    import cv2
except ImportError:                     # the console's tests run without OpenCV: only frame() needs it
    cv2 = None

REJECT = {1: "epipolar", 2: "depth", 3: "lost"}   # the stereo reasons, codes in the JSON


@dataclass
class ViewConfig:
    fast_threshold: int = 20            # OpenVINS's FAST threshold (vio_monitor's fast_threshold)
    histogram: str = "HISTOGRAM"        # OpenVINS's preprocessing (vio_monitor's histogram): NONE | HISTOGRAM | CLAHE
    max_corners: int = 200              # corners sent per image (strongest first)
    max_tracks: int = 150               # KLT tracks kept on the left image
    min_dist_px: float = 10.0           # a new track this far from the others
    fb_px: float = 1.0                  # forward-backward KLT error above which a track ends
    epi_px: float = 2.0                 # px from the epipolar line above which a stereo match is rejected
    depth_m: tuple = (0.1, 30.0)        # a stereo match's triangulated range outside which it is rejected
    grid: tuple = (8, 5)                # columns, rows of the coverage grid
    win: int = 21                       # KLT window (px)
    levels: int = 3                     # KLT pyramid levels


@dataclass
class Cam:
    """One camera: K (3 x 3), its distortion (model radtan | equidistant, coefficients), size (w, h)."""
    K: np.ndarray
    D: np.ndarray
    size: tuple
    model: str = "radtan"

    @staticmethod
    def from_info(k, d, w: int, h: int, model: str) -> "Cam":
        m = "equidistant" if model in ("equidistant", "fisheye") else "radtan"
        return Cam(np.asarray(k, float).reshape(3, 3), np.asarray(d if len(d) else [0.0] * 4, float), (int(w), int(h)), m)

    def normalize(self, uv: np.ndarray) -> np.ndarray:
        """pixels (N, 2) -> undistorted normalized image coordinates (N, 2)."""
        if not len(uv):
            return np.zeros((0, 2))
        p = np.asarray(uv, np.float64).reshape(-1, 1, 2)
        if cv2 is None:                 # no distortion handled without OpenCV
            K = self.K
            return np.column_stack([(p[:, 0, 0] - K[0, 2]) / K[0, 0], (p[:, 0, 1] - K[1, 2]) / K[1, 1]])
        if self.model == "equidistant":
            return cv2.fisheye.undistortPoints(p, self.K, self.D[:4]).reshape(-1, 2)
        return cv2.undistortPoints(p, self.K, self.D).reshape(-1, 2)

    def project(self, X: np.ndarray) -> tuple:
        """points in this camera's frame (N, 3) -> (pixels (M, 2), depths (M,)) of those in front and in the image."""
        X = np.asarray(X, float).reshape(-1, 3)
        front = X[:, 2] > 0.05
        X = X[front]
        if not len(X):
            return np.zeros((0, 2)), np.zeros(0)
        if cv2 is None or not np.any(self.D):
            uv = (self.K @ (X / X[:, 2:3]).T).T[:, :2]
        elif self.model == "equidistant":
            uv = cv2.fisheye.projectPoints(X.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.K, self.D[:4])[0].reshape(-1, 2)
        else:
            uv = cv2.projectPoints(X, np.zeros(3), np.zeros(3), self.K, self.D)[0].reshape(-1, 2)
        w, h = self.size
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
        return uv[ok], X[ok, 2]


def skew(t) -> np.ndarray:
    return np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]], float)


def epipolar_px(xl: np.ndarray, xr: np.ndarray, T_r_l: np.ndarray, f_r: float) -> np.ndarray:
    """Distance (px in the right image) of each right point from its left point's epipolar line. xl, xr: normalized
    (N, 2); T_r_l maps the left camera's points into the right camera's frame (X_r = R X_l + t)."""
    E = skew(T_r_l[:3, 3]) @ T_r_l[:3, :3]
    hl = np.column_stack([xl, np.ones(len(xl))])
    hr = np.column_stack([xr, np.ones(len(xr))])
    lines = hl @ E.T                    # each row: the line a x + b y + c = 0 in the right image (normalized)
    num = np.abs(np.sum(lines * hr, axis=1))
    return f_r * num / np.maximum(np.hypot(lines[:, 0], lines[:, 1]), 1e-12)


def triangulate_z(xl: np.ndarray, xr: np.ndarray, T_r_l: np.ndarray) -> np.ndarray:
    """The left camera's depth of each matched pair (normalized coordinates), by the midpoint of the two rays."""
    R, t = T_r_l[:3, :3], T_r_l[:3, 3]
    c_r = -R.T @ t                      # the right camera's centre in the left frame
    out = np.empty(len(xl))
    for i, (a, b) in enumerate(zip(xl, xr)):
        d1 = np.array([a[0], a[1], 1.0])
        d2 = R.T @ np.array([b[0], b[1], 1.0])
        # min |s d1 - (c_r + u d2)|: the 2 x 2 normal equations
        A = np.array([[d1 @ d1, -d1 @ d2], [d1 @ d2, -d2 @ d2]])
        rhs = np.array([d1 @ c_r, d2 @ c_r])
        try:
            s, u = np.linalg.solve(A, rhs)
        except np.linalg.LinAlgError:
            out[i] = -1.0
            continue
        out[i] = 0.5 * (s * d1 + c_r + u * d2)[2]
    return out


@dataclass
class StereoView:
    cfg: ViewConfig
    left: Cam
    right: Cam
    T_r_l: np.ndarray                   # left camera -> right camera (4 x 4)
    prev: np.ndarray | None = None      # the last left image
    pts: np.ndarray = field(default_factory=lambda: np.zeros((0, 2), np.float32))
    ids: np.ndarray = field(default_factory=lambda: np.zeros(0, int))
    age: np.ndarray = field(default_factory=lambda: np.zeros(0, int))
    next_id: int = 0
    seq: int = 0

    def reset(self):
        self.prev, self.pts = None, np.zeros((0, 2), np.float32)
        self.ids, self.age = np.zeros(0, int), np.zeros(0, int)

    def prepare(self, img: np.ndarray) -> np.ndarray:
        """The image as OpenVINS tracks it: equalized (HISTOGRAM), CLAHE or as it is."""
        h = str(self.cfg.histogram).upper()
        if h == "HISTOGRAM":
            return cv2.equalizeHist(img)
        if h == "CLAHE":
            return cv2.createCLAHE(clipLimit=10.0, tileGridSize=(8, 8)).apply(img)
        return img

    def corners(self, img: np.ndarray) -> np.ndarray:
        fast = cv2.FastFeatureDetector_create(threshold=int(self.cfg.fast_threshold), nonmaxSuppression=True)
        kps = sorted(fast.detect(img, None), key=lambda k: -k.response)[: self.cfg.max_corners]
        return np.array([k.pt for k in kps], np.float32).reshape(-1, 2)

    def _klt(self, a, b, p):
        lk = dict(winSize=(self.cfg.win, self.cfg.win), maxLevel=self.cfg.levels,
                  criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        q, st, _ = cv2.calcOpticalFlowPyrLK(a, b, p.reshape(-1, 1, 2), None, **lk)
        return q.reshape(-1, 2), st.reshape(-1).astype(bool)

    def track(self, img: np.ndarray, corners: np.ndarray) -> int:
        """Moves the tracks onto img (forward-backward checked) and tops them up from corners; the tracks lost."""
        lost = 0
        if self.prev is not None and len(self.pts):
            q, st = self._klt(self.prev, img, self.pts)
            back, st2 = self._klt(img, self.prev, q)
            h, w = img.shape[:2]
            ok = st & st2 & (np.linalg.norm(back - self.pts, axis=1) < self.cfg.fb_px)
            ok &= (q[:, 0] >= 0) & (q[:, 0] < w) & (q[:, 1] >= 0) & (q[:, 1] < h)
            lost = int(np.sum(~ok))
            self.pts, self.ids, self.age = q[ok].astype(np.float32), self.ids[ok], self.age[ok] + 1
        else:
            self.reset()
        room = self.cfg.max_tracks - len(self.pts)
        if room > 0 and len(corners):
            new = []
            have = self.pts.copy()
            for c in corners:
                if len(have) and np.min(np.sum((have - c) ** 2, axis=1)) < self.cfg.min_dist_px ** 2:
                    continue
                new.append(c)
                have = np.vstack([have, c[None]])
                if len(new) >= room:
                    break
            if new:
                n = len(new)
                self.pts = np.vstack([self.pts, np.array(new, np.float32)])
                self.ids = np.concatenate([self.ids, np.arange(self.next_id, self.next_id + n)])
                self.age = np.concatenate([self.age, np.zeros(n, int)])
                self.next_id += n
        self.prev = img
        return lost

    def stereo(self, left: np.ndarray, right: np.ndarray) -> tuple:
        """The tracks in the right image: (right pixels (N, 2), code (N,): 0 kept, REJECT's otherwise, depth (N,))."""
        n = len(self.pts)
        if not n:
            return np.zeros((0, 2)), np.zeros(0, int), np.zeros(0)
        q, st = self._klt(left, right, self.pts)
        code = np.where(st, 0, 3)
        xl, xr = self.left.normalize(self.pts), self.right.normalize(q)
        epi = epipolar_px(xl, xr, self.T_r_l, float(self.right.K[0, 0]))
        code = np.where((code == 0) & (epi > self.cfg.epi_px), 1, code)
        z = triangulate_z(xl, xr, self.T_r_l)
        lo, hi = self.cfg.depth_m
        code = np.where((code == 0) & ((z < lo) | (z > hi)), 2, code)
        return q, code, z

    def coverage(self, w: int, h: int) -> list:
        cols, rows = self.cfg.grid
        g = np.zeros((rows, cols), int)
        if len(self.pts):
            c = np.clip((self.pts[:, 0] * cols / w).astype(int), 0, cols - 1)
            r = np.clip((self.pts[:, 1] * rows / h).astype(int), 0, rows - 1)
            np.add.at(g, (r, c), 1)
        return g.tolist()

    def frame(self, left: np.ndarray, right: np.ndarray | None, T_cl_g: np.ndarray | None = None,
              points: dict | None = None) -> dict:
        """One frame pair -> the page's overlay (see the module's doc). left/right: grey uint8 images (right may be
        None); T_cl_g: VIO's global frame -> the left camera (None: no pose); points: {"msckf": (N, 3), "slam": (M, 3)}
        in VIO's global frame."""
        if cv2 is None:
            raise RuntimeError("omni_vio.view needs OpenCV (python3-opencv)")
        self.seq += 1
        left = self.prepare(left)
        right = None if right is None else self.prepare(right)
        h, w = left.shape[:2]
        cl = self.corners(left)
        lost = self.track(left, cl)
        out = dict(seq=self.seq, w=w, h=h, corners_l=np.round(cl).astype(int).reshape(-1).tolist(),
                   tracks=np.column_stack([self.ids, np.round(self.pts * 10), self.age]).astype(int).reshape(-1).tolist(),
                   lost=lost, grid=self.coverage(w, h))
        if right is not None:
            cr = self.corners(right)
            q, code, z = self.stereo(left, right)
            out["corners_r"] = np.round(cr).astype(int).reshape(-1).tolist()
            dcm = np.where(((code == 0) | (code == 2)) & np.isfinite(z), np.round(np.nan_to_num(z) * 100), -1)
            out["stereo"] = np.column_stack([np.round(q * 10), code, dcm]).astype(int).reshape(-1).tolist()
            out["stereo_n"] = {"ok": int(np.sum(code == 0)), **{REJECT[k]: int(np.sum(code == k)) for k in REJECT}}
        if T_cl_g is not None and points:
            T_cr_g = self.T_r_l @ T_cl_g
            vio = {}
            for name, X in points.items():
                X = np.asarray(X, float).reshape(-1, 3)
                if not len(X):
                    vio[name] = {"l": [], "r": []}
                    continue
                Xh = np.column_stack([X, np.ones(len(X))])
                both = {}
                for side, T, cam in (("l", T_cl_g, self.left), ("r", T_cr_g, self.right)):
                    uv, z = cam.project((Xh @ T.T)[:, :3])
                    both[side] = np.column_stack([np.round(uv * 10), np.round(z * 100)]).astype(int).reshape(-1).tolist()
                vio[name] = both
            out["vio"] = vio
        return out
