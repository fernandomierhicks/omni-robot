"""The pair's images and the depth a stereo matcher gets from them (pair.py's cameras), with the truth beside them.

PairRenderer renders each camera at the sensor's own 1280 x 800 (an exposure: one pose, or the average of several along a
move), the left camera's true depth (MuJoCo's depth buffer: metres along the optical axis) and what each left pixel shows (a
surface class from its geom's material), at the matcher's size. sensor() turns a render into what reaches the matcher
(pair.ArducamConfig): lens blur, vignetting, light (shot noise), read noise, 10-bit ADC, gamma, MJPEG at the sensor's size,
then the robot's own 2 x 2 binning when cfg.bin is 2. match() is OpenCV's semi-global matcher (StereoSGBM, 3-way, a
left-right check and a speckle filter) on the rectified pair; disparity -> depth z = f b / d.

The D435's projector (dots=True): the D435 lights the scene with a fixed pattern of 850 nm dots so its own imagers have
texture. The OV9281 has no IR-cut filter (VERIFY on the bought camera), so the pair sees the same dots wherever the
projector's field and theirs overlap. The pattern is drawn as ~DOTS random dots over the projector's 87 x 58 deg field
(Intel: a semi-random pattern of a few thousand points, est), each a small spot; a surface point the projector sees gets
DOT_K x (1 m / range)^2 x (the room's light / LIGHT["room"])^-1 of extra brightness relative to its own (est: dots
plainly visible at 1-2 m in a lamp-lit room, washed out in daylight), occluded points none.

Shadows are drawn (they are texture a real room has); mirror reflections are not (MuJoCo's planar reflection makes a
glossy floor a perfect mirror; a real finished floor shows a faint, blurred one).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import mujoco
import numpy as np

import pair as P

CLASSES = ("floor", "wall", "fabric", "wood", "other", "robot", "none")
_MAT_CLASS = {
    "floor": "floor", "hm_tile": "floor", "hm_rug": "floor", "hm_den_floor": "floor", "hm_step": "floor",
    "hm_wall": "wall", "hm_trim": "wall", "hm_door": "wall",
    "hm_fabric": "fabric", "hm_fabric2": "fabric", "hm_fabric3": "fabric", "hm_bedding": "fabric", "hm_blanket": "fabric",
    "hm_wood": "wood", "hm_wood_dark": "wood", "hm_cabinet": "wood", "hm_outer_door": "wood",
}
DOTS = 5000
DOT_K = 0.35
DOT_FOV = (87.0, 58.0)
SCENE = None                          # a mujoco.MjvOption for every render (hazards.py hides the sim's arm with it)


def geom_classes(m) -> np.ndarray:
    """each geom's surface class index (CLASSES), +1 entry for 'no geom'"""
    out = np.full(m.ngeom + 1, CLASSES.index("other"), np.int16)
    robot_root = m.body("base").id
    for g in range(m.ngeom):
        mat = m.geom_matid[g]
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MATERIAL, mat) if mat >= 0 else ""
        b = m.geom_bodyid[g]
        while b != 0 and m.body_parentid[b] != 0:
            b = m.body_parentid[b]
        if b == robot_root:
            out[g] = CLASSES.index("robot")
        elif name in _MAT_CLASS:
            out[g] = CLASSES.index(_MAT_CLASS[name])
    out[m.ngeom] = CLASSES.index("none")
    return out


def _cam_rays(w: int, h: int, f: float) -> np.ndarray:
    """unit-depth rays (x right, y up, -z ahead: MuJoCo's camera frame) of each pixel"""
    v, u = np.mgrid[0:h, 0:w].astype(np.float32)
    return np.stack([(u - (w / 2 - 0.5)) / f, -(v - (h / 2 - 0.5)) / f, -np.ones_like(u)], -1)


class PairRenderer:
    """Renders the pair of model m (pair.build) at data d. One per process (MuJoCo's offscreen contexts)."""

    def __init__(self, m, d, cfg: P.ArducamConfig, seed: int = 0, projector: str = "d435_depth"):
        self.m, self.d, self.cfg = m, d, cfg
        W, H = cfg.width, cfg.height
        w, h = cfg.out_wh
        self.ren = mujoco.Renderer(m, H, W)
        self.ren_df = mujoco.Renderer(m, H, W)
        self.ren_df.enable_depth_rendering()
        self.ren_d = mujoco.Renderer(m, h, w)
        self.ren_d.enable_depth_rendering()
        self.ren_s = mujoco.Renderer(m, h, w)
        self.ren_s.enable_segmentation_rendering()
        self.cls = geom_classes(m)
        self.rng = np.random.default_rng(1234 + seed)
        yy, xx = np.mgrid[0:H, 0:W]
        r2 = ((xx - W / 2) ** 2 + (yy - H / 2) ** 2) / ((W / 2) ** 2 + (H / 2) ** 2)
        self.vig = (1.0 - cfg.vignette * r2).astype(np.float32)
        self.rays = _cam_rays(W, H, cfg.f_px)
        # the projector: the D435's depth camera's pose, its pattern and its own depth (for its shadows)
        self.proj = m.camera(projector).id if projector else -1
        if self.proj >= 0:
            pw, ph = 640, int(round(640 * math.tan(math.radians(DOT_FOV[1] / 2)) / math.tan(math.radians(DOT_FOV[0] / 2))))
            self.pf = (pw / 2) / math.tan(math.radians(DOT_FOV[0] / 2))
            prng = np.random.default_rng(77)            # one pattern, the same in every run (the projector's own)
            pat = np.zeros((ph * 4, pw * 4), np.float32)
            xs, ys = prng.integers(0, pw * 4, DOTS), prng.integers(0, ph * 4, DOTS)
            pat[ys, xs] = 1.0
            pat = cv2.GaussianBlur(pat, (0, 0), 2.0)     # a spot ~1.2 mrad across (est)
            self.pat = pat / pat.max()
            self.pwh = (pw, ph)
            fovy = math.degrees(2 * math.atan(ph / 2 / self.pf))
            self.m_fovy0 = float(m.cam_fovy[self.proj])
            self.ren_p = mujoco.Renderer(m, ph, pw)
            self.ren_p.enable_depth_rendering()
            self.p_fovy = fovy

    # ---- renders ----
    def _scene(self, ren, cam):
        if SCENE is None:
            ren.update_scene(self.d, camera=cam)
        else:
            ren.update_scene(self.d, camera=cam, scene_option=SCENE)
        fl = ren.scene.flags
        fl[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
        fl[mujoco.mjtRndFlag.mjRND_SHADOW] = True

    def raw(self, cam: str) -> np.ndarray:
        """linear light (0..1, white lit at the scene's full light = 1) at the sensor's size, the current pose"""
        self._scene(self.ren, cam)
        rgb = self.ren.render().astype(np.float32) / 255.0
        lin = rgb ** 2.2
        return lin[..., 0] * 0.2126 + lin[..., 1] * 0.7152 + lin[..., 2] * 0.0722

    def depth_full(self, cam: str) -> np.ndarray:
        self._scene(self.ren_df, cam)
        return self.ren_df.render().astype(np.float32)

    def truth_full(self, cam: str = "fwd_left"):
        """truth() at the sensor's size (one render serves every bin: bin_truth)"""
        self._scene(self.ren_df, cam)
        z = self.ren_df.render().astype(np.float32)
        if not hasattr(self, "ren_sf"):
            self.ren_sf = mujoco.Renderer(self.m, self.cfg.height, self.cfg.width)
            self.ren_sf.enable_segmentation_rendering()
        self._scene(self.ren_sf, cam)
        seg = self.ren_sf.render()
        gid = seg[..., 0].astype(np.int64)
        gid = np.where((gid >= 0) & (seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM)), gid, self.m.ngeom)
        return np.where(gid == self.m.ngeom, 0.0, z).astype(np.float32), self.cls[gid]

    def truth(self, cam: str = "fwd_left"):
        """(depth m along the view at the matcher's size, 0 = nothing; surface class per pixel)"""
        self._scene(self.ren_d, cam)
        z = self.ren_d.render().astype(np.float32)
        self._scene(self.ren_s, cam)
        seg = self.ren_s.render()
        gid = seg[..., 0].astype(np.int64)
        typ = seg[..., 1]
        gid = np.where((gid >= 0) & (typ == int(mujoco.mjtObj.mjOBJ_GEOM)), gid, self.m.ngeom)
        z = np.where(gid == self.m.ngeom, 0.0, z)
        return z, self.cls[gid]

    def dots(self, cam: str, light: float) -> np.ndarray:
        """the projector's extra light at each sensor pixel of cam, relative to the surface's own brightness"""
        if self.proj < 0:
            return None
        z = self.depth_full(cam)
        c = self.m.camera(cam).id
        Rc = self.d.cam_xmat[c].reshape(3, 3)
        X = self.d.cam_xpos[c] + (self.rays * z[..., None]) @ Rc.T          # world points
        Rp = self.d.cam_xmat[self.proj].reshape(3, 3)
        q = (X - self.d.cam_xpos[self.proj]) @ Rp                           # projector frame
        zp = -q[..., 2]
        pw, ph = self.pwh
        ok = zp > 0.05
        u = np.where(ok, q[..., 0] / np.maximum(zp, 1e-6) * self.pf + pw / 2 - 0.5, -1)
        v = np.where(ok, -q[..., 1] / np.maximum(zp, 1e-6) * self.pf + ph / 2 - 0.5, -1)
        inside = ok & (u >= 0) & (u < pw - 1) & (v >= 0) & (v < ph - 1)
        # shadows: the projector's own depth along that ray
        self.m.cam_fovy[self.proj] = self.p_fovy
        self._scene(self.ren_p, self.proj)
        zpd = self.ren_p.render()
        self.m.cam_fovy[self.proj] = self.m_fovy0
        ui, vi = np.clip(np.round(u), 0, pw - 1).astype(int), np.clip(np.round(v), 0, ph - 1).astype(int)
        lit = inside & (zp <= zpd[vi, ui] * 1.02 + 0.01)
        val = cv2.remap(self.pat, (u * 4 + 1.5).astype(np.float32), (v * 4 + 1.5).astype(np.float32), cv2.INTER_LINEAR,
                        borderValue=0)
        r = np.linalg.norm(q, axis=-1)
        return np.where(lit, val * DOT_K / np.maximum(r, 0.1) ** 2 * (P.LIGHT["room"] / light), 0.0).astype(np.float32)

    def exposure(self, cam: str, poses=None, set_pose=None, dots: bool = False, light: float | None = None) -> np.ndarray:
        """linear light of one exposure: the current pose, or the mean over poses (set_pose(pose) moves the robot)"""
        light = self.cfg.full_scale_e if light is None else light
        if not poses:
            lin = self.raw(cam)
            if dots:
                lin = lin * (1.0 + self.dots(cam, light))
            return lin
        acc = 0.0
        for k, pose in enumerate(poses):
            set_pose(pose)
            lin = self.raw(cam)
            if dots and k == len(poses) // 2:
                dd = self.dots(cam, light)
            acc = acc + lin
        lin = acc / len(poses)
        return lin * (1.0 + dd) if dots else lin

    def sensor(self, lin: np.ndarray, light: float | None = None) -> np.ndarray:
        """an exposure (linear light) as it reaches the matcher (uint8, the output size). light: full_scale_e"""
        c = self.cfg
        fs = c.full_scale_e if light is None else light
        img = cv2.GaussianBlur(lin, (0, 0), c.blur_px, borderType=cv2.BORDER_REPLICATE) if c.blur_px > 0 else lin
        e = np.clip(img, 0, None) * self.vig * fs
        e = e + self.rng.normal(0, 1, e.shape).astype(np.float32) * np.sqrt(e + c.read_noise_e ** 2)
        # auto exposure / gain as a UVC camera meters: the frame's mean brought to 18 % of the ADC's range (linear: mid
        # grey); the brightest (lamps, near dots) clip
        top = 2 ** c.adc_bits - 1
        g = 0.18 * top / max(float(e.mean()), 1.0)
        code = np.clip(np.round(e * g), 0, top)
        out = np.clip((code / top) ** (1 / c.gamma) * 255.0 + 0.5, 0, 255).astype(np.uint8)
        if c.jpeg_q is not None:
            ok, buf = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, int(c.jpeg_q)])
            out = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
        if c.bin > 1:
            out = cv2.resize(out, c.out_wh, interpolation=cv2.INTER_AREA)
        return out


@dataclass(frozen=True)
class MatchConfig:
    """tune.py's best (Dec 15) at both sizes: small blocks, strong smoothing, a strict uniqueness"""
    z_min: float = 0.20                 # m: the nearest the search reaches (sets the disparity range)
    block: int = 5
    uniqueness: int = 15
    speckle_window: int = 100
    speckle_range: int = 2
    lr_max_diff: int = 1
    p1: int = 2                         # SGBM's smoothness penalties x block^2
    p2: int = 96


def match(left: np.ndarray, right: np.ndarray, f: float, b: float, mc: MatchConfig = MatchConfig()):
    """(depth m, 0 = no match; disparity px) from a rectified pair. The left image's first nd columns, which no right
    pixel covers, are padded so the matcher still searches them (only disparities the pad allows)."""
    nd = int(math.ceil(f * b / mc.z_min / 16.0)) * 16
    bs = mc.block
    sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=nd, blockSize=bs, P1=mc.p1 * bs * bs, P2=mc.p2 * bs * bs,
                                 disp12MaxDiff=mc.lr_max_diff, uniquenessRatio=mc.uniqueness,
                                 speckleWindowSize=mc.speckle_window, speckleRange=mc.speckle_range, preFilterCap=31,
                                 mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    L = cv2.copyMakeBorder(left, 0, 0, nd, 0, cv2.BORDER_CONSTANT, value=0)
    R = cv2.copyMakeBorder(right, 0, 0, nd, 0, cv2.BORDER_CONSTANT, value=0)
    disp = sgbm.compute(L, R).astype(np.float32)[:, nd:] / 16.0
    u = np.arange(left.shape[1], dtype=np.float32)[None, :]
    valid = (disp > 0.5) & (disp <= u)          # its match lies inside the right image
    z = np.where(valid, f * b / np.maximum(disp, 1e-6), 0.0).astype(np.float32)
    return z, np.where(valid, disp, 0.0)


def bin_truth(z: np.ndarray, cls: np.ndarray, b: int):
    """the sensor-size truth at b x b binning: a binned pixel is the mean of its b x b depths when they are one surface
    (one class, within 2 %), else no truth (an edge)"""
    if b == 1:
        return z, cls
    h, w = z.shape[0] // b, z.shape[1] // b
    zz = z[:h * b, :w * b].reshape(h, b, w, b)
    cc = cls[:h * b, :w * b].reshape(h, b, w, b)
    zm = zz.mean(axis=(1, 3))
    one = (cc.min(axis=(1, 3)) == cc.max(axis=(1, 3))) & ((zz.max(axis=(1, 3)) - zz.min(axis=(1, 3))) <= 0.02 * zm) \
        & (zz.min(axis=(1, 3)) > 0)
    return np.where(one, zm, 0.0).astype(np.float32), cc[:, 0, :, 0]


BINS = (0.2, 0.5, 1.0, 1.5, 2.0, 3.0, 5.0)


def good_mask(z: np.ndarray, zt: np.ndarray) -> np.ndarray:
    """matched within max(3 cm, 3 %) of the truth"""
    return (z > 0) & (np.abs(z - zt) <= np.maximum(0.03, 0.03 * zt))


def errors(z: np.ndarray, zt: np.ndarray, cls: np.ndarray, bins=BINS) -> list:
    """per (range bin, class): pixels with truth (n), matched, good (within max(3 cm, 3 %)), bad, |error| median / p90
    of the matched"""
    out = []
    has = zt > 0
    for lo, hi in zip(bins[:-1], bins[1:]):
        inb = has & (zt >= lo) & (zt < hi)
        for k, name in enumerate(CLASSES):
            sel = inb & (cls == k)
            n = int(sel.sum())
            if n == 0:
                continue
            got = sel & (z > 0)
            e = np.abs(z[got] - zt[got])
            good = int((e <= np.maximum(0.03, 0.03 * zt[got])).sum())
            out.append(dict(lo=lo, hi=hi, cls=name, n=n, matched=int(got.sum()), good=good, bad=int(got.sum()) - good,
                            med=float(np.median(e)) if e.size else None,
                            p90=float(np.percentile(e, 90)) if e.size else None))
    return out
