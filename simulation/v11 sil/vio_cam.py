"""The proposed VIO stereo pair (design.md 4.15, Dec 10, proposal): two global-shutter OV9782s on the nose, hardware
synced, with the camera module's own IMU (an OAK-FFC-class carrier: the pair and its IMU on one board and one clock,
VERIFY the part). params.vio_stereo = "ov9782" adds them to the model (robot_model), robot_export publishes their frames
(vio_left / vio_right and their optical frames, vio_imu) and the bridge streams them (vio:=true) for omni_vio, which
runs OpenVINS on them.

Why its own IMU (not the BNO085): the BNO085's hub is shared, and the robot's own measurement (Dec 3, firmware main.cpp)
gave 240 / 46 / 60 Hz gyro / accelerometer / rotation vector when its gyro was asked 400 Hz; its raw reports didn't
enable. The robot keeps it at 100 Hz for the EKF; VIO wants a fast IMU on the cameras' rigid mount and clock.

  cameras   640 x 400 mono (the OV9782's 1280 x 800 binned 2 x 2: what the tracker runs on), 64 deg vertical, 91 deg
            horizontal (a wide M12 lens as a pinhole: rectified first on the robot; real distortion not modelled),
            20 Hz (the sim's cost; the real pair runs 30-60), both exposed at the same instant (the hardware trigger),
            stamped at mid-exposure. Radiometry as rendered_camera (est): linearised, vignetting, shot and read noise,
            10 bits, gamma back. Shadows and reflections off in the render (identical on the GPU server and in WSL,
            and ~3x cheaper on WSL's CPU). Not modelled: motion blur (3 ms: ~0.5 px at 1 rad/s), auto exposure, flicker,
            lens distortion, the arm's own body in the frame beyond what the model draws
  IMU       400 Hz, the chip's filter as a mean over each report period (est: BMI270 class), white noise, bias and bias
            random walk; gyro and accelerometer in the vio_imu frame (base_link's axes, between the cameras); the
            accelerometer is specific force (gravity in, as a real one reports)
  mount     (est, the CAD fit is open) pupils at x 0.205, y +/-0.065 (130 mm baseline), z 0.130 on the nose under the
            lidar's plane (z 0.163), 5 deg down: the room ahead and the floor from ~1.5 m
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

DEG = math.pi / 180


@dataclass
class VioStereoConfig:
    width: int = 640
    height: int = 400
    fovy_deg: float = 64.0                  # fx = fy = 320 at 640 x 400: 91 x 64 deg
    hz: float = 20.0
    full_scale_e: float = 1500.0            # rendered_camera's OV9782 figures (est)
    read_noise_e: float = 5.0
    adc_bits: int = 10
    gamma: float = 2.2
    vignette: float = 0.2
    # the lens and the pixels' own area blur the image a little; MuJoCo samples each pixel at a point, so fine
    # texture aliases and sparkles from frame to frame, which a real camera never shows (est: Gaussian sigma in px;
    # Dec 10, 0.8 px kept ~1.5-3x the KLT tracks frame to frame in the home than none)
    blur_px: float = 0.7
    noise: bool = True
    # the module's IMU (est: BMI270 class, datasheet orders of magnitude; inflated nothing)
    imu_hz: float = 400.0
    gyro_nd: float = 0.008 * DEG            # rad/s/sqrt(Hz)
    accel_nd: float = 160e-6 * 9.81         # m/s^2/sqrt(Hz)
    gyro_bias: float = 0.2 * DEG            # rad/s, the turn-on offset VIO must estimate (est)
    accel_bias: float = 0.02 * 9.81         # m/s^2 (est)
    gyro_rw: float = 0.002 * DEG            # rad/s/sqrt(s) (est)
    accel_rw: float = 2e-4                  # m/s^2/sqrt(s) (est)

    def fx(self) -> float:
        return self.height / 2 / math.tan(math.radians(self.fovy_deg) / 2)

    def K(self) -> tuple:
        """(fx, fy, cx, cy) in OpenCV's convention (pixel centres at integers): MuJoCo's image centre is at w/2 - 0.5."""
        f = self.fx()
        return f, f, self.width / 2 - 0.5, self.height / 2 - 0.5


@dataclass
class Mount:
    centre: tuple = (0.205, 0.0, 0.130)     # m, robot frame: midway between the pupils (est)
    baseline: float = 0.130
    tilt_down_deg: float = 5.0
    body: tuple = (0.020, 0.030, 0.030)     # each camera module behind its pupil (depth, width, height): drawn only

    def axes(self):
        t = math.radians(self.tilt_down_deg)
        fwd = np.array([math.cos(t), 0.0, -math.sin(t)])
        right = np.array([0.0, -1.0, 0.0])
        up = np.cross(right, fwd)
        return fwd, right, up

    def pupils(self) -> dict:
        c = np.asarray(self.centre, float)
        return {"left": c + [0.0, self.baseline / 2, 0.0], "right": c - [0.0, self.baseline / 2, 0.0]}


def _f(*v) -> str:
    return " ".join(f"{x:.6g}" for x in v)


NAMES = ("vio_left", "vio_right")


def with_cameras(xml: str, mount: Mount | None = None, cfg: VioStereoConfig | None = None) -> str:
    """xml with the pair (MuJoCo cameras, their drawn bodies), the module's IMU site and its gyro and accelerometer, on
    the robot's base beside the D435."""
    mount, cfg = mount or Mount(), cfg or VioStereoConfig()
    fwd, right, up = mount.axes()
    t = math.radians(mount.tilt_down_deg)
    q = (math.cos(t / 2), 0.0, math.sin(t / 2), 0.0)                         # about +y by +tilt: x forward-down
    s = []
    for name, side in zip(NAMES, ("left", "right")):
        p = mount.pupils()[side]
        c = p - fwd * (0.003 + mount.body[0] / 2)
        s.append(f'<camera name="{name}" pos="{_f(*p)}" xyaxes="{_f(*right, *up)}" fovy="{_f(cfg.fovy_deg)}"/>'
                 f'<geom name="{name}_body" class="decor" type="box" size="{_f(*(np.asarray(mount.body) / 2))}" '
                 f'pos="{_f(*c)}" quat="{_f(*q)}" material="camera_body"/>')
    s.append(f'<site name="vio_imu" pos="{_f(*(np.asarray(mount.centre) - fwd * 0.012))}" group="5"/>')
    k = xml.find('<geom name="d435"')
    if k < 0:
        raise ValueError("no D435 in the model to put the VIO pair beside (arm_camera d435)")
    xml = xml[:k] + "".join(s) + xml[k:]
    if xml.count("</sensor>") != 1:
        raise ValueError("the model's sensor section: expected one")
    return xml.replace("</sensor>", '<gyro name="vio_imu_gyro" site="vio_imu"/>'
                                    '<accelerometer name="vio_imu_accel" site="vio_imu"/>\n  </sensor>')


class VioImu:
    """step(t) every physics step; returns (t, gyro[3], accel[3]) in the vio_imu frame once a report period, else None."""

    def __init__(self, m, d, cfg: VioStereoConfig | None = None, seed: int = 0):
        self.m, self.d, self.cfg = m, d, cfg or VioStereoConfig()
        c = self.cfg
        self.rng = np.random.default_rng(90_000 + seed)
        self.bg = self.rng.normal(0, c.gyro_bias, 3)
        self.ba = self.rng.normal(0, c.accel_bias, 3)
        self.gyro_adr = m.sensor_adr[m.sensor("vio_imu_gyro").id]
        self.acc_adr = m.sensor_adr[m.sensor("vio_imu_accel").id]
        self.t_last = None
        self._g, self._a, self._n = np.zeros(3), np.zeros(3), 0

    def step(self, t: float):
        d, c = self.d, self.cfg
        self._g += d.sensordata[self.gyro_adr:self.gyro_adr + 3]
        self._a += d.sensordata[self.acc_adr:self.acc_adr + 3]
        self._n += 1
        if self.t_last is None:
            self.t_last = t
            return None
        period = 1.0 / c.imu_hz
        if t - self.t_last < period - 1e-9:
            return None
        dt = t - self.t_last
        self.t_last = t
        g, a = self._g / self._n, self._a / self._n
        self._g, self._a, self._n = np.zeros(3), np.zeros(3), 0
        r = self.rng
        self.bg += r.normal(0, c.gyro_rw * math.sqrt(dt), 3)
        self.ba += r.normal(0, c.accel_rw * math.sqrt(dt), 3)
        gyro = g + self.bg + r.normal(0, c.gyro_nd * math.sqrt(c.imu_hz / 2), 3)
        acc = a + self.ba + r.normal(0, c.accel_nd * math.sqrt(c.imu_hz / 2), 3)
        return t - dt / 2, gyro, acc                     # the report's middle: the mean's own time


class VioRenders:
    """The pair's raw renders (grey, uint8): raw(name) here, or through sim_render's server (the bridge's link)."""

    def __init__(self, m, d, cfg: VioStereoConfig | None = None):
        import mujoco
        self.m, self.d, self.cfg = m, d, cfg or VioStereoConfig()
        c = self.cfg
        m.vis.global_.offwidth = max(c.width, m.vis.global_.offwidth)
        m.vis.global_.offheight = max(c.height, m.vis.global_.offheight)
        self.ren = None
        self.cam = {n: m.camera(n).id for n in NAMES}
        self._mj = mujoco

    def raw(self, name: str, qpos=None, mocap=None) -> np.ndarray:
        mj, m, d = self._mj, self.m, self.d
        if self.ren is None:
            self.ren = mj.Renderer(m, self.cfg.height, self.cfg.width)
        if qpos is not None:                             # the render server: put the scene where the bridge's is
            d.qpos[:] = qpos
            if mocap is not None and m.nmocap:
                d.mocap_pos[:], d.mocap_quat[:] = mocap
            mj.mj_kinematics(m, d)
            mj.mj_camlight(m, d)                         # the cameras' poses (kinematics alone leaves them stale)
        self.ren.update_scene(d, camera=self.cam[name])
        fl = self.ren.scene.flags
        fl[mj.mjtRndFlag.mjRND_SHADOW] = False
        fl[mj.mjtRndFlag.mjRND_REFLECTION] = False
        rgb = self.ren.render()
        return grey(rgb)

    def close(self):
        if self.ren is not None:
            self.ren.close()
            self.ren = None


def grey(rgb: np.ndarray) -> np.ndarray:
    """A colour sensor's luma (BT.601), as the tracker's grey image."""
    y = rgb[..., 0] * 0.299 + rgb[..., 1] * 0.587 + rgb[..., 2] * 0.114
    return np.clip(y + 0.5, 0, 255).astype(np.uint8)


class VioSensor:
    """The sensor model on a raw grey render (rendered_camera's, est): linear light, vignetting, shot and read noise,
    10 bits, gamma back to 8 bits."""

    def __init__(self, cfg: VioStereoConfig | None = None, seed: int = 0):
        self.cfg = c = cfg or VioStereoConfig()
        self.rng = np.random.default_rng(91_000 + seed)
        yy, xx = np.mgrid[0:c.height, 0:c.width]
        r2 = ((xx - c.width / 2) ** 2 + (yy - c.height / 2) ** 2) / ((c.width / 2) ** 2 + (c.height / 2) ** 2)
        self.vig = (1.0 - c.vignette * r2).astype(np.float32)

    def blur(self, img: np.ndarray) -> np.ndarray:
        """A separable Gaussian of blur_px (numpy only: the bridge's and the render server's venvs differ)."""
        s = self.cfg.blur_px
        if s <= 0:
            return img.astype(np.float32)
        try:                                            # OpenCV where it is (the bridge's venv): ~0.5 ms, not ~15
            import cv2
            return cv2.GaussianBlur(img.astype(np.float32), (0, 0), s, borderType=cv2.BORDER_REPLICATE)
        except ImportError:
            pass
        r = max(1, int(math.ceil(2.5 * s)))
        k = np.exp(-0.5 * (np.arange(-r, r + 1) / s) ** 2).astype(np.float32)
        k /= k.sum()
        a = np.pad(img.astype(np.float32), r, mode="edge")
        h = sum(k[j] * a[:, j:j + img.shape[1]] for j in range(2 * r + 1))
        return sum(k[j] * h[j:j + img.shape[0], :] for j in range(2 * r + 1))

    def image(self, raw: np.ndarray) -> np.ndarray:
        c = self.cfg
        if not c.noise:
            return np.clip(self.blur(raw) + 0.5, 0, 255).astype(np.uint8) if c.blur_px > 0 else raw
        lin = (self.blur(raw) / 255.0) ** c.gamma * self.vig
        e = lin * c.full_scale_e
        e = e + self.rng.normal(0, 1, e.shape).astype(np.float32) * np.sqrt(e + c.read_noise_e ** 2)
        top = 2 ** c.adc_bits - 1
        code = np.clip(np.round(e / c.full_scale_e * top), 0, top)
        out = (code / top) ** (1 / c.gamma) * 255.0
        return np.clip(out + 0.5, 0, 255).astype(np.uint8)
