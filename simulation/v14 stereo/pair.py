"""v14 "stereo" (Dec 15 2026, Fernando): the forward stereo pair of two Arducam OV9281 UVC cameras, and the D435 on a tilt
servo, on v13's robot (cad/v17-v19 as the sim draws it), on v11's engine (a layer: no copy).

The camera (Arducam "120fps Monochrome Global Shutter USB Camera Module, 800P, 130 deg D M12 lens", B0332 class; the
listings' numbers, VERIFY on the ones bought):
  sensor     OmniVision OV9281, 1/4", 1280 x 800, 3 um pixels, monochrome, global shutter, no IR-cut filter
  lens       M12, 130 deg diagonal / 110 deg horizontal / 90 deg vertical (listing), fixed focus 0.3 m - infinity
  output     UVC over USB 2.0: MJPG 120 fps at 1280 x 800 (and 640 x 480 ...); YUY2 (uncompressed) only 10 fps at 1280 x 800
  trigger    a reserved external-trigger input (two pads, F trigger / G ground: Arducam's OV9281 UVC application note):
             each rising edge exposes one frame, so the robot's MCU can fire both cameras at the same instant
  board      38 x 38 mm, holes on 34 x 34 and 28 x 28 mm squares (M2, est)
What the sim draws (est where not listed):
  rectified  a wide M12 lens barrel-distorts; the robot would rectify both images to one pinhole pair first. The sim renders
             that pinhole pair directly: f = 600 px at 1280 x 800 (93.7 x 67.4 deg: the 110 deg lens's centre keeps ~0.6 mm
             per px at 1 m, its edges are cropped away) or f = 300 px at 640 x 400 (2 x 2 binned)
  radiometry as v11's rendered_camera / vio_cam (linear light, vignetting 30 % at the corners for a wide lens, shot and read
             noise, 10-bit ADC, gamma back to 8 bits), lens and pixel blur 0.7 px
  MJPEG      the frame JPEG-encoded at jpeg_q and decoded (OpenCV's codec as a stand-in for the bridge chip's): 1280 x 800 x
             120 fps raw is ~1 Gb/s, USB 2.0 carries ~0.3, so the fast modes are compressed; None = YUY2 (raw, 10 fps)
  sync       "trigger": both expose at the same instant; "free": two free-running UVC cameras, the right one's exposure up
             to half a frame period off the left's (uniform), so a moving robot sees two slightly different scenes
The D435 tilt: the camera on an STS3215 (cad/v19 README: a study, not drawn), turned about a pivot at its body's front-top edge, so the body
stays inside the space the fixed mount gives it (cad/v19 README). tilt_pose(deg) gives the sim's d435_pos and tilt.
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
V11 = HERE.parent / "v11 sil"
V13 = HERE.parent / "v13 final"
for p in (str(V11), str(V13)):
    if p not in sys.path:
        sys.path.insert(0, p)


@dataclass(frozen=True)
class ArducamConfig:
    """One camera of the pair: the sensor (always rendered at its own 1280 x 800), what reaches the matcher (bin 2: the
    robot averages 2 x 2 pixels of the decoded frame, halving the noise), the light and the link."""
    width: int = 1280                   # the sensor
    height: int = 800
    f_px: float = 600.0                 # rectified focal length at the sensor's size
    bin: int = 1                        # 1: match at 1280 x 800; 2: at 640 x 400
    fps: float = 30.0
    # light: electrons a pixel of a white (albedo 1) surface collects in one exposure. Est for an f/2 M12 lens, 3 um
    # pixels, QE ~0.5: a 200 lux room gives a mid-grey (albedo 0.4) surface ~1000 e- in 4 ms, white ~2500 (module notes)
    full_scale_e: float = 2500.0
    read_noise_e: float = 4.0           # OV9281 class (est)
    adc_bits: int = 10
    gamma: float = 2.2
    vignette: float = 0.3
    blur_px: float = 0.7
    jpeg_q: int | None = 85             # MJPEG quality (None: raw YUY2)
    sync: str = "trigger"               # "trigger" or "free"
    exposure_s: float = 0.004

    @property
    def fovy_deg(self) -> float:
        return math.degrees(2 * math.atan(self.height / 2 / self.f_px))

    @property
    def fovx_deg(self) -> float:
        return math.degrees(2 * math.atan(self.width / 2 / self.f_px))

    @property
    def out_wh(self) -> tuple:
        return self.width // self.bin, self.height // self.bin

    @property
    def f_out(self) -> float:
        return self.f_px / self.bin

    def K(self):
        """the matcher's pinhole (fx, fy, cx, cy) at the output size"""
        w, h = self.out_wh
        return self.f_out, self.f_out, w / 2 - 0.5, h / 2 - 0.5


FULL = ArducamConfig()
HALF = ArducamConfig(bin=2)
LIGHT = {"day": 10000.0, "room": 2500.0, "lamp": 800.0, "dim": 250.0}   # full_scale_e: ~800, 200, 60, 20 lux (est)


@dataclass(frozen=True)
class StereoMount:
    """The pair as cad/v19 places it (tools/stereo_mount.py MOUNT): the pupils' midpoint, the baseline across y, the pitch.
    Dec 15: each board on a holder on floor 2's grid, outboard of the arm tower: its inner edge clear of the SO-101's base (y 55.5),
    its bottom edge over the D435's USB plug (z 204.6), the lens inside r 0.227. The first study's placement was (0.212, 0, 0.207),
    0.136 (accuracy_b0.136_*): no room for it beside the base."""
    centre: tuple = (0.206, 0.0, 0.223)  # m, robot frame
    baseline: float = 0.154
    pitch_down_deg: float = 10.0

    def axes(self):
        t = math.radians(self.pitch_down_deg)
        fwd = np.array([math.cos(t), 0.0, -math.sin(t)])
        right = np.array([0.0, -1.0, 0.0])
        up = np.cross(right, fwd)
        return fwd, right, up

    def pupils(self) -> dict:
        c = np.asarray(self.centre, float)
        return {"left": c + [0.0, self.baseline / 2, 0.0], "right": c - [0.0, self.baseline / 2, 0.0]}


def mount_for(baseline: float, r_max: float = 0.226) -> StereoMount:
    """the cad/v19 mount's pitch and height at another baseline, its pupils pulled back to stay inside r_max (the robot
    is a 0.229 m circle)"""
    m = StereoMount()
    x = min(m.centre[0], math.sqrt(r_max ** 2 - (baseline / 2) ** 2))
    return replace(m, centre=(x, 0.0, m.centre[2]), baseline=baseline)


NAMES = ("fwd_left", "fwd_right")


def _f(*v) -> str:
    return " ".join(f"{x:.6g}" for x in v)


def with_pair(xml: str, mount: StereoMount, cfg: ArducamConfig, extra_right_cam: bool = True) -> str:
    """xml with the pair's MuJoCo cameras (and their drawn boards) on the robot's base beside the D435. With extra_right_cam a
    third camera, fwd_right_t, sits where the right one is: the study moves it to the right camera's pose at its own
    exposure time (sync "free")."""
    fwd, right, up = mount.axes()
    t = math.radians(mount.pitch_down_deg)
    q = (math.cos(t / 2), 0.0, math.sin(t / 2), 0.0)
    s = []
    for name, side in zip(NAMES, ("left", "right")):
        p = mount.pupils()[side]
        c = p - fwd * 0.016
        s.append(f'<camera name="{name}" pos="{_f(*p)}" xyaxes="{_f(*right, *up)}" fovy="{_f(cfg.fovy_deg)}"/>'
                 f'<geom name="{name}_board" class="decor" type="box" size="0.012 0.019 0.019" pos="{_f(*c)}" '
                 f'quat="{_f(*q)}" material="camera_body"/>')
    k = xml.find('<geom name="d435"')
    if k < 0:
        raise ValueError("no D435 in the model to put the pair beside")
    return xml[:k] + "".join(s) + xml[k:]


# ---- the D435 on its tilt cradle (cad/v19) ------------------------------------------------------------------------------------
D435_FIXED = dict(pos=(0.1908, 0.0, 0.193), tilt=30.0)   # cad/v17-v18 d435_riser.POSE (the sim's v13 robot)
BOX = (0.025, 0.025)                                     # its body: along the view, tall


def tilt_pose(tilt_down_deg: float, fixed=D435_FIXED) -> tuple:
    """(d435_pos, d435_tilt_deg) for the sim with the body turned about its front-top edge (the cradle's pivot) from the fixed
    30 deg to tilt_down_deg below the horizontal."""
    c0, t0 = np.asarray(fixed["pos"], float), math.radians(fixed["tilt"])
    a, h = BOX[0] / 2, BOX[1] / 2

    def R(t):                                            # camera (x view, z up) -> robot, view t below the horizontal
        return np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
    pivot = c0 + R(t0) @ np.array([a, 0.0, h])
    t = math.radians(tilt_down_deg)
    c = pivot - R(t) @ np.array([a, 0.0, h])
    return tuple(float(v) for v in c), -float(tilt_down_deg)


# ---- the robot in the home ------------------------------------------------------------------------------------------------------
def robot_params(world: str = "home", d435_tilt: float = 30.0, textures: bool = True, **kw):
    """v11 SimParams for v13's robot (final.overrides) in world, the D435 at d435_tilt deg down on the tilt cradle."""
    from bridge_core import CoreConfig, model_params
    import final
    mp = model_params(CoreConfig(payload="arm", arm_camera="d435", textures=textures, world=world))
    pos, tilt = tilt_pose(d435_tilt)
    return replace(mp, **final.overrides(), d435_pos=pos, d435_tilt_deg=tilt, **kw)


def build(p, mount: StereoMount | None = None, cfg: ArducamConfig = FULL, extra_xml: str = "", photo: bool = True):
    """(model, data) with the pair (mount None: no pair) and extra_xml put into the world body; photo: the photographed
    surfaces (textures.py; p.home_textures must be on)."""
    import mujoco
    from robot_model import build_xml
    xml = build_xml(p)
    if photo:
        import textures
        xml = textures.photo_xml(xml)
    if mount is not None:
        xml = with_pair(xml, mount, cfg)
    if extra_xml:
        k = xml.rfind("</worldbody>")
        xml = xml[:k] + extra_xml + xml[k:]
    m = mujoco.MjModel.from_xml_string(xml)
    m.vis.global_.offwidth = max(m.vis.global_.offwidth, 1280)
    m.vis.global_.offheight = max(m.vis.global_.offheight, 800)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return m, d


def set_pose(m, d, x: float, y: float, yaw: float, arm="stow"):
    """the robot standing at (x, y) facing yaw (rad), kinematics only (no physics: a still frame)"""
    import mujoco
    import arm_so101
    adr = m.joint("base").qposadr[0]
    z0 = d.qpos[adr + 2]
    d.qpos[adr:adr + 7] = [x, y, z0, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    if arm is not None:
        q = arm_so101.POSES[arm]
        for j, v in zip(arm_so101.JOINTS, q):
            d.qpos[m.joint(arm_so101.name(j)).qposadr[0]] = v
    mujoco.mj_kinematics(m, d)
    mujoco.mj_camlight(m, d)


if __name__ == "__main__":
    print(json.dumps(dict(full=dict(fovx=FULL.fovx_deg, fovy=FULL.fovy_deg), half=dict(fovx=HALF.fovx_deg, fovy=HALF.fovy_deg),
                          tilt0=tilt_pose(0.0), tilt10=tilt_pose(10.0), tilt30=tilt_pose(30.0)), indent=1))
