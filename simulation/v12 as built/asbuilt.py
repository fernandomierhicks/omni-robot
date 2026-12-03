"""v12 "as built": the robot Fernando drives (Dec 2 2026), as the Pi runs it, on v11's engine.

The source of truth is what is loaded on the robot (Fernando, Dec 2): robot_snapshot_2026-12-02/ is a copy of the Pi's
deployed files (robot.yaml, sensor_mounts.json, fw_params_arm.h, ~/.omni/calibration/), and this module builds v11's
SimParams from them plus what the flight recordings measured (tuned by replay.py / fit.py against the MCU black box).

What differs from v11's arm robot (robot_export.arm_d435_params):
  - the sensors where the Pi says they are (frames_in_use.json, the Dec 1 estimates in use; frames.json holds a measured
    set that is NOT in use: the lidar at x 187.7 mm, yaw -6.2 deg): the lidar at x 0.12 m, the IMU at (91, 14, 110) mm
    yawed 180 deg and pitched -9.5 deg (the sim's IMU site moved there, so the sim's BNO085 reports in the same frame as
    the robot's), the D435 on the temporary mount under the lidar (15 deg down)
  - no SO-101 on the robot yet: v11's arm stays in the model folded (payload "arm" is the only arm-less option short of
    the catch module), the total mass set to the robot as driven (MASS_KG, est until weighed)
  - the Dec 1 springs (two 9 x 1 x 30 per tower: ~1.1 N/mm at the wheel, est) and no damper (design.md 2, 4.2)
  - explicit rollers (wheel_model "rollers"), the floor's grip and the treads' compliance from the recordings (FIT)
The firmware constants are the deployed fw_params_arm.h (identical to the repo's on Dec 2: the "arm" SIL variant).
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
V11 = HERE.parent / "v11 sil"
sys.path.insert(0, str(V11))

import robot_export as E  # noqa: E402
from robot_model import build_xml  # noqa: E402

SNAP = HERE / "robot_snapshot_2026-12-02"


def frames(which: str = "in_use") -> dict:
    """The sensor frames on base_link: "in_use" (what the Pi's TF publishes, the source of truth) or "measured"
    (the Sensors run's result of Dec 2 10:23, not applied on the robot)."""
    f = SNAP / "calibration" / ("frames_in_use.json" if which == "in_use" else "frames.json")
    return json.loads(f.read_text())


# --- the robot as driven ------------------------------------------------------------------------------------------
# weighed by Fernando Dec 2: 13.2 lb with its battery (5.99 kg; the parts estimate was 5.4). No arm, riser or bin yet.
MASS_KG = 13.2 * 0.45359237
CG_Z = 0.10                      # m (est: the first floor's corners and pack low, the second floor's blue plate with the
                                 # Pi, converters, D435 and leads above it; Fernando's photos, Dec 2)

# --- what the recordings tuned (fit.py; the defaults until it has run are v11's) ---------------------------------------
FIT = dict(
    wheel_mu=0.9,                # the floor's grip on the TPU treads (v11 catalog: hard floor 0.9)
    roller_stiffness=30e3,       # N/m the loaded roller's tread (v11 est)
    roller_damping_ratio=0.3,
    pod_rate=1100.0,             # N/m at the wheel: the Dec 1 springs (design.md 2, est rate)
    pod_damping_ratio=0.1,       # no damper: only the plunger's plastic slider (est)
)
# the TPU tread's compliance on the floor (v12's own: v11's roller_stiffness only acts in series with the pod spring,
# and its floor contacts are stiff, solref 0.004 1). A wheel on its tread is a mass on a spring: tread_hz its bounce
# frequency, tread_zeta its damping ratio (MuJoCo's direct solref -w^2, -2 zeta w on every roller-floor pair). None:
# v11's stiff contact. The real robot rings at ~20 Hz (Dec 2 recording)
TREAD = dict(tread_hz=None, tread_zeta=None)
FIT_FILE = HERE / "fit_result.json"
if FIT_FILE.exists():            # fit.py's chosen values replace the defaults
    for k, v in json.loads(FIT_FILE.read_text()).get("chosen", {}).items():
        (TREAD if k in TREAD else FIT)[k] = tuple(v) if isinstance(v, list) else v


def split(overrides: dict) -> tuple:
    """(SimParams overrides, tread overrides)."""
    return ({k: v for k, v in overrides.items() if k not in TREAD},
            {k: v for k, v in overrides.items() if k in TREAD})


def _quat_wxyz(xyzw):
    x, y, z, w = xyzw
    return (w, x, y, z)


def params(frames_set: str = "in_use", **kw):
    """v11 SimParams for the robot as built (kw override FIT and everything else)."""
    fr = frames(frames_set)
    lz = fr["laser"]["xyz"]
    d4 = fr.get("d435_link") or frames("in_use")["d435_link"]
    pitch = 2 * math.degrees(math.asin(d4["quat"][1]))
    over = dict(FIT)
    over.update(kw)
    # no ballast (v11's arm robot is already 6.15 kg without one): compile() sets the mass after building; the pods'
    # damping is for the mass they really carry
    base = dict(E.ARM_D435)
    p0 = E.v11_params(**{**base, "wheel_model": "rollers"})
    sprung = round(E.sprung_mass(p0, MASS_KG), 3)
    return E.v11_params(**{**base, "wheel_model": "rollers", "pod_sprung_mass": sprung,
                           "lidar_x": lz[0], "lidar_scan_z": lz[2],
                           "d435_pos": (d4["xyz"][0] - 0.0083, 0.0, d4["xyz"][2]), "d435_tilt_deg": -pitch, **over})


ARM_SHRINK = 0.05                # the folded arm's links keep this share of their mass (a stable servo plant)


def compile_model(p, frames_set: str = "in_use", mass_kg: float | None = None, cg_z: float | None = None,
                  tread: dict | None = None):
    """(MjModel, MjData) for the robot as built: model_xml(p) compiled, the arm's links lightened to ARM_SHRINK, and the
    base body given the rest of mass_kg (MASS_KG) with its centre of mass moved so the robot's CG is at cg_z (CG_Z) over
    the floor (inertia scaled with the mass). The wheels, rollers, forks and motors keep v11's masses (0.68 kg a corner,
    which the weighed quarters support)."""
    import mujoco
    import numpy as np
    mass_kg = MASS_KG if mass_kg is None else mass_kg
    cg_z = CG_Z if cg_z is None else cg_z
    m = mujoco.MjModel.from_xml_string(model_xml(p, frames_set, tread))
    for b in range(m.nbody):
        if m.body(b).name.startswith("arm"):
            m.body_mass[b] *= ARM_SHRINK
            m.body_inertia[b] *= ARM_SHRINK
    bid = m.body("base").id
    rest = float(sum(m.body_mass)) - float(m.body_mass[bid])
    new = mass_kg - rest
    if new < 0.3:
        raise ValueError(f"{mass_kg} kg leaves {new:.2f} kg for the deck: too light for v11's corners")
    m.body_inertia[bid] *= new / m.body_mass[bid]
    m.body_mass[bid] = new
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    # the CG: move the base body's centre of mass in z so the whole robot's CG height is cg_z (at rest, home pose)
    tot = float(sum(m.body_mass))
    zc = float(np.sum(m.body_mass[:, None] * d.xipos, axis=0)[2] / tot)
    m.body_ipos[bid][2] += (cg_z - zc) * tot / new
    mujoco.mj_forward(m, d)
    return m, d


def model_xml(p, frames_set: str = "in_use", tread: dict | None = None) -> str:
    """build_xml(p) with the IMU site where the robot's BNO085 is, in its orientation (frames' imu_link), and the
    treads' compliance (TREAD, or tread's values) on every roller-floor contact."""
    xml = build_xml(p)
    t = {**TREAD, **(tread or {})}
    if t.get("tread_hz"):
        w = 2 * math.pi * float(t["tread_hz"])
        ref = f'solref="{-w * w:.6g} {-2 * float(t["tread_zeta"] or 0.3) * w:.6g}"'
        import re
        xml, n = re.subn(r'(<pair geom1="floor" geom2="roller[^>]*?)solref="0\.004 1"', r"\1" + ref, xml)
        if n == 0:
            raise ValueError("no roller-floor pairs to give the tread's compliance")
    im = frames(frames_set)["imu_link"]
    x, y, z = im["xyz"]
    w, qx, qy, qz = _quat_wxyz(im["quat"])
    i = xml.index('<site name="imu"')
    j = xml.index("/>", i) + 2
    return xml[:i] + (f'<site name="imu" pos="{x:.4f} {y:.4f} {z:.4f}" quat="{w:.6f} {qx:.6f} {qy:.6f} {qz:.6f}" '
                      f'group="5"/>') + xml[j:]


def imu_mount(frames_set: str = "in_use"):
    """(xyz, quat x y z w) of imu_link on base_link."""
    im = frames(frames_set)["imu_link"]
    return tuple(im["xyz"]), tuple(im["quat"])
