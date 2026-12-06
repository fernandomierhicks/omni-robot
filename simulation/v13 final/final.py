"""v13 "final": the arm robot as cad/v17 draws it (Dec 4 2026), on v11's engine.

v12 "as built" is the robot Fernando drives today (temporary sensor mount, no arm, 5.99 kg). v13 is the robot the parts
on order make: what the ROS-stack studies should score. Like v12 it is a layer on v11 (no copy), so v11's fixes reach it.

What differs from v11's arm robot (robot_export.ARM_D435, the coarse cad/v10 model):
  - the lidar where cad/v17 puts it: the A2M8's axis x 120 mm (fins.LIDAR_X; v11 140), scan plane z 163 (unchanged)
  - the bumper flush with the deck's edge, Ø458 (v17, Dec 1): the sim's bumper ring's centre line r 0.222 (its 14 mm tube
    reaches r 0.229; v11 0.211)
  - the Dec 1 springs (two 9 x 1 x 30 304 per tower: ~1.1 N/mm at the wheel, est) preloaded to 0.8 of the wheel's load at
    droop, and no damper (only the plunger's printed slider: damping ratio 0.1, est)
  - the floor's grip on the TPU treads measured on the hardwood (v12's fit of the Dec 2 black box: mu 0.5; v11 0.9). The
    home's raised family room keeps its platform's own 0.9 (MuJoCo takes the larger of the two geoms' friction)
Unchanged from v11, and why:
  - the D435 on the riser's front, landscape, 30 deg down, centre (190.8, 0, 193.0) mm: cad/v17 d435_riser.POSE is v11's
    D435_RISER exactly
  - mass 9.63 kg, CG z 126 mm (est: v17's printed parts are not weighed; the CAD estimate as v11's)
  - the SO-101, riser height and bin: v17 kept the arm, D435, bin deck and face where they were (floor 2 grew up 5 mm,
    the riser came down 5 mm)
  - the IMU stays at v11's site (v17: the BNO085 on floor 2 at (70, -40) mm; its lever arm is negligible at these rates)
  - the pack stays the catalog's OVONIC 5200 (the HRB 3300 isn't in catalog.py; the total mass is the CAD's either way)

Use: the ROS sim bridge reads OMNI_SIM_STUDY; `python final.py --env` prints the value that selects this robot, and
run_final.sh exports it for the stack. In Python, final.params() gives the SimParams.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
V11 = HERE.parent / "v11 sil"
sys.path.insert(0, str(V11))

WHEEL_LOAD_N = None              # computed in overrides() from the sprung mass

LIDAR_X = 0.120                  # m, cad/v17 tools/fins.py LIDAR_X
BUMPER_RING_R = 0.229 - 0.007    # m, the ring's centre line: Ø458 outside, the sim's 14 mm tube
POD_RATE = 1100.0                # N/m at the wheel (design.md 2, est rate of the Dec 1 springs)
PRELOAD_FRAC = 0.8               # of the wheel's static load, at full droop (design.md 2)
POD_ZETA = 0.1                   # no damper (design.md 4.2)
WHEEL_MU = 0.5                   # simulation/v12 as built fit_result.json (hardwood, Dec 2 recording)


def overrides() -> dict:
    """The SimParams fields this layer sets over v11's ARM_D435 (JSON-able)."""
    import robot_export as E
    p0 = E.arm_d435_params()
    sprung = E.sprung_mass(p0, E.CAD_ARM_MASS_KG)
    load = sprung * 9.81 / p0.n_wheels
    return dict(lidar_x=LIDAR_X, bumper_radius=round(BUMPER_RING_R, 4), pod_rate=POD_RATE,
                pod_preload=round(PRELOAD_FRAC * load, 2), pod_damping_ratio=POD_ZETA, wheel_mu=WHEEL_MU)


def env() -> str:
    """OMNI_SIM_STUDY's value for this robot (robot_export.study_from_env's "params" overrides)."""
    return json.dumps({"robot": "v13_final", "params": overrides()})


def params(**kw):
    """v11 SimParams for the final robot (kw override)."""
    import robot_export as E
    return E.arm_d435_params(**{**overrides(), **kw})


if __name__ == "__main__":
    if "--env" in sys.argv:
        print(env())
    else:
        print(json.dumps(overrides(), indent=1))
